"""R11 geometry: calibrated pixels -> grounded rack pose; no learned fallback."""
import cv2
import numpy as np


def matrix(xyz, q):
    q=np.asarray(q,float);xyz=np.asarray(xyz,float)
    if q.shape!=(4,) or xyz.shape!=(3,) or not np.isfinite(q).all() or not np.isfinite(xyz).all() or np.linalg.norm(q)<1e-9:
        raise ValueError('Invalid finite pose/quaternion required')
    q=q/np.linalg.norm(q);x,y,z,w=q
    t=np.eye(4);t[:3,3]=xyz
    t[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
              [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
              [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    return t


def quaternion(r):
    rv=cv2.Rodrigues(np.asarray(r,float))[0].reshape(3);a=np.linalg.norm(rv)
    return np.r_[rv*(np.sin(a/2)/a if a>1e-10 else .5),np.cos(a/2)]


def from_transform(t):
    p,q=t.translation,t.rotation
    return matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])


def grounded_pose(pixels,confidence,cad,k,d,base_from_camera,table_z=0.,max_error=3.):
    pixels=np.asarray(pixels,float);cad=np.asarray(cad,float);confidence=np.asarray(confidence,float)
    good=(confidence>=.5)&np.isfinite(pixels).all(1)
    if good.sum()<4:raise ValueError('Need four visible, identified rack keypoints')
    p=cad[good];u=pixels[good]
    rays=np.c_[cv2.undistortPoints(u,k,d).reshape(-1,2),np.ones(len(u))]@base_from_camera[:3,:3].T
    if np.any(rays[:,2]>=-.1):raise ValueError('Rack view is not directed towards the table')
    distance=(table_z+p[:,2]-base_from_camera[2,3])/rays[:,2]
    if np.any(distance<=0):raise ValueError('Rack keypoints behind camera')
    measured=base_from_camera[:3,3]+rays*distance[:,None]
    a=p[:,:2]-p[:,:2].mean(0);b=measured[:,:2]-measured[:,:2].mean(0)
    yaw=np.arctan2(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0]),np.sum(a*b))
    c,s=np.cos(yaw),np.sin(yaw);rotation=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    out=np.eye(4);out[:3,:3]=rotation;out[:2,3]=measured[:,:2].mean(0)-(rotation[:2,:2]@p[:,:2].mean(0));out[2,3]=table_z
    cam=np.linalg.inv(base_from_camera)@out
    projected=cv2.projectPoints(p,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0].reshape(-1,2)
    errors=np.linalg.norm(projected-u,axis=1);rms=float(np.sqrt(np.mean(errors**2)))
    if rms>max_error or errors.max()>2.5*max_error:raise ValueError(f'Rack reprojection RMS {rms:.2f} px, max {errors.max():.2f} px')
    return out,rms


def depth_support(depth,pixels,cad,confidence,k,d,base_from_camera,tolerance=.010):
    """Check actual screw surfaces, never the empty centre of the round entrance."""
    support=0
    for pixel,point,score in zip(pixels[:4],cad[:4],confidence[:4]):
        if score<.5:continue
        x,y=np.rint(pixel).astype(int);x0,x1=max(0,x-2),min(depth.shape[1],x+3);y0,y1=max(0,y-2),min(depth.shape[0],y+3)
        if x0>=x1 or y0>=y1:continue
        yy,xx=np.mgrid[y0:y1,x0:x1];z=depth[y0:y1,x0:x1].reshape(-1);valid=np.isfinite(z)&(z>0)
        if valid.sum()<4:continue
        rays=np.c_[cv2.undistortPoints(np.c_[xx.ravel(),yy.ravel()].astype(float),k,d).reshape(-1,2),np.ones(len(z))]
        world=(rays[valid]*z[valid,None])@base_from_camera[:3,:3].T+base_from_camera[:3,3]
        if abs(np.median(world[:,2])-point[2])<=tolerance:support+=1
    if support<2:raise ValueError(f'Insufficient registered rack surface depth: {support}/4 screws')
    return support


def decode_pose_output(output,shape,original_shape,keypoints=5,threshold=.6):
    """YOLOv8 pose ONNX, single class; export without NMS or dynamic shapes."""
    a=np.asarray(output).squeeze()
    channels=5+keypoints*3
    if a.ndim!=2:raise ValueError('Unexpected YOLO pose output dimensions')
    if a.shape[0]==channels:a=a.T
    if a.shape[1]!=channels:raise ValueError(f'Expected single-class {keypoints}-keypoint YOLO pose export, got {a.shape}')
    selected=a[a[:,4]>=threshold]
    if not len(selected):raise ValueError('Tool rack not detected')
    # Ambiguous multiple racks are not silently resolved by confidence alone.
    boxes=np.c_[selected[:,0]-selected[:,2]/2,selected[:,1]-selected[:,3]/2,selected[:,2:4]]
    kept=cv2.dnn.NMSBoxes(boxes.tolist(),selected[:,4].tolist(),threshold,.45)
    if len(kept)!=1:raise ValueError(f'Expected one rack; {len(kept)} independent detections')
    row=selected[np.asarray(kept).reshape(-1)[0]];h,w=original_shape[:2];side=shape
    scale=min(side/w,side/h);pad=np.array([(side-round(w*scale))//2,(side-round(h*scale))//2])
    pts=row[5:].reshape(keypoints,3).copy();pts[:,:2]=(pts[:,:2]-pad)/scale
    if not np.isfinite(pts).all():raise ValueError('Non-finite rack keypoints')
    return pts[:,:2],pts[:,2],float(row[4])


def refine_entrance(image, rack, k, d, base_from_camera):
    """Fit the CAD 27.5 mm inner rim in the known tabletop-parallel plane.

    YOLO supplies identity/yaw and the search region. Refuse weak, incomplete or
    geometrically inconsistent edges rather than interpreting the hole's depth.
    """
    edges=cv2.Canny(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),50,130)
    yy,xx=np.nonzero(edges)
    if len(xx)<60:raise ValueError('Rack inner rim edges not visible')
    rays=np.c_[cv2.undistortPoints(np.c_[xx,yy].astype(float),k,d).reshape(-1,2),np.ones(len(xx))]@base_from_camera[:3,:3].T
    valid=rays[:,2]<-.1
    rays=rays[valid]
    distance=(rack[2,3]+.100-base_from_camera[2,3])/rays[:,2]
    points=(base_from_camera[:3,3]+rays*distance[:,None])[:,:2]
    centre=rack[:2,3].copy();radius=.0275
    points=points[np.abs(np.linalg.norm(points-centre,axis=1)-radius)<.004]
    if len(points)<60:raise ValueError('Rack entrance rim has insufficient edge support')
    for _ in range(12):
        delta=centre-points;length=np.linalg.norm(delta,axis=1);residual=length-radius
        weights=np.minimum(1.,.0007/np.maximum(abs(residual),1e-8))
        jac=delta/np.maximum(length[:,None],1e-8)
        step=np.linalg.lstsq(jac*weights[:,None],-residual*weights,rcond=None)[0]
        centre+=step
        if np.linalg.norm(step)<1e-7:break
    delta=points-centre;residual=np.linalg.norm(delta,axis=1)-radius;good=abs(residual)<.0008
    bins=np.unique(np.floor((np.arctan2(delta[good,1],delta[good,0])+np.pi)/(2*np.pi)*24).astype(int))
    if good.sum()<50 or len(bins)<18 or np.linalg.norm(centre-rack[:2,3])>.003:
        raise ValueError('Rack rim fit inconsistent with learned pose/CAD radius; inspect overlay')
    fitted=rack.copy();fitted[:2,3]=centre
    return fitted,float(np.sqrt(np.mean(residual[good]**2)))
