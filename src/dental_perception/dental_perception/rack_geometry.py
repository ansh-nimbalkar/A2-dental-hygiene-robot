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


def decode_pose_output(output,shape,original_shape,keypoints=5,threshold=.6,with_box=False):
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
    result=(pts[:,:2],pts[:,2],float(row[4]))
    box=np.r_[(row[:2]-row[2:4]/2-pad)/scale,row[2:4]/scale]
    return (*result,box) if with_box else result


def rack_cloud(depth,box,k,d,base):
    """Registered metric samples inside the detected object, without hole filling."""
    x,y,w,h=box
    x0,x1=max(0,int(x)),min(depth.shape[1],int(np.ceil(x+w)))
    y0,y1=max(0,int(y)),min(depth.shape[0],int(np.ceil(y+h)))
    if x0>=x1 or y0>=y1:raise ValueError('Rack bounding box is outside the image')
    yy,xx=np.mgrid[y0:y1,x0:x1];z=depth[y0:y1,x0:x1].ravel()
    good=np.isfinite(z)&(z>.15)&(z<1.5)
    if good.sum()<150:raise ValueError('Insufficient valid depth inside rack detection')
    rays=np.c_[cv2.undistortPoints(np.c_[xx.ravel()[good],yy.ravel()[good]].astype(float),k,d).reshape(-1,2),np.ones(good.sum())]
    return (rays*z[good,None])@base[:3,:3].T+base[:3,3]


def coarse_rack_pose(depth,box,k,d,base,table_z):
    cloud=rack_cloud(depth,box,k,d,base)
    top=cloud[abs(cloud[:,2]-table_z-.100)<.012]
    if len(top)<100:raise ValueError('No rack-height surface in the detection')
    pose=np.eye(4);pose[:2,3]=np.median(top[:,:2],axis=0);pose[2,3]=table_z
    return pose


def fine_rack_pose(depth,box,k,d,base,table_z,parked=False,clearance=.003):
    """Near-vertical CAD fit from the top annulus and asymmetric lid footprint.

    Learned landmarks do not set docking coordinates. The 41 mm outer rim fixes
    XY; the 105 x 112 mm lid and its offset fix yaw, including the 180 degree
    ambiguity. Both height bands and at least three lid corners must be supported.
    The parked tool hides the rack rim. In that state its coaxial CAD flange
    supplies the circle: top EE Z=-79 mm, radii 21/41.5 mm. The asymmetric
    rack lid must still independently verify yaw. The hole supplies no depth.
    """
    if base[2,2]>-.94:raise ValueError('Fine rack view must be within 20 degrees of vertical')
    cloud=rack_cloud(depth,box,k,d,base)
    height=.108+clearance if parked else .100
    radius_expected=.0415 if parked else .041
    inner_radius=.021 if parked else .0275
    top=cloud[abs(cloud[:,2]-table_z-height)<.004]
    if len(top)<150:raise ValueError('Rack upper rim depth missing or height inconsistent with table')
    # Rasterise in the tabletop plane; morphology removes isolated depth speckles.
    resolution=.00075
    centre=np.median(top[:,:2],axis=0)
    def raster(points,origin,half):
        side=int(np.ceil(2*half/resolution))+1
        indices=np.rint((points-origin+half)/resolution).astype(int)
        good=(indices>=0).all(1)&(indices<side).all(1)
        mask=np.zeros((side,side),np.uint8);mask[indices[good,1],indices[good,0]]=255
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        count,labels,stats,_=cv2.connectedComponentsWithStats(mask)
        if count<2:raise ValueError('No connected rack surface')
        best=1+np.argmax(stats[1:,cv2.CC_STAT_AREA]);mask=(labels==best).astype(np.uint8)*255
        return mask
    half=.075;mask=raster(top[:,:2],centre,half)
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    boundary=max(contours,key=cv2.contourArea).reshape(-1,2)*resolution+centre-half
    if len(boundary)<100:raise ValueError('Incomplete upper rack rim')
    # Free circle first detects wrong-size objects; robust fixed-radius refinement
    # then supplies the entrance axis independently of the network keypoints.
    a=np.c_[2*boundary,np.ones(len(boundary))];b=(boundary**2).sum(1)
    fit=np.linalg.lstsq(a,b,rcond=None)[0];c=fit[:2]
    radius=np.sqrt(max(0.,fit[2]+c@c))
    if abs(radius-radius_expected)>.002:raise ValueError(f'Rack/flange outer radius {radius*1000:.1f} mm differs from CAD')
    for _ in range(12):
        delta=c-boundary;length=np.linalg.norm(delta,axis=1);residual=length-radius_expected
        weight=np.minimum(1.,.0008/np.maximum(abs(residual),1e-8))
        step=np.linalg.lstsq(delta/length[:,None]*weight[:,None],-residual*weight,rcond=None)[0];c+=step
        if np.linalg.norm(step)<1e-7:break
    delta=boundary-c;residual=np.linalg.norm(delta,axis=1)-radius_expected;good=abs(residual)<.0012
    bins=np.unique(np.floor((np.arctan2(delta[good,1],delta[good,0])+np.pi)*24/(2*np.pi)).astype(int))
    if good.mean()<.8 or len(bins)<22:raise ValueError('Incomplete/inconsistent rack outer rim; obtain an unobstructed view')
    # Confirm material in the annulus rather than a filled disk or a table patch.
    distance=np.linalg.norm(top[:,:2]-c,axis=1)
    if np.mean((distance>inner_radius-.0015)&(distance<radius_expected+.002))<.85:raise ValueError('Rack/flange annulus depth does not match CAD')
    lid=cloud[(abs(cloud[:,2]-table_z-.0688)<.004)&(np.linalg.norm(cloud[:,:2]-c,axis=1)<.11)]
    if len(lid)<150:raise ValueError('Rack lid depth insufficient to resolve docking orientation')
    half=.115;mask=raster(lid[:,:2],c,half)
    yy,xx=np.nonzero(mask);points=np.c_[xx,yy]*resolution+c-half
    rect=cv2.minAreaRect(points.astype(np.float32));angle=np.deg2rad(rect[2])
    points=points[::max(1,int(np.ceil(len(points)/2500)))]
    field=cv2.distanceTransform(255-mask,cv2.DIST_L2,5)*resolution
    corners=np.array([[-.031,-.056],[.074,-.056],[.074,.056],[-.031,.056]])
    candidates=[]
    for quadrant in range(4):
        for yaw in angle+quadrant*np.pi/2+np.deg2rad(np.arange(-8,8.01,.25)):
            co,si=np.cos(yaw),np.sin(yaw);rot=np.array([[co,-si],[si,co]])
            local=(points-c)@rot
            outside=np.maximum(np.maximum(np.array([-.031,-.056])-local,local-np.array([.074,.056])),0)
            indexes=np.rint(((corners@rot.T)+half)/resolution).astype(int)
            errors=field[indexes[:,1],indexes[:,0]]
            score=np.mean(np.minimum(np.linalg.norm(outside,axis=1),.010)**2)+np.mean(np.sort(np.minimum(errors,.010))[:3]**2)
            candidates.append((score,yaw,errors))
    candidates.sort(key=lambda a:a[0]);score,yaw,errors=candidates[0]
    if np.count_nonzero(errors<=.003)<3 or np.sqrt(score)>.002:raise ValueError('Rack lid corners/footprint do not match CAD; orientation not verified')
    alternatives=[x[0] for x in candidates if abs(np.arctan2(np.sin(x[1]-yaw),np.cos(x[1]-yaw)))>np.deg2rad(15)]
    if alternatives and min(alternatives)<score+(.0015**2):raise ValueError('Rack docking yaw ambiguous')
    co,si=np.cos(yaw),np.sin(yaw);pose=np.eye(4);pose[:3,:3]=[[co,-si,0],[si,co,0],[0,0,1]];pose[:2,3]=c;pose[2,3]=table_z
    return pose,float(np.sqrt(np.mean(residual[good]**2)))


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
