"""R11 geometry: calibrated pixels -> grounded rack pose; no learned fallback."""
import cv2
import numpy as np


class RackAmbiguous(ValueError):
    pass


def unrotate_candidates(candidates,turns,image_shape):
    """Map np.rot90 inference pixels back to the original calibrated image."""
    h,w=image_shape[:2];turns%=4
    def original(points):
        x,y=np.asarray(points).T
        return np.c_[x,y] if turns==0 else (np.c_[w-1-y,x] if turns==1 else
            (np.c_[w-1-x,h-1-y] if turns==2 else np.c_[y,h-1-x]))
    result=[]
    for pixels,scores,confidence,box in candidates:
        x,y,bw,bh=box
        corners=original([[x,y],[x+bw,y],[x+bw,y+bh],[x,y+bh]])
        lo=corners.min(0);result.append((original(pixels),scores,confidence,np.r_[lo,corners.max(0)-lo]))
    return result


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


def decode_pose_candidates(output,shape,original_shape,keypoints=5,threshold=.6):
    """YOLOv8 pose ONNX, single class; export without NMS or dynamic shapes."""
    a=np.asarray(output).squeeze()
    channels=5+keypoints*3
    if a.ndim!=2:raise ValueError('Unexpected YOLO pose output dimensions')
    if a.shape[0]==channels:a=a.T
    if a.shape[1]!=channels:raise ValueError(f'Expected single-class {keypoints}-keypoint YOLO pose export, got {a.shape}')
    selected=a[a[:,4]>=threshold]
    if not len(selected):raise ValueError('Tool rack not detected')
    boxes=np.c_[selected[:,0]-selected[:,2]/2,selected[:,1]-selected[:,3]/2,selected[:,2:4]]
    kept=cv2.dnn.NMSBoxes(boxes.tolist(),selected[:,4].tolist(),threshold,.45)
    h,w=original_shape[:2];side=shape
    scale=min(side/w,side/h);pad=np.array([(side-round(w*scale))//2,(side-round(h*scale))//2])
    result=[]
    for index in np.asarray(kept).ravel():
        row=selected[index];pts=row[5:].reshape(keypoints,3).copy();pts[:,:2]=(pts[:,:2]-pad)/scale
        if not np.isfinite(pts).all():continue
        box=np.r_[(row[:2]-row[2:4]/2-pad)/scale,row[2:4]/scale]
        result.append((pts[:,:2],pts[:,2],float(row[4]),box))
    return result


def decode_pose_output(output,shape,original_shape,keypoints=5,threshold=.6,with_box=False):
    candidates=decode_pose_candidates(output,shape,original_shape,keypoints,threshold)
    if len(candidates)!=1:raise ValueError(f'Expected one rack; {len(candidates)} independent detections')
    return candidates[0] if with_box else candidates[0][:3]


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


def coarse_rack_pose(depth,box,k,d,base,table_z,depth_bias=0.,upper_extension=0.):
    cloud=rack_cloud(depth,box,k,d,base)
    cloud[:,2]-=depth_bias
    support=(abs(cloud[:,2]-table_z-upper_extension-.0688)<.012)|(abs(cloud[:,2]-table_z-upper_extension-.105)<.017)
    if support.sum()<150 or support.mean()<.08:
        heights=np.quantile(cloud[:,2]-table_z,[.1,.5,.9])*1000
        raise ValueError(f'Insufficient rack-height material: {support.sum()}/{len(support)} samples; height p10/50/90 {heights[0]:.1f}/{heights[1]:.1f}/{heights[2]:.1f} mm; reject low jaw/table detection')
    top=cloud[abs(cloud[:,2]-table_z-upper_extension-.100)<.012]
    if len(top)<100:top=cloud[abs(cloud[:,2]-table_z-upper_extension-.0688)<.012]
    if len(top)<100:raise ValueError('No rack-height surface in the detection')
    pose=np.eye(4);pose[:2,3]=np.median(top[:,:2],axis=0);pose[2,3]=table_z
    return pose


def select_rack_candidate(candidates,depth,k,d,base,table_z,upper_extension=0.):
    supported=[];rejections=[]
    for candidate in candidates:
        try:supported.append((candidate,coarse_rack_pose(depth,candidate[3],k,d,base,table_z,upper_extension=upper_extension)))
        except ValueError as error:rejections.append(str(error))
    if len(supported)!=1:
        detail='; '+rejections[0] if not supported and rejections else ''
        error=RackAmbiguous if len(supported)>1 else ValueError
        raise error(f'{len(supported)} depth-supported racks among {len(candidates)} YOLO candidates; need exactly one{detail}')
    return supported[0]


def table_depth_bias(depth,box,k,d,base,table_z):
    """Bounded Z residual on three consistent bare-table strips, validation only."""
    x,y,w,h=box;pad=max(16.,min(w,h)*.12)
    strips=[[x-pad,y,pad,h],[x+w,y,pad,h],[x,y-pad,w,pad],[x,y+h,w,pad]]
    ph,pw=min(64,depth.shape[0]//8),min(64,depth.shape[1]//8)
    strips += [[0,0,pw,ph],[depth.shape[1]-pw,0,pw,ph],[0,depth.shape[0]-ph,pw,ph],[depth.shape[1]-pw,depth.shape[0]-ph,pw,ph]]
    offsets=[]
    for index,strip in enumerate(strips):
        if index==4 and len(offsets)>=3:
            mid=np.median(offsets)
            if np.count_nonzero(abs(np.array(offsets)-mid)<.003)>=3:break
        try:points=rack_cloud(depth,strip,k,d,base)
        except ValueError:continue
        residual=points[:,2]-table_z;residual=residual[abs(residual)<.012]
        if len(residual)<100:continue
        mid=np.median(residual)
        if np.median(abs(residual-mid))<.002:offsets.append(mid)
    if len(offsets)<3:raise ValueError('Need three visible flat table references around rack')
    centre=np.median(offsets);good=np.array(offsets)[abs(np.array(offsets)-centre)<.003]
    if len(good)<3 or abs(np.median(good))>.010:raise ValueError('Rack table-depth reference inconsistent or beyond 10 mm')
    return float(np.median(good))


def rack_search_box(centre,k,d,base,table_z,image_shape,image=None,parked=False,clearance=.003,upper_extension=0.):
    """Project a coarse search region, never an accepted docking measurement."""
    centre=np.asarray(centre,float)
    points=np.array([[centre[0]+x,centre[1]+y,table_z+upper_extension+z] for x in [-.13,.13] for y in [-.13,.13] for z in [.0688,.12]])
    camera=(points-base[:3,3])@base[:3,:3]
    if np.any(camera[:,2]<.10):raise ValueError('Rack search region is behind/too close to camera')
    pixels=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
    height,width=image_shape[:2];low=np.maximum(pixels.min(0),[0,0]);high=np.minimum(pixels.max(0),[width,height])
    if np.any(high-low<40):raise ValueError('Rack search region outside current camera view')
    search=np.r_[low,high-low]
    if parked and image is not None:
        boundary=flange_boundary(image,search,k,d,base,table_z+upper_extension+.108+clearance)
        fitted=np.linalg.lstsq(np.c_[2*boundary,np.ones(len(boundary))],(boundary**2).sum(1),rcond=None)[0]
        centre=np.r_[fitted[:2],table_z]
    # Once the circular reference is identified (or the rack is already known
    # for return), constrain the lid region so table reference strips stay visible.
    radius=.10 if parked else .11
    points=np.array([[centre[0]+x,centre[1]+y,table_z+upper_extension+.0688] for x in [-radius,radius] for y in [-radius,radius]])
    camera=(points-base[:3,3])@base[:3,:3]
    pixels=cv2.projectPoints(camera,np.zeros(3),np.zeros(3),k,d)[0].reshape(-1,2)
    low=np.maximum(pixels.min(0),[0,0]);high=np.minimum(pixels.max(0),[width,height])
    if np.any(high-low<40):raise ValueError('Rack fine region outside current camera view')
    return np.r_[low,high-low]


def flange_boundary(image,box,k,d,base,height):
    """Black flange silhouette, projected into its known horizontal CAD plane."""
    x,y,w,h=box;x0,x1=max(0,int(x)),min(image.shape[1],int(np.ceil(x+w)))
    y0,y1=max(0,int(y)),min(image.shape[0],int(np.ceil(y+h)))
    gray=cv2.cvtColor(image[y0:y1,x0:x1],cv2.COLOR_BGR2GRAY)
    threshold,_=cv2.threshold(gray,0,255,cv2.THRESH_BINARY_INV|cv2.THRESH_OTSU)
    mask=(gray<=min(100.,threshold)).astype(np.uint8)*255
    mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    matches=[]
    for contour in contours:
        if len(contour)<100:continue
        pixels=contour.reshape(-1,2).astype(float)+[x0,y0]
        rays=np.c_[cv2.undistortPoints(pixels,k,d).reshape(-1,2),np.ones(len(pixels))]@base[:3,:3].T
        if np.any(rays[:,2]>=-.1):continue
        points=(base[:3,3]+rays*((height-base[2,3])/rays[:,2])[:,None])[:,:2]
        area=cv2.contourArea(points.astype(np.float32))
        if not .75*np.pi*.0415**2<area<1.25*np.pi*.0415**2:continue
        # Adjacent gear teeth/shadows can join the dark silhouette. Identify
        # the circular part robustly; final fixed-radius/coverage checks remain.
        rng=np.random.default_rng(17);best=None
        for _ in range(256):
            sample=points[rng.choice(len(points),3,replace=False)]
            try:centre=np.linalg.solve(2*(sample[1:]-sample[0]),(sample[1:]**2).sum(1)-(sample[0]**2).sum())
            except np.linalg.LinAlgError:continue
            radius=np.linalg.norm(centre-sample[0])
            if abs(radius-.0415)>.002:continue
            good=abs(np.linalg.norm(points-centre,axis=1)-radius)<.0008
            if best is None or good.sum()>best.sum():best=good
        if best is not None and best.sum()>=100 and best.mean()>=.60:matches.append(points[best])
    if len(matches)!=1:raise ValueError(f'Need one complete black CAD flange outline; found {len(matches)}')
    return matches[0]


def lid_screw_yaw(image,box,k,d,base,height,centre):
    """Match at least three natural fasteners to their asymmetric CAD pattern.

    This avoids treating noisy stereo edges as exact lid corners. Identity comes
    from the complete metric pattern around the independently fitted circle.
    """
    x,y,w,h=box;x0,x1=max(0,int(x)),min(image.shape[1],int(np.ceil(x+w)))
    y0,y1=max(0,int(y)),min(image.shape[0],int(np.ceil(y+h)))
    gray=cv2.cvtColor(image[y0:y1,x0:x1],cv2.COLOR_BGR2GRAY)
    mask=(gray<110).astype(np.uint8)*255
    n,_,stats,centroids=cv2.connectedComponentsWithStats(mask)
    radius_px=.00325*min(k[0,0],k[1,1])/max(.15,base[2,3]-height)
    pixels=[];pad=max(3,int(round(radius_px)))
    for i in range(1,n):
        bx,by,bw,bh,area=stats[i]
        if not (5<=area<=np.pi*(1.6*radius_px)**2 and max(bw,bh)<4*radius_px and .35<bw/bh<2.8):continue
        patch=gray[max(0,by-pad):min(gray.shape[0],by+bh+pad),max(0,bx-pad):min(gray.shape[1],bx+bw+pad)]
        if np.median(patch)<125:continue
        pixels.append(centroids[i]+[x0,y0])
    # Recesses close to the lid edge can join its shadow, defeating connected
    # components. Their circular edges remain visible. CAD pattern matching
    # below still requires three unique references and the same metric errors.
    circles=cv2.HoughCircles(cv2.GaussianBlur(gray,(3,3),.7),cv2.HOUGH_GRADIENT,
        1,minDist=max(6.,3*radius_px),param1=80,param2=12,
        minRadius=max(2,int(radius_px*.5)),maxRadius=max(3,int(radius_px*1.5)))
    if circles is not None:
        for x,y,_ in circles[0]:
            point=np.array([x+x0,y+y0])
            if not pixels or min(np.linalg.norm(point-p) for p in pixels)>1.:pixels.append(point)
    if len(pixels)<3:return None
    rays=np.c_[cv2.undistortPoints(np.asarray(pixels),k,d).reshape(-1,2),np.ones(len(pixels))]@base[:3,:3].T
    measured=(base[:3,3]+rays*((height-base[2,3])/rays[:,2])[:,None])[:,:2]-centre
    cad=np.array([[-.027,-.052],[.070,-.052],[.070,.052],[-.027,.052]])
    fits=[]
    for point in measured:
        for reference in cad:
            if abs(np.linalg.norm(point)-np.linalg.norm(reference))>.004:continue
            yaw=np.arctan2(point[1],point[0])-np.arctan2(reference[1],reference[0])
            for _ in range(3):
                co,si=np.cos(yaw),np.sin(yaw);rot=np.array([[co,-si],[si,co]])
                distances=np.linalg.norm((cad@rot.T)[:,None,:]-measured[None,:,:],axis=2)
                indices=np.argmin(distances,axis=1);errors=distances[np.arange(4),indices];good=errors<=.0025
                if good.sum()<3 or len(np.unique(indices[good]))!=good.sum():break
                a,b=cad[good],measured[indices[good]]
                yaw=np.arctan2(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0]),np.sum(a*b))
            else:
                residual=np.linalg.norm(a@np.array([[np.cos(yaw),np.sin(yaw)],[-np.sin(yaw),np.cos(yaw)]])-b,axis=1)
                rms=float(np.sqrt(np.mean(residual**2)))
                if rms<=.0015 and residual.max()<=.0025:fits.append((rms,yaw))
    if not fits:return None
    fits.sort();error,yaw=fits[0]
    if any(abs(np.arctan2(np.sin(other-yaw),np.cos(other-yaw)))>np.deg2rad(5) and score<error+.0005 for score,other in fits[1:]):return None
    return yaw,error


def fine_rack_pose(depth,box,k,d,base,table_z,parked=False,clearance=.003,image=None,depth_bias=0.,upper_extension=0.):
    """Near-vertical CAD fit from the top annulus and asymmetric lid footprint.

    Learned landmarks do not set docking coordinates. The 41 mm outer rim fixes
    XY; the 105 x 112 mm lid and its offset fix yaw, including the 180 degree
    ambiguity. A depth-supported lid must also verify yaw through at least three
    identified fasteners, or through its measured footprint/corners.
    The parked tool hides the rack rim. In that state its coaxial CAD flange
    supplies the circle: top EE Z=-79 mm, radii 21/41.5 mm. The asymmetric
    rack lid must still independently verify yaw. The hole supplies no depth.
    """
    if base[2,2]>-.94:raise ValueError('Fine rack view must be within 20 degrees of vertical')
    cloud=rack_cloud(depth,box,k,d,base)
    cloud[:,2]-=depth_bias
    height=upper_extension+(.108+clearance if parked else .100)
    radius_expected=.0415 if parked else .041
    inner_radius=.021 if parked else .0275
    surface='parked tool flange' if parked else 'empty rack rim'
    top=cloud[abs(cloud[:,2]-table_z-height)<.004]
    rgb_flange=parked and image is not None
    if len(top)<150 and not rgb_flange:raise ValueError(f'Expected {surface} depth missing or height inconsistent with table')
    # Rasterise in the tabletop plane; morphology removes isolated depth speckles.
    resolution=.00075
    centre=np.median(cloud[:,:2] if rgb_flange else top[:,:2],axis=0)
    def raster(points,origin,half,largest=True):
        side=int(np.ceil(2*half/resolution))+1
        indices=np.rint((points-origin+half)/resolution).astype(int)
        good=(indices>=0).all(1)&(indices<side).all(1)
        mask=np.zeros((side,side),np.uint8);mask[indices[good,1],indices[good,0]]=255
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        count,labels,stats,_=cv2.connectedComponentsWithStats(mask)
        if count<2:raise ValueError('No connected rack surface')
        if largest:
            best=1+np.argmax(stats[1:,cv2.CC_STAT_AREA]);mask=(labels==best).astype(np.uint8)*255
        else:
            # Black plastic/depth gaps split the visible lid into islands.
            # Keep supported islands, including corners, and remove speckles.
            keep=np.flatnonzero(stats[:,cv2.CC_STAT_AREA]>=8);keep=keep[keep!=0]
            mask=np.isin(labels,keep).astype(np.uint8)*255
        return mask
    if rgb_flange:boundary=flange_boundary(image,box,k,d,base,table_z+height)
    else:
        half=.075;mask=raster(top[:,:2],centre,half)
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
        boundary=max(contours,key=cv2.contourArea).reshape(-1,2)*resolution+centre-half
    if len(boundary)<100:raise ValueError(f'Incomplete {surface}; check actual tool occupancy and visible depth')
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
    if not rgb_flange and np.mean((distance>inner_radius-.0015)&(distance<radius_expected+.002))<.85:raise ValueError('Rack/flange annulus depth does not match CAD')
    lid=cloud[(abs(cloud[:,2]-table_z-upper_extension-.0688)<.004)&(np.linalg.norm(cloud[:,:2]-c,axis=1)<.11)]
    if len(lid)<150:raise ValueError('Rack lid depth insufficient to resolve docking orientation')
    # Use the observed, already CAD-bounded lid plane for RGB deprojection.
    # A small depth residual otherwise magnifies edge errors in close views.
    screws=lid_screw_yaw(image,box,k,d,base,float(np.median(lid[:,2])),c) if image is not None else None
    if screws is not None:
        yaw,error=screws;co,si=np.cos(yaw),np.sin(yaw);rot=np.array([[co,-si],[si,co]])
        local=(lid[:,:2]-c)@rot
        inside=((local>=[-.034,-.059])&(local<=[.077,.059])).all(1)
        if inside.mean()<.90:raise ValueError('Fastener pose disagrees with measured lid footprint')
        pose=np.eye(4);pose[:3,:3]=[[co,-si,0],[si,co,0],[0,0,1]];pose[:2,3]=c;pose[2,3]=table_z
        return pose,max(error,float(np.sqrt(np.mean(residual[good]**2))))
    half=.115;mask=raster(lid[:,:2],c,half,largest=False)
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
    # Stereo silhouettes lose a few millimetres at depth discontinuities. Keep
    # circle-centre checks strict, while allowing 4 mm at three lid corners and
    # 3 mm footprint RMS. The asymmetric-yaw ambiguity check still applies.
    if np.count_nonzero(errors<=.004)<3 or np.sqrt(score)>.003:
        corners_mm='/'.join(f'{x*1000:.2f}' for x in np.sort(errors)[:3])
        raise ValueError(f'Rack lid corners/footprint do not match CAD; best three corners {corners_mm} mm (limit 4.0), footprint RMS {np.sqrt(score)*1000:.2f} mm (limit 3.0); orientation not verified')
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
