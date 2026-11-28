"""Keyed upper-lid outline fit on the existing calibrated support plane.

RGB supplies geometry. This module never alters intrinsics, hand-eye TF, table
height or docking clocking. Registered depth is checked separately by the node.
"""
from itertools import combinations
import cv2
import numpy as np
from .rack_colour import colour_masks, white_lid_support


def edge_geometry(settings, extension):
    bounds=np.asarray(settings['bounds_xy_m'],float)
    width=float(settings['strip_width_m']);length=float(settings['key_length_m'])
    height=float(settings['lid_height_m'])+extension
    if (bounds.shape!=(4,) or not np.isfinite(bounds).all() or
            not np.isfinite([width,length,height]).all() or
            not .003<=width<=.008 or not 2*width<=length<=.022 or
            not .06<=bounds[1]-bounds[0]<=.20 or
            not .06<=bounds[3]-bounds[2]<=.20 or not .04<=height<=.13):
        raise ValueError('Invalid rack outline dimensions/height')
    return bounds,width,length,height


def colour_rack_edges(image,k,d,base,table_z,colour_settings,settings,extension=0.):
    """Return a grounded CAD pose from >=3 supported edges and the orange NE L.

    Bounds are [xmin,xmax,ymin,ymax] of the actual UPPER lid, not the mesh's
    overall bounds. Green strip outer edges follow those bounds. The orange L
    replaces the two green ends at CAD (xmax,ymax). No image bounding-box corner
    is used as a measured landmark, and missing edges are not fabricated.
    """
    bounds,width,length,height=edge_geometry(settings,extension)
    if image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3:
        raise ValueError('Rack outline requires BGR8')
    if (np.shape(k)!=(3,3) or np.shape(base)!=(4,4) or
            not np.isfinite(base).all() or not np.isfinite(k).all() or
            not np.isfinite(table_z) or min(k[0,0],k[1,1])<=0):
        raise ValueError('Invalid calibrated camera/plane for rack outline')
    plane=table_z+height
    if base[2,3]<=plane+.10:raise ValueError('Rack outline plane too close/behind camera')
    masks=colour_masks(image,colour_settings)
    # Warm table grain shares orange HSV and can connect to the physical L,
    # making its contour much larger than the key. The fluorescent orange tape
    # has a stronger red/green contrast (lab 1.9-2.7 versus wood 1.1-1.25).
    # Keep this key-specific: do not alter jaw segmentation or metric fit limits.
    blue,green,red=cv2.split(image.astype(np.float32))
    key_chroma=(red>=1.35*green)&(red>=1.15*blue)&(red>=green+15.)
    masks['orange']=cv2.bitwise_and(masks['orange'],key_chroma.astype(np.uint8)*255)
    xmin,xmax,ymin,ymax=bounds
    dims=np.array([xmax-xmin,ymax-ymin])

    def deproject(pixels):
        pixels=np.asarray(pixels,float).reshape(-1,2)
        rays=np.c_[cv2.undistortPoints(pixels,k,d).reshape(-1,2),np.ones(len(pixels))]@base[:3,:3].T
        if np.any(rays[:,2]>=-.1):raise ValueError('Rack outline view must face the support plane')
        distance=(plane-base[2,3])/rays[:,2]
        if np.any(distance<=0):raise ValueError('Rack outline plane behind camera')
        return (base[:3,3]+rays*distance[:,None])[:,:2]

    def project(world):
        points=np.c_[world,np.full(len(world),plane)]
        inv=np.linalg.inv(base)
        return cv2.projectPoints(points,cv2.Rodrigues(inv[:3,:3])[0],inv[:3,3],k,d)[0].reshape(-1,2)

    # Each connected boundary can contribute a line direction, including an
    # isolated strip after occlusion. Metric projection removes perspective.
    primary=[];angles=[]
    contours,_=cv2.findContours(masks['green'],cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        if cv2.contourArea(contour)<12:continue
        try:points=deproject(contour.reshape(-1,2)[::2])
        except ValueError:continue
        if len(points)<8:continue
        rect=cv2.minAreaRect(points.astype(np.float32))
        if not .035<=max(rect[1])<=.30:continue
        primary.append(points)
        corners=cv2.boxPoints(rect)
        delta=corners[1]-corners[0]
        angle=np.arctan2(delta[1],delta[0])%(np.pi/2)
        if not any(abs(np.arctan2(np.sin(4*(angle-a)),np.cos(4*(angle-a))))<.06 for a in angles):angles.append(angle)
    if not primary:raise ValueError('Rack outline: no long green edge spans')
    points=np.concatenate(primary)
    keys=[]
    contours,_=cv2.findContours(masks['orange'],cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        if cv2.contourArea(contour)<12:continue
        try:world=deproject(contour.reshape(-1,2))
        except ValueError:continue
        area=cv2.contourArea(world.astype(np.float32))
        rect=cv2.minAreaRect(world.astype(np.float32))
        if .00004<=area<=.00035 and .010<=min(rect[1]) and max(rect[1])<=.028:
            moment=cv2.moments(world.astype(np.float32))
            if abs(moment['m00'])>1e-10:
                keys.append(np.array([moment['m10'],moment['m01']])/moment['m00'])
    if not keys:raise ValueError('Rack outline: orange upper-right orientation L not visible')

    # Centroid seeds translation only. Final pose comes from the outer lines.
    inset=(length*length+length*width-width*width)/(2*(2*length-width))
    key_centre=np.array([xmax-inset,ymax-inset])
    sides=[(0,xmin,-1),(1,ymin,-1),(0,xmax,1),(1,ymax,1)]
    lower=np.array([xmin,ymin]);upper=np.array([xmax,ymax])

    def edge_samples(rot,translation):
        local=(points-translation)@rot
        groups={}
        for edge,(axis,value,outward) in enumerate(sides):
            along=1-axis
            eligible=(abs(local[:,axis]-value)<.010)&(local[:,along]>lower[along]+.006)&(local[:,along]<upper[along]-.006)
            selected=local[eligible];samples=[]
            for left,right in zip(np.linspace(lower[along]+.006,upper[along]-.006,13)[:-1],np.linspace(lower[along]+.006,upper[along]-.006,13)[1:]):
                band=selected[(selected[:,along]>=left)&(selected[:,along]<right)]
                if len(band)<2:continue
                # Outer boundary, rather than the strip centre or inner edge.
                normal=np.quantile(band[:,axis],.9 if outward>0 else .1)
                point=np.empty(2);point[axis]=normal;point[along]=np.median(band[:,along]);samples.append(point)
            if len(samples)<5:continue
            samples=np.array(samples)
            if np.ptp(samples[:,along])<.45*dims[along]:continue
            groups[edge]=samples@rot.T+translation
        return groups

    def key_support(rot,translation):
        # Sample the two arms and their empty inner quadrant. This tests actual
        # colour support, not an assumed corner at a component bounding box.
        local=np.array([[xmax-length*f,ymax-width*.5] for f in [.45,.65,.85]]+
                       [[xmax-width*.5,ymax-length*f] for f in [.45,.65,.85]]+
                       [[xmax-length*f,ymax-length*g] for f in [.65,.85] for g in [.65,.85]])
        pixels=np.rint(project(local@rot.T+translation)).astype(int)
        if np.any(pixels<1) or np.any(pixels[:,0]>=image.shape[1]-1) or np.any(pixels[:,1]>=image.shape[0]-1):return False
        values=np.array([np.mean(masks['orange'][y-1:y+2,x-1:x+2]>0) for x,y in pixels])
        return (values[:3]>.5).sum()>=2 and (values[3:6]>.5).sum()>=2 and (values[6:]>.5).sum()<=1

    fits=[]
    for key in keys:
        for angle in angles:
            for turn in range(4):
                yaw=angle+turn*np.pi/2;c,s=np.cos(yaw),np.sin(yaw)
                rot=np.array([[c,-s],[s,c]]);translation=key-rot@key_centre
                groups=edge_samples(rot,translation)
                if len(groups)<3:continue
                subsets=[tuple(groups)]
                if len(groups)==4:subsets+=list(combinations(groups,3))
                for subset in subsets:
                    r=rot.copy();t=translation.copy()
                    world=np.concatenate([groups[e] for e in subset])
                    axes=np.concatenate([np.full(len(groups[e]),sides[e][0],int) for e in subset])
                    constants=np.concatenate([np.full(len(groups[e]),sides[e][1]) for e in subset])
                    for _ in range(5):
                        q=(world-t)@r;residual=q[np.arange(len(q)),axes]-constants
                        jac=np.c_[-(axes==0).astype(float),-(axes==1).astype(float),np.where(axes==0,q[:,1],-q[:,0])]
                        weight=np.sqrt(np.minimum(1.,.001/np.maximum(abs(residual),1e-9)))
                        delta,_,rank,_=np.linalg.lstsq(jac*weight[:,None],-residual*weight,rcond=None)
                        if rank<3:break
                        t+=r@delta[:2];co,si=np.cos(delta[2]),np.sin(delta[2]);r=r@np.array([[co,-si],[si,co]])
                    q=(world-t)@r;residual=q[np.arange(len(q)),axes]-constants
                    rms=float(np.sqrt(np.mean(residual**2)))
                    if rank<3 or rms>.0015 or max(abs(residual))>.0035:continue
                    if not key_support(r,t):continue
                    # A visible continuation outside the known lid contradicts
                    # the model; it is not an occluded fourth edge. This keeps a
                    # larger rectangle from passing on only its other 3 sides.
                    nearby=(points-t)@r
                    nearby=nearby[np.all((nearby>=lower-.020)&(nearby<=upper+.020),axis=1)]
                    if len(nearby) and np.mean(np.any((nearby<lower-.004)|(nearby>upper+.004),axis=1))>.12:continue
                    pose=np.eye(4);pose[:2,:2]=r;pose[:2,3]=t;pose[2,3]=table_z
                    corners=np.array([[xmin,ymin,height],[xmax,ymin,height],[xmax,ymax,height],[xmin,ymax,height]])
                    if not white_lid_support(image,corners,k,d,base,pose,.009,minimum_lightness=70):continue
                    fits.append((len(subset),rms,pose,world,subset))
    if not fits:raise ValueError('Rack outline: need three CAD-aligned edge spans and a correctly placed orange L')
    fits.sort(key=lambda f:(-f[0],f[1]));count,error,pose,world,subset=fits[0]
    for other_count,_,other,_,_ in fits[1:]:
        if other_count<count:continue
        yaw=np.arctan2(other[1,0],other[0,0])-np.arctan2(pose[1,0],pose[0,0])
        if np.linalg.norm(other[:2,3]-pose[:2,3])>.004 or abs(np.arctan2(np.sin(yaw),np.cos(yaw)))>np.deg2rad(5):
            raise ValueError('Rack outline ambiguous: multiple keyed rectangles fit')
    # Independent depth samples lie inside the bands; observed line samples
    # remain distinct and are drawn separately in the diagnostic overlay.
    mid=np.array([[xmin+width/2,(ymin+ymax)/2],[(xmin+xmax)/2,ymin+width/2],
                  [xmax-width/2,(ymin+ymax)/2],[(xmin+xmax)/2,ymax-width/2]])
    sample_pixels=project(mid@pose[:2,:2].T+pose[:2,3])
    for edge in range(4):
        if edge not in subset:sample_pixels[edge]=np.nan
    return pose,sample_pixels,error,count,project(world),subset
