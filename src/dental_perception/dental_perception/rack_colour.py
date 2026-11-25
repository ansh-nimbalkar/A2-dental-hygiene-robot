"""Metric rack pose from deliberately placed green/orange tape pads."""
from itertools import combinations,permutations
import cv2
import numpy as np


def colour_masks(image,settings):
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    masks={}
    for name in ('green','orange'):
        lower=np.asarray(settings[name+'_hsv_lower'],np.uint8)
        upper=np.asarray(settings[name+'_hsv_upper'],np.uint8)
        if lower.shape!=(3,) or upper.shape!=(3,) or np.any(lower>upper):
            raise ValueError('Rack HSV bounds require ordered H/S/V triples')
        mask=cv2.inRange(hsv,lower,upper)
        masks[name]=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    return masks


def colour_rack_pose(image,cad,k,d,base,table_z,settings,masks=None):
    """Fit a proper in-plane rigid transform to identified pad centres.

    Three green pads and one orange pad occupy the configured outer fasteners.
    At least three pads, including orange, are required. Missing pads are never
    inferred from a previous frame. Exposure-time camera TF and known lid height
    map centroids to the horizontal lid plane; depth validates this independently.
    """
    cad=np.asarray(cad,float)[:4]
    colours=settings['pad_colours']
    if colours.count('orange')!=1 or colours.count('green')!=3 or len(colours)!=4:
        raise ValueError('Rack tape layout requires three green pads and one orange pad')
    if cad.shape!=(4,3) or not np.isfinite(cad).all() or np.ptp(cad[:,2])>1e-6:
        raise ValueError('Rack tape pads require four coplanar CAD fasteners')
    size=float(settings['pad_size_m'])
    minimum=float(settings.get('pad_min_size_m',.004));maximum=float(settings.get('pad_max_size_m',.035))
    if not .002<=minimum<=size<=maximum<=.050:
        raise ValueError('Rack pad sizes require 2 mm <= minimum <= sample size <= maximum <= 50 mm')
    height=table_z+cad[0,2]
    masks=colour_masks(image,settings) if masks is None else masks
    def deproject(pixels):
        rays=np.c_[cv2.undistortPoints(np.asarray(pixels,float),k,d).reshape(-1,2),np.ones(len(pixels))]@base[:3,:3].T
        if np.any(rays[:,2]>=-.1):raise ValueError('Rack tape view is not directed towards table')
        distance=(height-base[2,3])/rays[:,2]
        if np.any(distance<=0):raise ValueError('Rack tape plane is behind camera')
        return (base[:3,3]+rays*distance[:,None])[:,:2]
    blobs={};diagnostics={}
    for name,mask in masks.items():
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        found=[];regions=0;size_rejected=0;shape_rejected=0
        for contour in contours:
            if cv2.contourArea(contour)<8:continue
            regions+=1
            polygon=deproject(contour.reshape(-1,2))
            area=cv2.contourArea(polygon.astype(np.float32))
            _,dimensions,_=cv2.minAreaRect(polygon.astype(np.float32))
            short,long=sorted(dimensions)
            # Patch centres identify the CAD features; their edges need not be
            # identical 8 mm squares. Hand-cut rectangles can be considerably
            # larger. Metric size bounds still exclude large background regions.
            if short<minimum or long>maximum or not .5*minimum**2<=area<=maximum**2:
                size_rejected+=1;continue
            solidity=cv2.contourArea(contour)/max(1.,cv2.contourArea(cv2.convexHull(contour)))
            if long/short>3. or area/(short*long)<.5 or solidity<.75:
                shape_rejected+=1;continue
            moment=cv2.moments(contour)
            pixel=np.array([moment['m10']/moment['m00'],moment['m01']/moment['m00']])
            found.append((pixel,deproject([pixel])[0]))
        if len(found)>12:raise ValueError('Too many same-colour pads; keep other coloured objects outside rack view')
        blobs[name]=found
        diagnostics[name]=f'{regions} regions, {size_rejected} size/{shape_rejected} shape rejects, {np.count_nonzero(mask)} mask pixels'
    if not blobs['orange'] or len(blobs['green'])<2:
        raise ValueError(f'Rack tape: {len(blobs["green"])} green, {len(blobs["orange"])} orange pads; need orange + at least two green. Green: {diagnostics["green"]}; orange: {diagnostics["orange"]}')
    anchor=colours.index('orange');references=[i for i,c in enumerate(colours) if c=='green']
    fits=[]
    for orange in blobs['orange']:
        for count in [3,2]:
            if len(blobs['green'])<count:continue
            for subset in combinations(references,count):
                ids=[anchor,*subset];a=cad[ids,:2]
                expected=np.linalg.norm(a[:,None]-a[None,:],axis=2)
                for selected in permutations(blobs['green'],count):
                    values=[orange,*selected];b=np.array([v[1] for v in values])
                    if np.max(abs(np.linalg.norm(b[:,None]-b[None,:],axis=2)-expected))>.005:continue
                    aa=a-a.mean(0);bb=b-b.mean(0)
                    yaw=np.arctan2(np.sum(aa[:,0]*bb[:,1]-aa[:,1]*bb[:,0]),np.sum(aa*bb))
                    co,si=np.cos(yaw),np.sin(yaw);rot=np.array([[co,-si],[si,co]])
                    xy=b.mean(0)-rot@a.mean(0)
                    errors=np.linalg.norm(a@rot.T+xy-b,axis=1);rms=float(np.sqrt(np.mean(errors**2)))
                    if rms>.002 or errors.max()>.003:continue
                    pixels=np.full((4,2),np.nan);pixels[ids]=np.array([v[0] for v in values])
                    fits.append((len(ids),rms,yaw,xy,pixels))
    if not fits:raise ValueError('Coloured pads do not match rack fastener spacing; check pad centres/colours')
    fits.sort(key=lambda f:(-f[0],f[1]));count,error,yaw,xy,pixels=fits[0]
    for _,_,other,position,_ in fits[1:]:
        difference=abs(np.arctan2(np.sin(other-yaw),np.cos(other-yaw)))
        if difference>np.deg2rad(5) or np.linalg.norm(position-xy)>.004:
            raise ValueError('Coloured rack layout ambiguous; multiple positions/orientations fit')
    co,si=np.cos(yaw),np.sin(yaw);pose=np.eye(4)
    pose[:3,:3]=[[co,-si,0],[si,co,0],[0,0,1]];pose[:2,3]=xy;pose[2,3]=table_z
    return pose,pixels,error


def verify_colour_depth(depth,pixels,k,d,base,height,pad_size):
    """Optional robust check on flat pad interiors, never on the entrance hole.

    Sparse/noisy stereo returns are diagnostic. Three consistent, well-supported
    pads disagreeing with the known plane by >12 mm reject the measurement.
    """
    if depth is None:return 'depth unavailable'
    offsets=[]
    radius=max(2,int(round(.30*pad_size*min(k[0,0],k[1,1])/max(.15,base[2,3]-height))))
    for pixel in pixels:
        if not np.isfinite(pixel).all():continue
        x,y=np.rint(pixel).astype(int)
        x0,x1=max(0,x-radius),min(depth.shape[1],x+radius+1)
        y0,y1=max(0,y-radius),min(depth.shape[0],y+radius+1)
        if x0>=x1 or y0>=y1:continue
        yy,xx=np.mgrid[y0:y1,x0:x1];z=depth[y0:y1,x0:x1].ravel()
        good=np.isfinite(z)&(z>.15)&(z<1.5)
        if good.sum()<8 or good.mean()<.4:continue
        rays=np.c_[cv2.undistortPoints(np.c_[xx.ravel()[good],yy.ravel()[good]].astype(float),k,d).reshape(-1,2),np.ones(good.sum())]
        world=(rays*z[good,None])@base[:3,:3].T+base[:3,3]
        residual=world[:,2]-height;mid=float(np.median(residual))
        if np.median(abs(residual-mid))<=.004:offsets.append(mid)
    if not offsets:return 'depth sparse/noisy'
    mid=float(np.median(offsets));consistent=np.array(offsets)[abs(np.array(offsets)-mid)<=.004]
    if len(consistent)>=3 and abs(float(np.median(consistent)))>.012:
        raise ValueError(f'Colour/depth height disagreement {mid*1000:+.1f} mm on {len(consistent)} pads; check camera/table geometry')
    return f'depth {mid*1000:+.1f}mm/{len(offsets)} pads'
