"""Shared tape segmentation and independent flat-surface depth verification."""
import cv2
import numpy as np


def colour_masks(image,settings):
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    masks={}
    for name in ('green','orange'):
        lower=np.asarray(settings[name+'_hsv_lower'],float)
        upper=np.asarray(settings[name+'_hsv_upper'],float)
        if (lower.shape!=(3,) or upper.shape!=(3,) or
                not np.isfinite([lower,upper]).all() or
                np.any(lower<0) or np.any(upper<0) or
                np.any(lower>[179,255,255]) or np.any(upper>[179,255,255]) or
                np.any(lower[1:]>upper[1:])):
            raise ValueError('Rack HSV bounds require valid H/S/V triples and ordered S/V')
        if lower[0]>upper[0]:
            high=cv2.inRange(hsv,lower,np.array([179,upper[1],upper[2]]))
            low=cv2.inRange(hsv,np.array([0,lower[1],lower[2]]),upper)
            mask=cv2.bitwise_or(high,low)
        else:
            mask=cv2.inRange(hsv,lower,upper)
        if name=='green':
            # Same chromatic support as C++ tape_colour_mask(). Keep the
            # original dominant-green branch, including moderately desaturated
            # tape. Sanded tape under blue lighting can instead be saturated
            # cyan-green: accept its low red channel without requiring G > B.
            # HSV alone includes the blue-lit white plastic in these captures.
            blue,green,red=cv2.split(image.astype(np.float32))
            other=np.maximum(blue,red)
            dominant=(green>=1.05*other)&(green>=other+8.)
            cyan=(green>=.90*blue)&(red<=.30*np.maximum(blue,green))&(green>=red+12.)
            excess=dominant|cyan
            mask=cv2.bitwise_and(mask,excess.astype(np.uint8)*255)
            mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        masks[name]=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    return masks


def white_lid_support(image,cad,k,d,base,pose,inset=.008,minimum_lightness=110):
    """Check plastic just inward of the outline corners, clear of the black tool.

    Each corner samples small patches inboard along both axes. The
    warm wooden worktop fails this colour check even when its hue resembles tape.
    """
    signs=np.sign(cad[:4,:2].mean(0)-cad[:4,:2])
    points=np.repeat(cad[:4],3,axis=0)
    steps=np.array([[inset,0],[0,inset],[inset,inset]])
    points[:,:2]+=(signs[:,None,:]*steps).reshape(-1,2)
    camera=np.linalg.inv(base)@pose
    if np.any((points@camera[:3,:3].T+camera[:3,3])[:,2]<=0):return False
    pixels=cv2.projectPoints(points,cv2.Rodrigues(camera[:3,:3])[0],camera[:3,3],k,d)[0].reshape(4,3,2)
    supported=0
    for corner in pixels:
        white_neighbour=False
        for x,y in np.rint(corner).astype(int):
            if x<2 or y<2 or x>=image.shape[1]-2 or y>=image.shape[0]-2:continue
            patch=cv2.cvtColor(image[y-2:y+3,x-2:x+3],cv2.COLOR_BGR2LAB).astype(float)
            lightness,a,b=np.moveaxis(patch,-1,0)
            white=(lightness>=minimum_lightness)&(b<=138)&(np.hypot(a-128,b-128)<=45)
            if white.mean()>=.6:white_neighbour=True;break
        if white_neighbour:supported+=1
    return supported>=3


def surface_depth_offset(depth,pixel,k,d,base,height,sample_width):
    """Median world-Z residual from a well-supported, locally flat strip interior."""
    radius=max(2,int(round(.30*sample_width*min(k[0,0],k[1,1])/max(.15,base[2,3]-height))))
    x,y=np.rint(pixel).astype(int)
    x0,x1=max(0,x-radius),min(depth.shape[1],x+radius+1)
    y0,y1=max(0,y-radius),min(depth.shape[0],y+radius+1)
    if x0>=x1 or y0>=y1:return None
    yy,xx=np.mgrid[y0:y1,x0:x1]
    z=depth[y0:y1,x0:x1].ravel()
    good=np.isfinite(z)&(z>.15)&(z<1.5)
    if good.sum()<8 or good.mean()<.4:return None
    pixels=np.c_[xx.ravel()[good],yy.ravel()[good]].astype(float)
    rays=np.c_[cv2.undistortPoints(pixels,k,d).reshape(-1,2),np.ones(good.sum())]
    residual=(rays@base[2,:3])*z[good]+base[2,3]-height
    mid=float(np.median(residual))
    return mid if np.median(abs(residual-mid))<=.004 else None


def verify_colour_depth(depth,pixels,k,d,base,height,sample_width,sample_label='surfaces'):
    """Three consistent, supported surface heights can veto the colour pose."""
    if depth is None:return 'depth unavailable'
    offsets=[]
    for pixel in pixels:
        if np.isfinite(pixel).all():
            offset=surface_depth_offset(depth,pixel,k,d,base,height,sample_width)
            if offset is not None:offsets.append(offset)
    if not offsets:return 'depth sparse/noisy'
    mid=float(np.median(offsets));consistent=np.array(offsets)[abs(np.array(offsets)-mid)<=.004]
    if len(consistent)>=3 and abs(float(np.median(consistent)))>.012:
        raise ValueError(f'Colour/depth height disagreement {mid*1000:+.1f} mm on {len(consistent)} {sample_label}; check camera/table geometry')
    return f'depth {mid*1000:+.1f}mm/{len(offsets)} {sample_label}'
