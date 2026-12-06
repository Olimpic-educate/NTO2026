"""Pure OpenCV geometry; camera optical frame follows REP-103."""
import math
import cv2
import numpy as np

PLATE_SIZE=.2
PLATE_Z=.6
PLATE_OFFSET=.2351
OBJECT=np.array([[-.1,.1,0],[.1,.1,0],[.1,-.1,0],[-.1,-.1,0]],np.float64)
# Coordinates relative to blue face: right, up, outward.
POSITIONS={1:(.6,.525,-PLATE_OFFSET),2:(-.6,.525,-PLATE_OFFSET),3:(-.6,.225,-PLATE_OFFSET),4:(.6,.225,-PLATE_OFFSET)}
STATES={'black':'Исправен','brown':'Износ','red':'Дефект'}

def basis(front):
    n=np.array([front[0],front[1],0.],float); n/=np.linalg.norm(n)
    up=np.array([0.,0.,1.]); return np.column_stack((np.cross(up,n),up,n))

def quads(bgr):
    hsv=cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV); mask=cv2.inRange(hsv,(95,100,45),(140,255,255)); contours=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[-2]
    for c in contours:
        if cv2.contourArea(c)<45: continue
        p=cv2.approxPolyDP(c,.035*cv2.arcLength(c,True),True)
        if len(p)!=4 or not cv2.isContourConvex(p): continue
        p=p.reshape(4,2).astype(np.float64); center=p.mean(axis=0); p=p[np.argsort(np.arctan2(p[:,1]-center[1],p[:,0]-center[0]))]; p=np.roll(p,-np.argmin(p.sum(axis=1)),axis=0)
        if p[1,0]<p[3,0]: p=p[[0,3,2,1]]
        if min(np.linalg.norm(p-np.roll(p,1,axis=0),axis=1))<5: continue
        yield p

def estimate(quad,K,D,R,t):
    """Returns base XY, outward direction and error from image and measured TF only."""
    try: result=cv2.solvePnPGeneric(OBJECT,quad,K,D,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error: return None
    if not result[0]: return None
    candidates=[]
    for rv,tv in zip(result[1],result[2]):
        tv=tv.ravel()
        if tv[2]<=0 or np.linalg.norm(tv)>4.5: continue
        A=cv2.Rodrigues(rv)[0]; normal=R@A[:,2]; plate=R@tv+t
        if np.dot(normal,t-plate)<0: normal=-normal
        if abs(normal[2])>.50 or abs(plate[2]-PLATE_Z)>.45: continue
        n=normal[:2]; length=np.linalg.norm(n)
        if length<.1: continue
        n=n/length
        if np.dot(n,(t-plate)[:2])/max(.001,np.linalg.norm((t-plate)[:2]))<.23: continue
        proj=cv2.projectPoints(OBJECT,rv,tv,K,D)[0].reshape(4,2); err=float(np.sqrt(np.mean(np.sum((proj-quad)**2,axis=1))))
        if err>3: continue
        # Ray intersection with known plate height improves range at survey altitude.
        uv=cv2.undistortPoints(np.mean(quad,axis=0).reshape(1,1,2),K,D).ravel(); ray=R@np.array([*uv,1.])
        if abs(ray[2])>.14 and (PLATE_Z-t[2])/ray[2]>0:
            ground=t+ray*((PLATE_Z-t[2])/ray[2]);
            if np.linalg.norm(ground-plate)<.65: plate=.75*ground+.25*plate
        xy=plate[:2]-PLATE_OFFSET*n
        candidates.append((err+6*abs((R@tv+t)[2]-PLATE_Z)+2*abs(normal[2]),xy,n,err))
    if not candidates: return None
    _,xy,n,err=min(candidates,key=lambda v:v[0]); return xy,n,err

def project_insulators(xy,front,K,D,R,t):
    """Stable number convention even when observed from the rear."""
    B=basis(front); center=np.array([*xy,PLATE_Z])+B[:,2]*PLATE_OFFSET
    points=np.array([center+B@np.array(POSITIONS[n]) for n in range(1,5)])
    cam=(R.T@(points-t).T).T; uv=cv2.projectPoints(cam,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
    return [(n,uv[n-1],cam[n-1,2]) for n in range(1,5)]

def color_at(hsv,uv,depth,fx):
    if depth<.2: return None
    x,y=np.round(uv).astype(int); r=max(3,min(22,round(fx*.032/depth)))
    h,w=hsv.shape[:2]
    if x-r<0 or y-r<0 or x+r>=w or y+r>=h: return None
    a=hsv[y-r:y+r+1,x-r:x+r+1]; yy,xx=np.ogrid[-r:r+1,-r:r+1]; disk=xx*xx+yy*yy<=r*r
    H,S,V=a[:,:,0],a[:,:,1],a[:,:,2]
    red=((H<=8)|(H>=171))&(S>=100)&(V>=65)
    brown=(H>=8)&(H<=30)&(S>=85)&(V>=35)&(V<=220)&~red
    black=(V<=65)&(S<=120)
    scores={name:float(np.count_nonzero(mask&disk))/np.count_nonzero(disk) for name,mask in [('red',red),('brown',brown),('black',black)]}
    best=max(scores,key=scores.get)
    if scores[best]<.34 or np.count_nonzero(disk)*scores[best]<9: return None
    return best,scores[best]
