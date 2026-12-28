"""Image geometry and object localization for the storage scene."""
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError


FOCAL = 287.5
CAMERA_Z = 1.21
CAMERA_XY = np.array([.440, .0])
CENTER = 127.5
TABLE_Z = .10
FLOOR_Z = .111
RIM_Z = .218

V, U = np.indices((256,256))
PIXELS = np.stack((U,V),axis=-1)


def to_world(pixel, height):
    pixel = np.asarray(pixel)
    return CAMERA_XY + (pixel - CENTER) * np.array([1,-1]) * ((CAMERA_Z-height)/FOCAL)


def to_pixel(xy, height):
    return CENTER + (np.asarray(xy)-CAMERA_XY) * np.array([1,-1]) * (FOCAL/(CAMERA_Z-height))


def components(mask, min_area=10):
    labels, _ = ndimage.label(mask, structure=np.ones((3,3)))
    for label, bounds in enumerate(ndimage.find_objects(labels),1):
        y, x = np.where(labels[bounds] == label)
        if len(x) >= min_area:
            yield np.column_stack((x+bounds[1].start,y+bounds[0].start))


def rectangle(points):
    """Return center, long-edge unit vector, length and width."""
    if len(points) < 3:
        return None
    try:
        hull = points[ConvexHull(points).vertices]
    except QhullError:
        return None
    edges = np.roll(hull,-1,axis=0) - hull
    directions = edges / np.linalg.norm(edges,axis=1)[:,None]
    normals = directions[:,::-1] * [-1,1]
    a = points @ directions.T
    b = points @ normals.T
    al, ah = a.min(axis=0), a.max(axis=0)
    bl, bh = b.min(axis=0), b.max(axis=0)
    idx = ((ah-al)*(bh-bl)).argmin()
    center = directions[idx]*(al[idx]+ah[idx])/2 + normals[idx]*(bl[idx]+bh[idx])/2
    length = ah[idx]-al[idx]+1
    width = bh[idx]-bl[idx]+1
    axis = directions[idx]
    if width > length:
        axis = normals[idx]
        length, width = width, length
    if axis[0] < 0:
        axis = -axis
    return center, axis, float(length), float(width)


@dataclass
class Box:
    center: np.ndarray
    axis: np.ndarray
    length: float
    depth: float
    is_open: bool

    @property
    def back(self):
        return self.axis[::-1] * [-1,1]

    def point(self, along, back):
        return self.center + along * self.axis + back * self.back

    def contains(self, xy, margin=0):
        p = xy-self.center
        return (np.abs(p @ self.axis) < self.length/2+margin) & (
            np.abs(p @ self.back) < self.depth/2+margin)


def find_box(image):
    r,g,b = np.moveaxis(np.asarray(image,dtype=np.int16),-1,0)
    region = (U>45)&(U<246)&(V>102)&(V<248)
    floor = region&(r>100)&(g>214)&(b>221)&(g-r>14)&(b-g<33)
    blue = region&(b>145)&(b-r>26)&(g-r>11)
    dark = region&(r<112)&(g<142)&(b<177)
    handles=[]
    for pts in components(dark,14):
        rect=rectangle(pts)
        if rect is None:
            continue
        center, axis, length, depth=rect
        if 7<=length<=19 and 3<=depth<=8 and length/depth>1.5:
            handles.append((center,axis))

    # The top projects larger than the bottom. Its small dark handle is near
    # the front edge and runs along the hinge direction.
    candidates=[]
    for pts in components(ndimage.binary_closing(blue,iterations=2),850):
        rect=rectangle(pts)
        if rect is None:
            continue
        center, axis, length, depth=rect
        fill=len(pts)/(length*depth)
        if not (61<=length<=132 and 34<=depth<=94 and fill>.58):
            continue
        inward=axis[::-1]*[-1,1]
        latch=any(
            abs((handle-center)@axis)<length*.23
            and abs((handle-center)@inward)>depth*.25
            and abs((handle-center)@inward)<depth*.54
            and abs(handle_axis@axis)>.83
            for handle,handle_axis in handles
        )
        if latch or (length>81 and depth>53 and fill>.82):
            scale=(CAMERA_Z-RIM_Z)/FOCAL
            candidates.append((len(pts)*fill*(1.4 if latch else 1),Box(
                to_world(center,RIM_Z),axis*[1,-1],length*scale,depth*scale,False)))
    if candidates:
        return max(candidates,key=lambda candidate:candidate[0])[1]

    for pts in components(ndimage.binary_closing(floor,iterations=2),450):
        rect=rectangle(pts)
        if rect is None:
            continue
        center, axis, length, depth=rect
        if not (45<=length<=132 and 24<=depth<=99):
            continue
        fill=len(pts)/(length*depth)
        if fill<.48:
            continue
        axis=axis*[1,-1]
        inward=axis[::-1]*[-1,1]
        center=to_world(center,FLOOR_Z)+inward*.007
        scale=(CAMERA_Z-FLOOR_Z)/FOCAL
        candidates.append((len(pts)*fill,Box(
            center,axis,length*scale+.027,depth*scale+.035,True)))
    return max(candidates,key=lambda candidate:candidate[0])[1] if candidates else None


@dataclass
class Item:
    name: str
    pixel: np.ndarray
    axis: np.ndarray
    score: float
    width: float | None = None

    @property
    def xy(self):
        return to_world(self.pixel, TOP_HEIGHT[self.name])

    @property
    def yaw(self):
        # The fingers translate across the shorter dimension.
        angle=math.atan2(-self.axis[1],self.axis[0])-math.pi/2
        return (angle+math.pi/2)%math.pi-math.pi/2


TOP_HEIGHT = {
    "green": .136,
    "brown": .124,
    "blue": .129,
    "yellow": .128,
    "mug": .162,
    "jar": .126,
    "tube": .155,
}


def cup_candidates(rgb, valid):
    r,g,b = rgb
    neutral = (np.maximum(np.maximum(r,g),b) - np.minimum(np.minimum(r,g),b)) < 36
    darkness = np.minimum(1.,np.maximum(0.,(215.-(r+g+b)/3)/130))*neutral
    brightness = np.clip(((r+g+b)/3-180)/72,0,1)
    scores = np.full((256,256),-1.)
    for radius in (5.,5.7,6.4,7.1):
        v,u = np.mgrid[-10:11,-10:11]
        d=np.hypot(u,v)
        ring=(d>radius-.8)&(d<radius+1.1)
        middle=d<radius-2.
        outer=(d>radius+2)&(d<radius+3.4)
        match=ndimage.correlate(darkness,ring/ring.sum(),mode='constant')
        match-=.35*ndimage.correlate(darkness,outer/outer.sum(),mode='constant')
        match-=.50*ndimage.correlate(darkness,middle/middle.sum(),mode='constant')
        match+=.12*ndimage.correlate(brightness,middle/middle.sum(),mode='constant')
        scores=np.maximum(scores,match)
    allowed=valid & (ndimage.maximum_filter(scores,11)==scores)
    for v,u in zip(*np.where(allowed & (scores>.25))):
        p=np.array([u,v],float)
        yy,xx=np.mgrid[-10:11,-10:11]
        dv=np.hypot(xx,yy)
        if v<10 or u<10 or v>245 or u>245:
            continue
        weights=darkness[v-10:v+11,u-10:u+11]*(dv>6.7)*(dv<10)
        direction=np.array([np.sum(xx*weights),np.sum(yy*weights)])
        if np.linalg.norm(direction)<4:
            direction=np.array([1,0])
        yield Item("mug",p,direction,scores[v,u])


def jar_center(image,prior):
 r,g,b=np.moveaxis(np.asarray(image,dtype=np.int16),-1,0)
 u,v=map(int,np.round(prior))
 coords=PIXELS[max(0,v-14):v+15,max(0,u-14):u+15].reshape(-1,2)
 ux,vy=coords.T
 blue=((b-r>6)&(g-r>4)&(g>75))[vy,ux]
 close=((b-r>14)&(b-g>7)&(r<146)&(b<188))[vy,ux]
 best=(-1e9,prior)
 for x in np.arange(u-4,u+6.1,.5):
  for y in np.arange(v-5,v+5.1,.5):
   d=np.linalg.norm(coords-[x,y],axis=1)
   radial=np.maximum(0,1-abs(d-6.3)/2.1)
   core=np.clip((8-d)/2.5,0,1)
   score=blue@core-.44*np.count_nonzero(blue&(d>=8.)&(d<10.5))+3.0*(close@radial)
   if score>best[0]:best=(score,np.array([x,y]))
 return best


def find_items(image, box):
    rgb = np.moveaxis(np.asarray(image,dtype=np.int16),-1,0)
    r,g,b = rgb
    valid=(U>25)&(U<230)&(V>22)&(V<233)
    if box is not None:
        valid &= ~box.contains(to_world(PIXELS,.143),.023)
        if not box.is_open:
            valid &= ~box.contains(to_world(PIXELS,RIM_Z),.017)

    colorful=(((g-r>15)&(b-r>14))|((b-r>25)&(b-g>10)))&(b>99)
    shapes=[]
    for pts in components(ndimage.binary_closing(colorful&valid,iterations=1),28):
        rect=rectangle(pts)
        if rect is None:
            continue
        p,axis,length,width=rect
        if length>42 or length<7 or width<5:
            continue
        yy,xx=pts[:,1],pts[:,0]
        blue_fraction=np.mean((b-g)[yy,xx]>13)
        density=len(pts)/(length*width)
        shapes.append((p,axis,length,width,blue_fraction,density))
    found={}
    used=[]
    for name in ("green","blue"):
        candidates=[]
        for p,axis,length,width,blue_fraction,density in shapes:
            if any(np.linalg.norm(p-pos)<8 for pos in used):
                continue
            if name=="green":
                if not (length>=18 and width>=13.5) or blue_fraction>.74:
                    continue
                score=2.2 - abs(length-26)/15 - abs(width-18)/12 - blue_fraction*.9 + density*.3
            elif name=="blue":
                if not (14<=length<=30 and width<=18.5 and length/width>=1.25):
                    continue
                score=2.2 - abs(length-22)/12 - abs(width-12)/10 + blue_fraction*.7 + density*.3
            candidates.append(Item(name,p,axis,score))
        if candidates:
            found[name] = max(candidates,key=lambda i:i.score)
            used.append(found[name].pixel)

    warm = (r-b>62)&(g-b>24)&(g-b>.73*(r-g))&(r>130)&valid
    candidates = []
    for pts in components(ndimage.binary_closing(warm,iterations=2),28):
        rect=rectangle(pts)
        if rect is None:
            continue
        p,axis,length,width=rect
        if not (11<=length<=27 and 6<=width<=17):
            continue
        strength=(r-b)[pts[:,1],pts[:,0]].mean()
        score=2. - abs(length-18)/10 - abs(width-11)/8 + strength/210
        candidates.append(Item("yellow",p,axis,score))
    if candidates:
        found["yellow"] = max(candidates,key=lambda i:i.score)
        used.append(found["yellow"].pixel)

    brown = (r-g>26)&(r-b>42)&(r-g>1.13*(g-b))&(r>86)&valid
    candidates=[]
    for pts in components(ndimage.binary_closing(brown,iterations=2),78):
        rect=rectangle(pts)
        if rect is None:
            continue
        p,axis,length,width=rect
        if not (15<=length<=39 and 11<=width<=28):
            continue
        if any(np.linalg.norm(p-pos)<9 for pos in used):
            continue
        density=len(pts)/(length*width)
        score=2.2-abs(length-25)/15-abs(width-18)/12+density*.4
        candidates.append(Item("brown",p,axis,score,width))
    if not candidates:
        edge=(r-g>15)&(r-b>23)&(r-g>.95*(g-b))&valid
        for pts in components(ndimage.binary_closing(edge,iterations=1),17):
            rect=rectangle(pts)
            if rect is None:
                continue
            p,axis,length,width=rect
            if not (14<=length<=33 and 2.2<=width<10.5 and length/width>=1.8):
                continue
            if any(np.linalg.norm(p-pos)<12 for pos in used):
                continue
            score=1.45-abs(length-23)/20+len(pts)/(length*width)*.2
            candidates.append(Item("brown",p,axis,score,width))
    if candidates:
        found["brown"] = max(candidates,key=lambda i:i.score)
        used.append(found["brown"].pixel)

    for p in used:
        valid &= ((PIXELS-p)**2).sum(axis=-1) > 14**2
    jars=[]
    rim = (r<145)&(b-r>16)&(b-g>7)&(g-r>4)&(b<196)&valid
    for pts in components(ndimage.binary_closing(rim,iterations=1),7):
        if max(np.ptp(pts,axis=0))>18 or len(pts)>130:
            continue
        edge=pts.mean(axis=0)
        radial=edge-CENTER
        radial/=max(np.linalg.norm(radial),1)
        p=edge+radial*4.0
        distance=((PIXELS-p)**2).sum(axis=-1)
        cap=(distance<6.6**2)&(b-r>8)&(g-r>6)&(b>177)
        sample=(distance<8.5**2)
        count=np.count_nonzero(cap)
        if count<9 or np.mean(r[sample]<110)>.40:
            continue
        central=(distance<=4.5**2)
        if np.count_nonzero(cap&central)<2:
            continue
        score=2.2+min(count,95)/130-abs(len(pts)-22)/85
        jars.append(Item("jar",p,np.array([0,-1]),score))
    if not jars:
        for p,axis,length,width,blue_fraction,density in shapes:
            if any(np.linalg.norm(p-pos)<11 for pos in used):
                continue
            if not (8<=length<=18.5 and 6<=width and length/width<1.55):
                continue
            score=1.7-abs(length-14)/12-abs(width-12)/12+density*.4
            jars.append(Item("jar",p,axis,score))
    if jars:
        jar=max(jars,key=lambda item:item.score)
        _,jar.pixel=jar_center(image,jar.pixel)
        found["jar"]=jar
        valid &= ((PIXELS-jar.pixel)**2).sum(axis=-1)>14**2
    mugs=list(cup_candidates(rgb,valid))
    if mugs:
        found["mug"]=max(mugs,key=lambda i:i.score)
        valid &= ((PIXELS-found["mug"].pixel)**2).sum(axis=-1)>14**2

    candidates=[]
    for threshold in (12,23):
        pale=(r-b>threshold)&(r>191)&valid
        for pts in components(ndimage.binary_closing(pale,iterations=1),19):
            rect=rectangle(pts)
            if rect is None:
                continue
            p,axis,length,width=rect
            if not (6.0<=length<=15 and 4.8<=width and length/width<1.65):
                continue
            u,v=np.round(p).astype(int)
            yy,xx=pts[:,1],pts[:,0]
            if np.mean((r-g)[yy,xx])>38:
                continue
            if np.mean((r-b)[yy,xx])>106:
                continue
            neighborhood = (r-b)[v-6:v+7,u-6:u+7]
            if neighborhood.size and neighborhood.std()<7:
                continue
            score=2.4-abs(length-10)/5-abs(width-9)/5+len(pts)/(length*width)*.35
            candidates.append(Item("tube",p,np.array([0,-1]),score))
    if candidates:
        found["tube"]=max(candidates,key=lambda i:i.score)
    return found

def locate_handle(image,box):
    r,g,b=np.moveaxis(np.asarray(image,dtype=np.int16),-1,0)
    expected=box.point(0,-box.depth*.37)
    guessed_pixel=to_pixel(expected,.238)
    near=((PIXELS-guessed_pixel)**2).sum(axis=-1)<17**2
    mask=near&(r<130)&(g<155)&(b<188)
    candidates=[]
    for points in components(mask,12):
        rect=rectangle(points)
        if rect is None:
            continue
        center,axis,length,width=rect
        if not (6<=length<=18 and 2.5<=width<=11 and length/width>=1.4):
            continue
        if abs((axis*[1,-1])@box.axis)<.80:
            continue
        score=np.linalg.norm(center-guessed_pixel)+abs(length-11)*.5
        candidates.append((score,to_world(center,.236)))
    return min(candidates,key=lambda c:c[0])[1] if candidates else None

