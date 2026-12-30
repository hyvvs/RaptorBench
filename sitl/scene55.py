"""Small CPU rasterizer for synthetic bird imagery, not photorealistic footage.

Birds are articulated 3-D polygons in camera space. The environment is built
from projected scenery layers with parallax. No external images are loaded.
"""
from functools import lru_cache
import math
import random

import cv2
import numpy as np


def path(t, behaviour):
    """Illustrative 3-D trajectories in metres, relative to a fixed camera."""
    a = .55*t
    if behaviour == 'soar':
        return (43 + 6*math.cos(a), 5*math.sin(a), -1.5*t)
    if behaviour == 'circle':
        return (49 + 4*math.cos(1.7*a), 7*math.sin(1.7*a), -1.)
    if behaviour == 'perch':
        return (23., -2., 2.)
    if behaviour == 'dive':
        return (58 - 3*t, 3 + t, -5 + 2.4*t*t)
    if behaviour == 'migrate':
        return (49 + 4*t, -3 + 5*t, .1*t)
    if behaviour == 'flock':
        return (40 + 2*t, -5 + 6*t, .15*math.sin(6*t))
    if behaviour == 'flap':
        return (34 + 2*t, 2*t, .16*math.cos(14*t))
    return (38 + 2*t, 1 + 3*t, .4*t)


@lru_cache(maxsize=3)
def _landscape(seed, environment, width, height):
    """Haze and horizon layers with ridgelines, coast, canopies or buildings."""
    rng = random.Random(seed)
    color = np.array([202, 141, 78])
    y = np.linspace(0., 1., height)[:, None]
    sky = (color + np.minimum(1, y/.75)*[37, 83, 134]).astype('uint8')
    canvas = np.repeat(sky[:, None, :], width, 1)
    noise = np.random.default_rng(seed).integers(0, 38, size=(21, 12), dtype=np.uint8)
    clouds = cv2.resize(noise, (width, height), interpolation=cv2.INTER_CUBIC)
    canvas = cv2.add(canvas, cv2.merge([clouds]*3))
    hills = environment in ('rocks', 'valley', 'cliffs')
    water = environment in ('wetlands', 'cliffs')
    for layer, ink in enumerate([(193, 172, 142), (139, 139, 106), (94, 123, 86)]):
        if environment == 'rocks':
            ink = [(186, 178, 159), (146, 141, 132), (101, 114, 125)][layer]
        y0 = (.54 if hills else .62) + .086*layer
        ridge = []
        for x in range(0, width+40, 35):
            f = x/width
            h = (.12 if hills else .049)*math.sin(f*13+layer+seed)
            if environment == 'valley':
                h -= .42*abs(f-.5)
            if environment == 'cliffs':
                h -= .17*(f < .51)
            ridge.append((x, int(height*(y0+h+rng.uniform(-.031, .031)))))
        cv2.fillPoly(canvas, [np.int32(ridge+[(width, height), (0, height)])], ink)
    if water:
        cv2.rectangle(canvas, (0, int(.76*height)), (width, height), (157, 145, 95), -1)
        for _ in range(290):
            u,v = rng.randrange(width),rng.randrange(round(.76*height), height)
            cv2.line(canvas, (u,v), (u+rng.randrange(3,44),v), (185, 171, 120), 1)
    if environment in ('fields', 'rural'):
        for i in range(-4, 6):
            u,v = int(width*(.5+.09*i)),int(.79*height)
            cv2.fillPoly(canvas, [np.int32([(u, v), (u+width//12, v),
                                            (u+70*(i+1),height), (u+70*i,height)])],
                         [(107, 151, 154), (76, 134, 116)][i%2])
    if environment in ('rural','forest','hills','valley'):
        for _ in range(170 if environment == 'forest' else 36):
            x = rng.randrange(width)
            y = int(height*(.76 + .15*rng.random()))
            size = rng.randrange(16, 185 if environment == 'forest' else 78)
            green = rng.randrange(70, 116)
            cv2.line(canvas, (x, y-size), (x, y+5), (61,78,83), max(1,size//25))
            for j in range(5):
                top = y-size+j*size//6
                extent = int(size*(.06+j*.028))
                cv2.fillPoly(canvas,[np.int32([(x,top), (x-extent,top+size//3),
                                                (x+extent,top+size//3)])],
                             (green-30,green-j*4,green-53))
        if environment == 'rural':
            for j in range(5):
                x,y = int(width*(.37+j*.054)),int(height*(.79+.01*j))
                cv2.rectangle(canvas,(x-15,y-20),(x+15,y),(177,194,225),-1)
                cv2.fillPoly(canvas,[np.int32([(x-20,y-20),(x,y-34),(x+20,y-20)])],
                             (70,88,158))
    # Colour variations stay attached to the scenery between exposures.
    # Leave the sky smooth so small dark objects remain a useful control.
    texture = np.random.default_rng(seed+17).integers(0, 15, (height//6,width//6),
                                                     dtype=np.uint8)
    grain = cv2.resize(texture,(width,height),interpolation=cv2.INTER_LINEAR)
    grain[canvas[:,:,0] >= 200] = 0
    canvas = cv2.add(canvas,cv2.merge([grain]*3))
    canvas.flags.writeable = False
    return canvas


def _bird(behaviour, t, index, size):
    """Body, head, bill, tail and primary feathers, all in metres."""
    phase = 2*math.pi*2.35*t + index*1.1
    flap = behaviour in ('flap', 'flock', 'migrate')
    sweep = .54 if behaviour == 'dive' else .12
    angle = .76*math.sin(phase) if flap else .12
    bank = .39*math.sin(.9*t) if behaviour in ('soar','circle') else .14*math.cos(.85*t)
    heading = .29 + .31*math.sin(.8*t) if behaviour != 'circle' else .91*t
    nose = -.19 if behaviour != 'dive' else -.7
    if behaviour == 'perch':
        heading,nose = 1.24,1.14
    def pitch(v):
        return math.cos(v),math.sin(v)
    c,s = pitch(bank)
    a,b = pitch(nose)
    r,q = pitch(heading)
    rotation = (np.array([[r,-q,0],[q,r,0],[0,0,1.]]) @
                np.array([[a,0,b],[0,1.,0],[-b,0,a]]) @
                np.array([[1.,0,0],[0,c,-s],[0,s,c]]))
    dark, light = ((31,41,57), (69,90,110)) if index != 2 else ((58,68,72),(90,112,126))
    pieces = []
    def add(vertices, ink):
        pieces.append((np.asarray(vertices)*size @ rotation.T,ink))
    for sign in (-1,1):
        def wing(x,y):
            if behaviour == 'perch':
                return x-.41*y, sign*.1*y, .025*y
            return x-sweep*y,sign*y*math.cos(angle), -y*math.sin(angle) + .12*y*y
        add([wing(x,y) for x,y in [(0,.02),(.13,.36),(.11,.63),(.06,.83),(-.07,1.),
                                     (-.19,.76),(-.25,.6),(-.26,.24),(-.17,.03)]], dark)
        add([wing(x,y) for x,y in [(.02,.07),(.09,.45),(.02,.73),(-.09,.57),(-.15,.2)]], light)
        for n in range(6):
            x = .11-.043*n
            add([wing(x,.68),wing(x-.024,1.07-.02*n),
                 wing(x-.058,1.-.025*n),wing(x-.05,.64)], dark)
    add([(-.09,0,0),(-.44,-.145,0),(-.5,0,.03),(-.44,.145,0)], dark)
    for i in (-1,0,1):
        add([(-.22,0,-.015),(-.46,i*.062,-.01),(-.44,i*.062+.019,-.01)], light)
    for base,radius,ink in [((0,0,0),(.32,.095,.105),dark),
                            ((.265,0,-.04),(.09,.078,.079),(112,132,165))]:
        for axis in (1,2):
            ring=[]
            for theta in np.arange(12)*math.pi/6:
                p=list(base)
                p[0]+=radius[0]*math.cos(theta)
                p[axis]+=radius[axis]*math.sin(theta)
                ring.append(p)
            add(ring,ink)
    add([(.31,-.02,-.06),(.41,0,-.05),(.33,.02,0)],(35,134,188))
    return pieces


def _draw(img, mesh, point, offset, focal, shake):
    h,w=img.shape[:2]
    vertices=np.vstack([p for p,ink in mesh])+point
    if np.min(vertices[:,0])<=.1:
        return None
    vertices[:,1]-=offset
    screen=vertices[:,1:]*(focal/vertices[:,:1]) + [w/2+shake[0],h/2+shake[1]]
    if np.abs(screen).max()>1e6:
        return None
    low,high=screen.min(axis=0),screen.max(axis=0)
    a,b=max(0,math.floor(low[0])),max(0,math.floor(low[1]))
    c,d=min(w,math.ceil(high[0])+1),min(h,math.ceil(high[1])+1)
    if c-a<2 or d-b<2:
        return None
    pixels=np.rint(screen*16).astype(np.int32)
    k=0
    for polygon,ink in mesh:
        n=len(polygon)
        cv2.fillPoly(img,[pixels[k:k+n]],ink,lineType=cv2.LINE_AA,shift=4)
        k+=n
    return (a,b,c,d)


def _effect(img, scene, elapsed, eye):
    weather=scene['weather']
    h,w=img.shape[:2]
    if weather=='glare':
        img=cv2.convertScaleAbs(img,alpha=.72,beta=68)
    elif weather=='fog':
        img=cv2.convertScaleAbs(img,alpha=.32,beta=150)
        img=cv2.GaussianBlur(img,(7,7),1.25)
    elif weather=='dusk':
        img=cv2.convertScaleAbs(img,alpha=.32,beta=8)
    elif weather=='overcast':
        img=cv2.convertScaleAbs(img,alpha=.84,beta=14)
    elif weather=='vibration':
        kernel=np.zeros((5,9),dtype=np.float32)
        cv2.line(kernel,(0,0),(8,4),1.,1)
        img=cv2.filter2D(img,-1,kernel/kernel.sum())
    elif weather=='rain':
        rng=random.Random((scene['seed']<<30) ^ round(elapsed*1000) ^ eye)
        for _ in range(420):
            x,y=rng.randrange(w),rng.randrange(h)
            cv2.line(img,(x,y),(x-4,y+12),(198,198,198),1,cv2.LINE_AA)
        img=cv2.GaussianBlur(img,(3,3),.64)
    return img


def stereo(scene, xyz, elapsed, width, height, focal, baseline):
    """Return left and right BGR frames plus a separate left-image reference."""
    seed=scene['seed']
    shake_mag=2.1 if scene['weather']=='vibration' else .45
    shake=(shake_mag*math.sin(104.65*elapsed+seed),shake_mag*.52*math.cos(88.*elapsed))
    ground=_landscape(seed,scene['environment'],width+96,height+48)
    world=[]
    if xyz is not None:
        x,y,z=xyz
        size=.51 if scene['challenge']=='small' else 1.
        world.append((0,xyz,_bird(scene['behaviour'],elapsed,0,size)))
        if scene['behaviour']=='flock':
            for i,(dy,dz) in enumerate([(3.7,-1.),(-5.,.75),(-2.2,-1.7)],1):
                world.append((i,(x+i,y+dy,z+dz),_bird('flock',elapsed,i,size)))
        elif scene['challenge'] in ('passing','crossing'):
            dy=6*math.sin((elapsed-.56)*1.6)
            dz=.08 if scene['challenge']=='crossing' else -.92
            world.append((1,(x+1.9,y+dy,z+dz),_bird('glide',elapsed,1,size)))
    views=[]
    truth=[]
    for eye,offset in enumerate((-baseline/2,baseline/2)):
        crop_x=round(48+23*math.sin(.72*elapsed)-shake[0]+focal*offset/168)
        crop_y=round(24+7*math.sin(.83*elapsed)-shake[1])
        img=ground[crop_y:crop_y+height,crop_x:crop_x+width].copy()
        if scene['weather'] in ('sun','glare'):
            u,v=width//2+int(width*.11*math.sin(elapsed)),int(height*.42)
            cv2.circle(img,(u,v),36,(251,254,255),-1,cv2.LINE_AA)
        if xyz is not None and scene['behaviour']=='perch' and x>1:
            u=round(width/2+(y-offset)*focal/x+shake[0])
            v=round(height/2+(z+.31)*focal/x+shake[1])
            if -width<u<width*2 and -height<v<height*2:
                cv2.line(img,(u+83,height),(u-16,v-5),(38,68,85),8,cv2.LINE_AA)
                cv2.line(img,(u+13,v+30),(u-68,v-22),(46,73,93),4,cv2.LINE_AA)
        for index,point,mesh in sorted(world,key=lambda o:-o[1][0]):
            box=_draw(img,mesh,point,offset,focal,shake)
            if box and eye==0:
                truth.append(dict(id=index,box=box,label='bird',range_m=math.hypot(*point)))
        if scene['challenge']=='branches':
            x=int(width*.5+139*math.sin(elapsed+seed)-focal*offset/12)
            tone=(45,58,77)
            cv2.line(img,(x-201,height),(x+50,height//3),tone,19,cv2.LINE_AA)
            for i in range(7):
                start=x-90+i*21,height//2+137-i*45
                end=start[0]+(-1)**i*(103+i*11),start[1]-103
                cv2.line(img,start,end,tone,7,cv2.LINE_AA)
        views.append(_effect(img,scene,elapsed,eye))
    return views[0], views[1], truth
