"""Quick checks of the joined scan and the map clean-up, without Gazebo or ROS."""
from math import pi
from pathlib import Path
import sys,tempfile,zlib
import numpy as np
root=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(root/'vision'))
from scan_merger import MOUNTS,STEP,merge,to_robot
from save_map import FREE,OCCUPIED,UNKNOWN,WALLS,align,read_bays,remove_cars,shift,write_map
from bay_filter import without_cars
from scan_odometry import ScanOdometry
from map_refiner import Drive,between,draw,place,refine,wrap
ok=[]
def check(name,good,info=''):ok.append(bool(good));print('ok  ' if good else 'FAIL',name,info)
front,rear=MOUNTS.values()
def one(angle,r):v=np.full(361,np.inf);v[round((angle+90)*2)]=r;return v
def seen(v,mount):
    m=merge(to_robot(v,-pi/2,pi/360,mount,.05,20));k=np.flatnonzero(np.isfinite(m));return [(round(-180+i*np.degrees(STEP),1),round(m[i],3)) for i in k]
check('front LiDAR straight ahead',seen(one(0,5),front)==[(0.,6.08)],seen(one(0,5),front))
check('rear LiDAR straight back',seen(one(0,5),rear)==[(-180.,6.08)],seen(one(0,5),rear))
s=seen(one(90,3),rear);check('rear LiDAR, its left is the robot right',len(s)==1 and s[0][0]<-90 and abs(s[0][1]-np.hypot(3,1.08))<.001,s)
m=merge(np.array([(4,0.),(2,0.),(9,0.)]));check('nearest point counts',m[360]==2)
check('nothing seen is inf',np.isinf(merge(np.empty((0,2)))).all())
res=.05
def cell(origin,x,y):return tuple(int(np.floor(v)) for v in((y-origin[1])/res+1e-6,(x-origin[0])/res+1e-6))
bays=read_bays();o=np.array((-43.,-46.));g=np.full((1840,1720),FREE,np.int8)
x,y,_=bays[1];tires=[(x+a,y+b) for a in(-.93,.93) for b in(-1.61,1.61)]
pillars=[((j-12.5)*2.7+a,k+b) for k in(-27,-9,9,27) for j in range(0,26,5) for a in(-.21,.21) for b in(-.31,-.21,.21,.31)]   # also 10 cm off
walls=[(0,44.7),(0,-44.7),(41.7,0),(-41.7,0)]
outside=[(38,-45.8),(42.8,3)]
for t in tires+pillars+walls+outside:g[cell(o,*t)]=OCCUPIED
c=remove_cars(g,res,o,bays)
check('tires erased',all(c[cell(o,*t)]==FREE for t in tires))
check('points outside the building dropped',all(c[cell(o,*t)]==UNKNOWN for t in outside))
check('pillars and walls kept, even 10 cm off',all(c[cell(o,*t)]==OCCUPIED for t in pillars+walls))
def view(p,q):d=np.array(p)-q[:2];return np.hypot(*d.T),np.arctan2(d[:,1],d[:,0])-q[2]
q=np.array((-29.5,-36,.4));left=[np.isfinite(without_cars(*view(p,q+e),q,bays)) for e in((0,0,0),(.1,-.1,0)) for p in(tires,pillars+walls)]
check('AMCL gets no tires but every pillar and wall, also 14 cm off',not left[0].any() and left[1].all() and not left[2].any() and left[3].all())
t=np.linspace(-43,43,3000);X,Y=WALLS;ring=np.concatenate([np.stack(np.broadcast_arrays(*v),1) for v in((t*.95,Y),(t*.75,-Y),(X,t),(-X,t))])
off=np.array((.12,-.09,np.radians(.4)));fix=align(shift(ring,off))
check('map turned to fit the outer walls',np.hypot(*(shift(shift(ring,off),fix)-ring).T).max()<.002,(np.degrees(fix[2]).round(3),fix[:2].round(3)))
# A drive around a hall with pillars. Odometry counts turns 4 % short, SLAM is up to 25 cm and 1 degree off.
rng=np.random.default_rng(3);box=lambda x,y,a,b:[(x-a,y-b,x+a,y-b),(x+a,y-b,x+a,y+b),(x+a,y+b,x-a,y+b),(x-a,y+b,x-a,y-b)]
S=np.array(box(0,0,20,14)+[e for x in(-10,0,10) for y in(-5,5) for e in box(x,y,.22,.22)])
def scan(q):
    t=np.radians(np.arange(0,360,.5))+q[2];d=np.stack([np.cos(t),np.sin(t)],1);e=S[:,2:]-S[:,:2];w=S[:,:2]-q[:2]
    with np.errstate(all='ignore'):
        den=d[:,:1]*e[:,1]-d[:,1:]*e[:,0];r=(w[:,0]*e[:,1]-w[:,1]*e[:,0])/den;u=(w[:,0]*d[:,1:]-w[:,1]*d[:,:1])/den
    r=np.where((r>.05)&(u>=0)&(u<=1),r,np.inf).min(1);ok=r<14;r=r+rng.normal(0,.005,len(r));return (np.stack([np.cos(t-q[2]),np.sin(t-q[2])],1)*r[:,None])[ok]
def drive_by(real,wheels):
    s=ScanOdometry();p=[s.update(scan(a),b).copy() for a,b in zip(real,wheels)];p=np.array(p);return np.hypot(*(between(p[0][None],p[-1:])-between(real[:1],real[-1:]))[0,:2])
line=np.array([(-15+.12*i,-12.5,0.) for i in range(100)]);still=np.tile((19.,-9.,0.),(40,1));spin=still+np.arange(40)[:,None]*(.15,0,0)
a=drive_by(line,line);check('driving along a wall counts as driving',a<.1,f'{a*1000:.0f} mm off after 12 m')
a=drive_by(still,spin);check('spinning wheels count as standing',a<.1,f'{a*1000:.0f} mm off, wheels {spin[-1,0]-19:.1f} m')
true=[];corner=[(-15,-10),(15,-10),(15,10),(-15,10),(-15,0),(15,0)];h=0.
for a,b in zip(corner,corner[1:]):
    n=np.arctan2(b[1]-a[1],b[0]-a[0]);d=wrap(n-h);true+=[(*a,h+d*v) for v in np.linspace(0,1,12)[1:]];h=h+d
    true+=[(*(np.array(a)+(np.array(b)-a)*v),h) for v in np.linspace(0,1,int(np.hypot(b[0]-a[0],b[1]-a[1])/.5)+1)[1:]]
true=np.array(true);step=between(true[:-1],true[1:]);odo=[(0.,0.,0.)];drive=Drive()
for m in step:x,y,a=odo[-1];odo.append((x+np.cos(a)*m[0]-np.sin(a)*m[1],y+np.sin(a)*m[0]+np.cos(a)*m[1],a+m[2]*.96))
wave=np.sin(np.arange(len(true))/25)[:,None]*(.25,-.2,np.radians(1));slam=true+wave
kept=[drive.add(scan(q),o,l) for q,o,l in zip(true,odo,slam)]
true=true[kept];wave=wave[kept];got=refine(drive,true[0]);gone=np.hypot(*(got-true)[:,:2].T);turn=np.abs(np.degrees(wrap(got[:,2]-true[:,2])))
check('drive straightened',len(got)==len(true) and gone.max()<.03 and turn.max()<.1,f'{len(got)} scans, position off by {np.hypot(*wave[:,:2].T).max()*1000:.0f} -> {gone.max()*1000:.0f} mm, heading by {np.degrees(np.abs(wave[:,2]).max()):.1f} -> {turn.max():.2f} deg')
grid,low=draw(drive,got);xy=(np.argwhere(grid==OCCUPIED)[:,::-1]+.5)*res+low
seg=S[:,2:]-S[:,:2];f=np.clip(((xy[:,None]-S[None,:,:2])*seg).sum(2)/(seg**2).sum(1),0,1);gap=np.linalg.norm(xy[:,None]-S[None,:,:2]-f[...,None]*seg,axis=2).min(1)
check('drawn cells lie on walls and pillars',gap.max()<.08 and (grid==FREE).sum()*res**2>800,f'largest {gap.max()*1000:.0f} mm, free {(grid==FREE).sum()*res**2:.0f} m2')
with tempfile.TemporaryDirectory() as d:
    write_map(Path(d)/'m',np.array([[OCCUPIED,FREE],[UNKNOWN,FREE]],np.int8),res,(1,2))
    raw=(Path(d)/'m.png').read_bytes();i=raw.index(b'IDAT');pix=zlib.decompress(raw[i+4:i+4+int.from_bytes(raw[i-4:i],'big')])
    check('picture is top row first',list(pix)==[0,205,254,0,0,254],list(pix))
sys.exit(not all(ok))
