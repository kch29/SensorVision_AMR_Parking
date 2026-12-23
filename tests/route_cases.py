"""Quick checks of the way to a bay with computed scans. No Gazebo or ROS needed.

    python3 tests/route_cases.py [fit]

Drives vision/route_logic.py through the real car park plan with the parked cars of data/bays.csv.
fit prints how well right and wrong positions fit the map, to choose MIN_FIT.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import csv,math,sys,time
from multiprocessing import Pool
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
root=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(root/'vision'))
from bay_filter import without_cars
from route_logic import AISLES,LANES,Router,View,WallMap,goal_pose,length,nearest_bay,not_own,plan,visible,wrap
from save_map import read_bays
BAYS=np.array(read_bays(),float);ROWS=list(csv.DictReader(open(root/'data/bays.csv')));NAME=[r['bay'] for r in ROWS]
ANGLES=-math.pi+np.arange(720)*math.pi/360
def walls():
    out=[]
    for m in ET.parse(root/'worlds/parking.sdf').getroot().iter('model'):
        if not m.get('name').startswith('deck'):continue
        for c in m.iter('collision'):
            p=[float(v) for v in c.findtext('pose').split()];s=[float(v) for v in c.find('geometry').findtext('.//size').split()]
            if p[2]-s[2]/2<.075<p[2]+s[2]/2:out.append((p[0],p[1],s[0]/2,s[1]/2))
    return np.array(out)
def tires(bays):return np.array([(b[0]+x,b[1]+y,.11,.20) for b in bays for x in(.825,-.825) for y in(1.41,-1.41)]).reshape(-1,4)
def scan(pose,boxes,rng):
    """720 ranges from the robot centre; boxes: centre and half size, along the walls"""
    b=boxes[np.hypot(*(np.maximum(0,np.abs(boxes[:,:2]-pose[:2])-boxes[:,2:])).T)<14];a=ANGLES+pose[2];d=np.stack([np.cos(a),np.sin(a)],1);d[np.abs(d)<1e-9]=1e-9
    lo=(b[None,:,:2]-b[None,:,2:]-pose[:2])/d[:,None];hi=(b[None,:,:2]+b[None,:,2:]-pose[:2])/d[:,None]
    near=np.minimum(lo,hi).max(2);far=np.maximum(lo,hi).min(2);r=np.where((near<far)&(near>0),near,np.inf).min(1,initial=np.inf)
    r[r>14]=np.inf;return r+rng.normal(0,.005,720)
def apart(p,boxes,half=(1.06,.56)):
    """Free metres between the robot body, or the car on it, and the nearest box"""
    e=np.stack(np.meshgrid(np.linspace(-half[0],half[0],9),(-half[1],half[1])),-1).reshape(-1,2);c,s=math.cos(p[2]),math.sin(p[2])
    q=np.maximum(0,np.abs((e@np.array(((c,s),(-s,c)))+p[:2])[:,None]-boxes[None,:,:2])-boxes[None,:,2:]);return float(np.hypot(q[...,0],q[...,1]).min())
def xy(r):k=np.isfinite(r);return np.stack([r[k]*np.cos(ANGLES[k]),r[k]*np.sin(ANGLES[k])],1)
def wall_map(boxes):
    res=.05;grid=np.zeros((1927,1717),bool);o=np.array((-42.875,-50.475))
    for x,y,hx,hy in boxes:
        i,j=np.maximum(0,((np.array((x-hx,y-hy))-o)/res).astype(int)),((np.array((x+hx,y+hy))-o)/res).astype(int)+1;grid[i[1]:j[1],i[0]:j[0]]=True
    return WallMap(grid,res,o)
WALLS=walls();TAKEN=BAYS[[r['occupied']=='1' for r in ROWS]]
def fits():
    m=wall_map(WALLS);rng=np.random.default_rng(1);spots=[(x,y,a) for y in AISLES for x in np.arange(-37,37.1,3.7) for a in(0,)]+[(x,y,math.pi/2) for x in LANES for y in np.arange(-36,36.1,4)]
    for label,cars in(('50 cars',TAKEN),('empty',BAYS[:0]),('full',BAYS)):
        boxes=np.vstack([WALLS,tires(cars)]);good=[];bad={k:[] for k in(.3,.5,1,2,4)};few=0
        for s in spots:
            r=scan(np.array(s),boxes,rng)
            def value(wrong):p=np.add(s,wrong);return m.fit(xy(without_cars(r,ANGLES,p,BAYS)),p)
            f=value((.05,.05,.01));few+=f is None;good.append(1. if f is None else f)
            for k in bad:
                for t in np.arange(8)*math.pi/4:f=value((k*math.cos(t),k*math.sin(t),0));bad[k].append(1. if f is None else f)
        print(f'{label:8} right: lowest {min(good):.2f}, too few points {few}/{len(spots)};  wrong by '+', '.join(f'{k} m: median {np.median(v):.2f}, below .6 in {np.mean(np.array(v)<.6)*100:.0f}%' for k,v in bad.items()))
def drive(name,start,bay,expect='ARRIVED',cars='some',thing=None,shift=None,freeze=False,limit=420,seed=1,loaded=False):
    """thing: x, y, seconds present after the robot is within 8 m (or a fourth value). shift: (after s, dx, dy, seconds until complete) error of the estimated position.
    loaded: with the car of the bay where it starts; it hides what is beside the robot"""
    rng=np.random.default_rng(seed);b=BAYS[NAME.index(bay)];others={'some':TAKEN,'full':BAYS}[cars];half=(2.3,.94) if loaded else (1.06,.56)
    if loaded:others=others[np.hypot(*(others[:,:2]-start[:2]).T)>1]
    if cars=='full' and loaded:others=others[np.hypot(*(others[:,:2]-b[:2]).T)>1]
    boxes=np.vstack([WALLS,tires(others)]);m=wall_map(WALLS)
    p=np.array(start,float);v=w=0.;log=Router();cmd=(0.,0.);phases=[];dt=.05;near=9.;came=None;err=np.zeros(3);first=True;view=None;nearest=9.
    for k in range(int(limit/dt)):
        t=k*dt;v+=np.clip(cmd[0]-v,-dt,dt);w+=np.clip(cmd[1]-w,-4*dt,4*dt)
        if not freeze:p+=(v*math.cos(p[2])*dt,v*math.sin(p[2])*dt,w*dt)
        if k%2==0:
            err+=.1*(rng.normal(0,(.02,.02,.004))-err*.5)          # wandering error, some centimetres
            e=err+(np.array((*shift[1:3],0))*min(1,(t-shift[0])/shift[3]) if shift and t>shift[0] else 0)
            now=boxes
            if thing:
                if came is None and math.dist(p[:2],thing[:2])<(*thing,8.)[3]:came=t
                if came is not None and t<came+thing[2]:now=np.vstack([boxes,(*thing[:2],.06,.06)]);d=np.array(thing[:2])-p[:2];c,s=math.cos(p[2]),math.sin(p[2]);q=np.abs((d[0]*c+d[1]*s,d[1]*c-d[0]*s))-half;nearest=min(nearest,math.hypot(*np.maximum(q,0))-.06)
            r=scan(p,now,rng);q=p+e;seen=xy(r)
            if loaded:seen=np.vstack([seen[visible(seen)],[(x,y) for x in(1.2,1.5,-1.2,-1.5) for y in(.75,-.75)]]);log.memory.see(seen,q)
            view=View(t,tuple(q),seen,m.fit(xy(without_cars(r,ANGLES,q,BAYS)),q))
            near=min(near,apart(p,boxes,half))
        if first:cmd=log.start(view,b,loaded);first=False
        cmd=log.step(view._replace(time=t))
        if not phases or phases[-1]!=log.phase:phases.append(log.phase)
        if log.phase in('ARRIVED','FULL','LOST','FAILED') and abs(v)+abs(w)<1e-3:break
    g=goal_pose(b,loaded);off=math.dist(p[:2],g[:2]);da=math.degrees(abs(wrap(p[2]-g[2])))
    ok=log.phase==expect and near>.08 and (expect!='ARRIVED' or off<.15 and da<3) and (not thing or 'BLOCKED' in phases and nearest>(.15 if loaded else .3))
    return ok,f"{'ok  ' if ok else 'FAIL'} {name:34} {log.phase:8} {off*1000:6.0f} mm {da:4.1f} deg from the goal, {t:5.0f} s, closest {near:.2f} m"+(f', stopped {nearest:.2f} m from the thing' if thing else '')+(f'  {log.note}' if log.note else '')
def job(a):return drive(a[0],*a[1:-1],**a[-1])
HOME=(-29.7,-36.65,-math.pi/2);UNDER=(-29.7,-42.05,-math.pi/2);L={'loaded':True}
TAKEN_NAME=next(r['bay'] for r in ROWS if r['occupied']=='1' and r['bay'].startswith('F1-B'))
CASES=[('same aisle',HOME,'F1-A15',{}),('opposite row',HOME,'F1-B02',{}),('next bay',HOME,'F1-A03',{}),('other aisle',HOME,'F1-D09',{}),('farthest',HOME,'F1-J24',{}),
    ('farthest, full car park',HOME,'F1-J24',{'cars':'full'}),('already there',HOME,'F1-A02',{}),('out from under a car',(-29.7,-42.05,-math.pi/2),'F1-C12',{}),('nose to the aisle in a bay',(-27.0,-30.1,-math.pi/2),'F1-A15',{}),
    ('from a side lane',(37.6,-27.,1.),'F1-E20',{}),('crooked in an aisle',(3.,-17.,2.2),'F1-H05',{}),
    ('crooked in a bay',(-32.4,-42.,-.6),'F1-C12','FAILED',{}),('thing in the aisle',HOME,'F1-A15',{'thing':(-10.,-36.2,30)}),('thing at a corner',HOME,'F1-C02',{'thing':(-37.9,-33.6,30)}),
    ('thing stays',HOME,'F1-A15','BLOCKED',{'thing':(-10.,-36.2,1e9),'limit':80}),('position jumps 1.5 m',HOME,'F1-A15','LOST',{'shift':(12,.3,1.5,.01)}),('position drifts 4 m along',HOME,'F1-J24','LOST',{'shift':(12,4.,0,12)}),('position drifts 3 m aside',HOME,'F1-J24','LOST',{'shift':(20,0,3.,15)}),('held fast',HOME,'F1-A15','FAILED',{'freeze':True}),
    ('car: same aisle',UNDER,'F1-A16',L),('car: opposite row',UNDER,'F1-B02',L),('car: farthest',UNDER,'F1-J24',L),('car: full car park, pillar behind',UNDER,'F1-D06',L|{'cars':'full'}),('car: full car park, next bay',UNDER,'F1-A03',L|{'cars':'full'}),
    ('car: bay is taken',UNDER,TAKEN_NAME,'FULL',L),('car: stopped half way in the bay',(-10.8,-40.,-math.pi/2+.03),'F1-A09',L),('car: crooked in a bay',(-29.7,-42.05,-math.pi/2+.2),'F1-A09','FAILED',L),
    ('car: thing in the aisle',UNDER,'F1-A16',L|{'thing':(-15.,-36.2,30)}),('car: thing in the bay',UNDER,'F1-A16',L|{'thing':(8.3,-44.3,20,3.)}),
    ('car: hidden thing at a corner',UNDER,'F1-C03','BLOCKED',L|{'thing':(-36.6,-33.9,30),'limit':140}),('car: position drifts 4 m',UNDER,'F1-J24','LOST',L|{'shift':(30,4.,0,12)})]
if __name__=='__main__':
    if 'fit' in sys.argv:fits();sys.exit()
    t=time.monotonic();ok=[]
    def check(name,good,text=''):ok.append(bool(good));print('ok  ' if good else 'FAIL',name,text)
    # Every bay from the start and from the far corner: the way keeps to aisles and lanes and ends in front of the bay
    bad=[];far=0
    for s,loaded in((HOME,False),((37.9,36.,0.),False),(UNDER,True),((37.9,36.,0.),True)):
        for b in BAYS:
            legs=plan(s,b,loaded);g=goal_pose(b,loaded)
            if legs==[]:continue
            if isinstance(legs,str):bad.append(legs);continue
            q=s[:2]
            for l in legs:
                if abs(wrap(math.atan2(l.y-q[1],l.x-q[0])-l.heading))>.3 and math.dist(q,(l.x,l.y))>2:bad.append((tuple(b),l))
                if not(abs(l.x-q[0])<.7 or abs(l.y-q[1])<.7):bad.append((tuple(b),l))
                q=l.x,l.y
            if math.dist(q,g[:2])>.01:bad.append((tuple(b),'end'))
            far=max(far,length(s,legs))
    check('ways to all 250 bays',not bad,f'longest {far:.0f} m {bad[:2]}')
    check('click selects a bay',NAME[nearest_bay(-29.2,-40.,BAYS)]=='F1-A02' and nearest_bay(0,-36,BAYS) is None)
    with Pool(8) as pool:
        for good,line in pool.imap(job,CASES):ok.append(good);print(line,flush=True)
    print('PASS' if all(ok) else 'FAILED',f'{sum(ok)}/{len(ok)} ({time.monotonic()-t:.0f} s)');sys.exit(not all(ok))
