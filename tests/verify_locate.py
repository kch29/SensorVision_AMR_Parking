"""Check the position from AMCL on the saved map in an isolated Gazebo run. Needs: source /opt/ros/jazzy/setup.bash

    python3 tests/verify_locate.py [drive|north|start|rough|carry] [moved|empty|full] [bag|score]

drive  218 m through three aisles, all errors must stay within 100 mm and 2 degrees, or 4 degrees while turning
north  194 m through the other aisles, same limits
start  AMCL is told a start 0.57 m and 8 degrees wrong and must be within the limits after 10 m
rough  driving like a hurried person: full speed, sudden stops, spins, wheels spinning against a wall
carry  lifts F1-A02 and drives and turns with it

The map was drawn with 50 parked cars. Other cars than on that day (F1-A02 always stays):
moved  the other 49 cars stand in bays that were free
empty  no other cars
full   all 250 bays taken. The 200 added cars are only four tires, all that the LiDARs see of a car;
       200 complete cars need more memory than this PC has

This script is the driver. In the first three cases it steers with the position from AMCL and the true
position is only used for scoring, at the same moment as the estimate. In rough and carry it steers with
the true position, like a person who watches the Gazebo window, so a wrong estimate changes nothing.
While the wheels spin against the wall the estimate may be off by 400 mm; 3 m later the limits count again.
bag    also records scans, odometry and the true position to results/locate_CASE_bag to try other settings
score  only scores results/locate_CASE.csv of the last drive again

When a turn starts the wheels slip, and the next scan can correct that only 0.1 s later. Hence the wider
limit while the robot turns faster than 3 degrees per second.
"""
import csv,math,os,random,shutil,signal,subprocess,sys,tempfile,time
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(root/'vision'))
# Route, start error told to AMCL (m, m, deg), metres driven before the limits count
CASES={
    'drive':([(-29.7,-36),(37.9,-36),(37.9,-18),(-37.9,-18),(-37.9,0),(0,0)],(0,0,0),0),
    'north':([(-37.9,-36),(-37.9,18),(37.9,18),(37.9,36),(0,36)],(0,0,0),0),
    'start':([(-29.7,-36),(10,-36)],(.4,-.4,8),10)}
# Steps for a hurried driver: ('to', x, y) or ('back', x, y) with full keys, ('park', x, y) slowly, ('keys', m/s, rad/s, s), ('blocked', m/s, rad/s, s), ('lift', m)
SCRIPT={
    'rough':[('to',-22,-36),('to',-30,-35),('keys',0,.8,9),('to',-37.9,-36),('to',-40.2,-36),('blocked',1.5,0,4),('blocked',1.5,.8,1.5),('back',-37.5,-36),
             ('to',-37.9,-24),('keys',0,-.8,9),('to',-37.9,-18),('to',-20,-18.8),('to',-12,-17.2),('to',-4,-18.8),('keys',0,.8,5),('to',-20,-18),('back',-12,-18),('to',-24,-18)],
    'carry':[('to',-29.7,-39),('park',-29.7,-42.05),('lift',.23),('back',-29.7,-36),('to',-8,-36),('keys',0,.4,8),('to',-24,-36),('keys',0,-.4,8),('to',-10,-36),('lift',0.),('back',-18,-36),('to',-24,-36)]}
CASES.update({c:([],(0,0,0),0) for c in SCRIPT})
case=next((a for a in sys.argv[1:] if a in CASES),'drive')
LAYOUTS=['','moved','empty','full']
layout=next((a for a in sys.argv[1:] if a in LAYOUTS),'')
os.environ['GZ_PARTITION']=f'locate_{os.getpid()}'
os.environ['ROS_DOMAIN_ID']=str(82+list(CASES).index(case)+len(CASES)*LAYOUTS.index(layout))      # up to 101
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node as GzNode
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer,TransformListener
from save_map import START
SPEED,TURN,LIMIT,LIMIT_DEG,LIMIT_TURNING,TURNING,LIMIT_BLOCKED=1.2,.8,.10,2.,4.,3.,.40      # turns as fast as the arrow keys do
WAY,WRONG,FREE_M=CASES[case]
wrap=lambda a:math.remainder(a,2*math.pi)
def say(*a):print(f'[{time.monotonic()-t0:5.0f} s] {case} {layout}'.rstrip()+':',*a,flush=True)
t0=time.monotonic();true=[];sim=[0.];procs=[];name='_'.join(filter(None,('locate',case,layout)))
def on_pose(m):
    for p in m.pose:
        if p.name=='low_amr':true.append((m.header.stamp.sec+1e-9*m.header.stamp.nsec,p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)))
def true_at(t):
    """True position at time t, between the two nearest reports"""
    k=len(true)-1
    while k>0 and true[k][0]>t:k-=1
    a=true[k];b=true[min(k+1,len(true)-1)];f=0 if b[0]<=a[0] else min(1,max(0,(t-a[0])/(b[0]-a[0])))
    return a[1]+f*(b[1]-a[1]),a[2]+f*(b[2]-a[2]),a[3]+f*wrap(b[3]-a[3])
def score(d,lost=0):
    """Last column: 0 not judged, 1 judged, 2 wheels spinning against a wall"""
    rate=np.abs(np.degrees(np.gradient(np.unwrap(d[:,3]),d[:,0])));worst=lambda q:q.max() if len(q) else 0.
    whole=d[-1,9]>max(1,.9*sum(math.dist(a,b) for a,b in zip(WAY,WAY[1:])));blocked=worst(d[d[:,10]==2,7])
    on=d[:,10]==1;every=d;d,turning=d[on],rate[on]>TURNING;e,g=d[:,7]*1000,d[:,8];k=e.argmax()
    say(f'{len(d)} positions: median {np.median(e):.0f} mm, 95% {np.percentile(e,95):.0f} mm, largest {e.max():.0f} mm at ({d[k,1]:.1f}, {d[k,2]:.1f}); position missing {lost} times')
    say(f'heading: largest {worst(g[turning]):.2f} deg while turning, {worst(g[~turning]):.2f} deg otherwise; at the end {every[-1,7]*1000:.0f} mm, {every[-1,8]:.2f} deg'+(f'; {blocked*1000:.0f} mm while blocked' if blocked else ''))
    good=whole and e.max()<LIMIT*1000 and worst(g[turning])<LIMIT_TURNING and worst(g[~turning])<LIMIT_DEG and blocked<LIMIT_BLOCKED
    say('PASS' if good else f'FAILED: needs the whole route within {LIMIT*1000:.0f} mm and {LIMIT_DEG:.0f} deg, {LIMIT_TURNING:.0f} deg while turning');return good
def park(file):
    """Change the parked cars in a world file"""
    tree=ET.parse(file);world=tree.getroot().find('world');bays=list(csv.DictReader(open(root/'data/bays.csv')))
    cars=[m for m in world.findall('model') if m.get('name').startswith('car_') and m.get('name')!='car_F1-A02'];free=[b for b in bays if b['occupied']=='0']
    at=lambda b:f"{b['x_m']} {b['y_m']} 0 0 0 {math.radians(float(b['yaw_deg']))}"
    if layout=='moved':
        for m,b in zip(cars,random.Random(1).sample(free,len(cars))):m.find('pose').text=at(b)
    if layout=='empty':
        for m in cars:world.remove(m)
    if layout=='full':
        shape='<geometry><cylinder><radius>.313</radius><length>.22</length></cylinder></geometry>'
        for b in free:
            tires=''.join(f"<{k} name='{k}{x}{y}'><pose>{x} {y} .313 1.570796 0 0</pose>{shape}</{k}>" for k in('visual','collision') for x in(1.41,-1.41) for y in(.825,-.825))
            world.append(ET.fromstring(f"<model name='car_{b['bay']}'><static>true</static><pose>{at(b)}</pose><link name='tires'>{tires}</link></model>"))
    tree.write(file);places=[m.findtext('pose').split()[:2] for m in world.findall('model') if m.get('name').startswith('car_')]
    assert len({tuple(map(float,p)) for p in places})==len(places),'two cars in one bay';say(len(places),'cars parked')
if 'score' in sys.argv:sys.exit(not score(np.loadtxt(root/f'results/{name}.csv',delimiter=',',skiprows=1)))
signal.signal(signal.SIGTERM,lambda *_:sys.exit('terminated'))
def run(args,log):procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
(root/'results').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory() as tmp,open(root/f'results/{name}.log','w') as log:
    try:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp,'sensors'],check=True)
        world=Path(tmp)/'drive.sdf';world.write_text(world.read_text().replace('<real_time_factor>1<','<real_time_factor>0<'))   # as fast as possible
        if layout:park(world)
        run(['gz','sim','-r','-s',str(world)],log)
        run(['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],log)
        run(['ros2','launch',str(root/'vision/sensors.launch.py'),'rviz:=false','locate:=true'],log)
        rclpy.init();node=rclpy.create_node('locate_check')
        node.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+1e-9*m.clock.nanosec),qos_profile_sensor_data)
        told=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',1)
        tf=Buffer();TransformListener(tf,node)
        gz=GzNode();gz.subscribe(Pose_V,'/world/parking/dynamic_pose/info',on_pose);pub=gz.advertise('/amr/cmd_vel',Twist);lifter=gz.advertise('/amr/lift',Double)
        if 'bag' in sys.argv:
            shutil.rmtree(root/f'results/{name}_bag',ignore_errors=True)
            run(['ros2','bag','record','-s','mcap','-o',str(root/f'results/{name}_bag'),'/clock','/scan','/odom','/tf','/tf_static'],log)
        def pose():
            """Robot on the map and the time of that position; None if missing or too old"""
            for _ in range(20):rclpy.spin_once(node,timeout_sec=0)
            try:t=tf.lookup_transform('map','base_link',rclpy.time.Time())
            except Exception:return None
            stamp=t.header.stamp.sec+1e-9*t.header.stamp.nanosec;q=t.transform.rotation
            if sim[0]-stamp>1:return None
            return t.transform.translation.x,t.transform.translation.y,2*math.atan2(q.z,q.w),stamp
        def send(v,w):
            m=Twist();m.linear.x=v;m.angular.z=w;pub.publish(m);time.sleep(.01)
        def error(p):
            r=true_at(p[3]);return math.dist(p[:2],r[:2]),abs(math.degrees(wrap(p[2]-r[2])))
        end=time.monotonic()+120
        while not(pose() and true):
            assert time.monotonic()<end,f'no position, see results/{name}.log';send(0.,0.)
        if any(WRONG):
            m=PoseWithCovarianceStamped();m.header.frame_id='map';p=m.pose.pose;a=START[2]+math.radians(WRONG[2])
            p.position.x,p.position.y=START[0]+WRONG[0],START[1]+WRONG[1];p.orientation.z,p.orientation.w=math.sin(a/2),math.cos(a/2)
            for k,v in((0,.25),(7,.25),(35,.04)):m.pose.covariance[k]=v
            told.publish(m);end=time.monotonic()+20
            # AMCL may put it right with its first scan, so ask its log whether it took the wrong position
            taken=f'{START[0]+WRONG[0]:.3f} {START[1]+WRONG[1]:.3f}'
            while not any('Setting pose' in l and taken in l for l in (root/f'results/{name}.log').read_text(errors='replace').splitlines()):
                assert time.monotonic()<end,'wrong start was not taken over';send(0.,0.)
            t0=sim[0];last=None
            while sim[0]<t0+3:
                p=pose();send(0.,0.)
                if p and p[3]!=last:last=p[3];say('  standing, %.2f s after the wrong start: off by %.0f mm, %.1f deg'%(p[3]-t0,error(p)[0]*1000,error(p)[1]))
        say('position known, off by %.0f mm, %.1f deg. Driving %.0f m'%(error(pose())[0]*1000,error(pose())[1],sum(math.dist(a,b) for a,b in zip(WAY,WAY[1:]))));s0,w0=sim[0],time.monotonic()
        rows=[];late=[];state=[1];lost=0;beat=w0+20
        def go(command,done):
            global lost,beat
            limit=time.monotonic()+900
            while True:
                assert time.monotonic()<limit,'stuck'
                p=pose()
                if p is None:lost+=1;send(0.,0.);continue
                if not rows or p[3]>rows[-1][0]:
                    rows.append((p[3],*p[:3],state[0]));late.append(p[3]-true[-1][0])
                if case in SCRIPT:p=(*true[-1][1:],true[-1][0])
                if done(p):send(0.,0.);return
                if time.monotonic()>beat:beat+=20;say(f'  x {p[0]:.1f}, y {p[1]:.1f}, off by about {error(p)[0]*1000 if case not in SCRIPT else math.dist(rows[-1][1:3],p[:2])*1000:.0f} mm, {(sim[0]-s0)/(time.monotonic()-w0):.2f} x real time')
                send(*command(p))
        clip=lambda v,m:max(-m,min(m,v))
        for a,b in zip([START[:2]]+WAY,WAY):
            if math.dist(a,b)<1:continue                 # already beside the first point
            h=math.atan2(b[1]-a[1],b[0]-a[0]);u=(math.cos(h),math.sin(h))
            go(lambda p:(0.,clip(2*wrap(h-p[2]),TURN)),lambda p:abs(wrap(h-p[2]))<.02)
            left=lambda p:(b[0]-p[0])*u[0]+(b[1]-p[1])*u[1]
            side=lambda p:-(p[0]-b[0])*u[1]+(p[1]-b[1])*u[0]
            go(lambda p:(min(SPEED,.15+.8*max(0,left(p))),clip(1.5*wrap(h-clip(.4*side(p),.4)-p[2]),TURN)),lambda p:left(p)<.1)
        up=False
        for do,*v in SCRIPT.get(case,()):
            fast,quick=(.8,.4) if up else (1.5,.8);say(f'  {do} {v}')
            if do in('to','back','park'):
                way=-1 if do=='back' else 1;fast=.2 if do=='park' else fast;seek=lambda p:math.atan2(way*(v[1]-p[1]),way*(v[0]-p[0]))
                near=lambda p:math.dist(p[:2],v)
                go(lambda p:(0.,math.copysign(quick,wrap(seek(p)-p[2]))),lambda p:abs(wrap(seek(p)-p[2]))<.05 or near(p)<.3)
                start=true[-1][1:3];size=math.dist(start,v)      # full speed until the point is passed, small corrections on the way
                go(lambda p:(way*fast,clip(2*wrap(seek(p)-p[2]),quick) if near(p)>.8 else 0.),lambda p:math.dist(p[:2],start)>=size-.05)
            elif do=='lift':
                go(lambda p:(0.,0.),lambda p,stop=sim[0]+2:sim[0]>stop)       # stand still first
                m=Double();m.data=v[0]/3;up=v[0]>0;stop=sim[0]+5
                go(lambda p:lifter.publish(m) and (0.,0.) or (0.,0.),lambda p:sim[0]>stop)
            else:
                stop=sim[0]+v[2];state[0]=2 if do=='blocked' else state[0];go(lambda p:(v[0],v[1]),lambda p:sim[0]>stop);state[0]=1
        end=time.monotonic()+3
        while time.monotonic()<end:pose();send(0.,0.)
        # Score now: the true position often arrives after the estimate for the same moment
        z,q=np.array(rows),np.array(true);judge=z[:,4];z=z[:,:4];at=[np.interp(z[:,0],q[:,0],v) for v in(q[:,1],q[:,2],np.unwrap(q[:,3]))]
        if 'bag' in sys.argv:np.savetxt(root/f'results/{name}_true.csv',q,'%.5f',',')
        away=np.hypot(z[:,1]-at[0],z[:,2]-at[1]);turned=np.abs(np.degrees((z[:,3]-at[2]+np.pi)%(2*np.pi)-np.pi))
        way=np.r_[0,np.cumsum(np.hypot(np.diff(at[0]),np.diff(at[1])))]
        judge[way<FREE_M]=0
        for k in np.flatnonzero(np.diff(judge==2)):       # after being blocked: 3 m to find back
            if judge[k]==2:judge[(np.arange(len(way))>k)&(way<way[k]+3)&(judge==1)]=0
        d=np.column_stack([z[:,0],*at,z[:,1:],away,turned,way,judge]);say(f'the true position arrived later than the estimate in {np.mean(np.array(late)>0)*100:.0f}% of cases, by up to {max(late)*1000:.0f} ms')
        np.savetxt(root/f'results/{name}.csv',d,'%.4f',',',header='time,true_x,true_y,true_yaw,x,y,yaw,error_m,error_deg,driven_m,judged',comments='')
        sys.exit(not score(d,lost))
    finally:
        for p in reversed(procs):
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
        for p in procs:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
