"""Draw the car park map in an isolated Gazebo run. Needs: source /opt/ros/jazzy/setup.bash

    python3 tests/verify_map.py [short] [save] [bag]

This script is the driver. It follows the aisles using the position that SLAM reports, never the
true one. Afterwards the map is compared with the real walls and pillars from worlds/parking.sdf.
short drives only the first aisle (no pass mark); save writes maps/car_park if the check passes;
bag records scans and odometry to results/map_bag to try other SLAM settings without driving again.
"""
import math,os,shutil,signal,subprocess,sys,tempfile,time
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(root/'vision'))
os.environ['GZ_PARTITION']=f'map_{os.getpid()}'
os.environ['ROS_DOMAIN_ID']='81'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node as GzNode
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy,QoSProfile,qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer,TransformListener
from save_map import DRIVE as drive,OCCUPIED,RESOLUTION,START,Drive,build,write_map
SPEED,TURN=1.2,.6
# Once around the outside first: coming back to the start lets SLAM straighten the whole loop. Then the inner aisles.
WAY=[(-29.7,-36),(37.9,-36),(37.9,36),(-37.9,36),(-37.9,-36),(-25,-36),(-37.9,-36),(-37.9,-18),(37.9,-18),(37.9,0),(-37.9,0),(-37.9,18),(37.9,18)]
short='short' in sys.argv
if short:WAY=WAY[:2]
wrap=lambda a:math.remainder(a,2*math.pi)
def say(*a):print(f'[{time.monotonic()-t0:5.0f} s]',*a,flush=True)
def permanent():
    """Walls and pillars cut by the LiDAR plane: centre x, y, half size x, y"""
    out=[]
    for m in ET.parse(root/'worlds/parking.sdf').getroot().iter('model'):
        if not m.get('name').startswith('deck'):continue
        for c in m.iter('collision'):
            p=[float(v) for v in c.findtext('pose').split()];s=[float(v) for v in c.find('geometry').findtext('.//size').split()]
            if p[2]-s[2]/2<.075<p[2]+s[2]/2:out.append((p[0],p[1],s[0]/2,s[1]/2))
    return np.array(out)
def score(grid,res,origin):
    """Vector from every occupied cell to the surface of the nearest real wall or pillar"""
    real=permanent();xy=(np.argwhere(grid==OCCUPIED)[:,::-1]+.5)*res+origin
    d=xy[:,None]-real[None,:,:2];h=real[None,:,2:];near=np.clip(d,-h,h)
    gap=h-np.abs(d);inside=(gap>0).all(2);k=gap.argmin(2)
    for a in(0,1):near[...,a]=np.where(inside&(k==a),np.where(d[...,a]<0,-1,1)*h[...,a],near[...,a])
    e=d-near;n=np.linalg.norm(e,axis=2);i=n.argmin(1);j=np.arange(len(xy))
    size=n[j,i];pillars=[q for q in range(len(real)) if .2<real[q,2]<.25 and .2<real[q,3]<.25]
    seen=[];off=[]
    for q in pillars:                                 # middle of the drawn pillar against its real centre
        c=xy[(np.abs(xy-real[q,:2])<.9).all(1)];seen.append(len(c)>=4)
        if seen[-1]:off.append(math.dist((c.min(0)+c.max(0))/2,real[q,:2]))
    return size,sum(seen),len(pillars),xy,max(off,default=9)
t0=time.monotonic();drive.unlink(missing_ok=True);true={};sim=[0.];grids=[];procs=[]
def on_pose(m):
    for p in m.pose:
        if p.name=='low_amr':true['robot']=(p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
signal.signal(signal.SIGTERM,lambda *_:sys.exit('terminated'))
def run(args,log):procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
(root/'results').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory() as tmp,open(root/'results/map.log','w') as log:
    try:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp,'sensors'],check=True)
        world=Path(tmp)/'drive.sdf';world.write_text(world.read_text().replace('<real_time_factor>1<','<real_time_factor>0<'))   # as fast as possible
        run(['gz','sim','-r','-s',str(world)],log)
        run(['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],log)
        run(['ros2','launch',str(root/'vision/sensors.launch.py'),'rviz:=false','mapping:=true'],log)
        rclpy.init();node=rclpy.create_node('map_check')
        node.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+1e-9*m.clock.nanosec),qos_profile_sensor_data)
        node.create_subscription(OccupancyGrid,'/map',lambda m:grids.append(m) or grids.__delitem__(slice(0,-1)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        tf=Buffer();TransformListener(tf,node)
        gz=GzNode();gz.subscribe(Pose_V,'/world/parking/dynamic_pose/info',on_pose);pub=gz.advertise('/amr/cmd_vel',Twist)
        if 'bag' in sys.argv:
            shutil.rmtree(root/'results/map_bag',ignore_errors=True)
            run(['ros2','bag','record','-s','mcap','-o',str(root/'results/map_bag'),'/clock','/scan','/odom','/tf','/tf_static'],log)
        def pose():
            """Robot in car park coordinates according to SLAM and wheel odometry; None if too old"""
            for _ in range(20):rclpy.spin_once(node,timeout_sec=0)
            try:t=tf.lookup_transform('map','base_link',rclpy.time.Time())
            except Exception:return None
            if sim[0]-t.header.stamp.sec-1e-9*t.header.stamp.nanosec>1:return None
            x,y=t.transform.translation.x,t.transform.translation.y;a=START[2];q=t.transform.rotation
            return START[0]+math.cos(a)*x-math.sin(a)*y,START[1]+math.sin(a)*x+math.cos(a)*y,wrap(a+2*math.atan2(q.z,q.w))
        def send(v,w):
            m=Twist();m.linear.x=v;m.angular.z=w;pub.publish(m);time.sleep(.01)
        end=time.monotonic()+50
        while not(pose() and grids and true):
            assert time.monotonic()<end,'no map or position, see results/map.log';send(0.,0.)
        say('SLAM is running, driving',f'{sum(math.dist(a,b) for a,b in zip(WAY,WAY[1:])):.0f} m');s0,w0=sim[0],time.monotonic()
        errors=[];lost=0;beat=[w0+20]
        def go(command,done):
            global lost
            limit=time.monotonic()+400
            while True:
                assert time.monotonic()<limit,'stuck'
                p=pose()
                if p is None:lost+=1;send(0.,0.);continue
                r=true['robot'];errors.append((math.dist(p[:2],r[:2]),abs(math.degrees(wrap(p[2]-r[2])))))
                if done(p):send(0.,0.);return
                if time.monotonic()>beat[0]:beat[0]+=20;say(f'  x {r[0]:.1f}, y {r[1]:.1f}, SLAM off by {errors[-1][0]*1000:.0f} mm, {(sim[0]-s0)/(time.monotonic()-w0):.2f} x real time')
                send(*command(p))
        clip=lambda v,m:max(-m,min(m,v))
        for a,b in zip([START[:2]]+WAY,WAY):
            assert drive.exists() or sim[0]-s0<20,'scans are not recorded, see results/map.log'
            if math.dist(a,b)<1:continue                 # already beside the first point
            h=math.atan2(b[1]-a[1],b[0]-a[0]);u=(math.cos(h),math.sin(h))
            go(lambda p:(0.,clip(2*wrap(h-p[2]),TURN)),lambda p:abs(wrap(h-p[2]))<.02)
            left=lambda p:(b[0]-p[0])*u[0]+(b[1]-p[1])*u[1]
            side=lambda p:-(p[0]-b[0])*u[1]+(p[1]-b[1])*u[0]
            go(lambda p:(min(SPEED,.15+.8*max(0,left(p))),clip(1.5*wrap(h-clip(.4*side(p),.4)-p[2]),TURN)),lambda p:left(p)<.1)
            e=np.array(errors);say(f'at ({b[0]:.0f}, {b[1]:.0f}): SLAM position is off by {e[-1,0]*1000:.0f} mm, largest so far {e[:,0].max()*1000:.0f} mm, {e[:,1].max():.2f} deg')
        speed=(sim[0]-s0)/(time.monotonic()-w0);n=sim[0]
        while sim[0]<n+7:pose();send(0.,0.)
        end=time.monotonic()+30
        while time.monotonic()<end and time.time()-(drive.stat().st_mtime if drive.exists() else 0)<6:pose();send(0.,0.)   # let the recorder write its last scans
        for p in procs:os.killpg(p.pid,signal.SIGINT)     # the simulation is no longer needed
        say('drawing the map');res=RESOLUTION
        grid,clean,origin,fix=build(Drive.load(drive));say(f'turned by {math.degrees(fix[2]):+.2f} deg, moved by {fix[0]*1000:+.0f}, {fix[1]*1000:+.0f} mm to fit the outer walls')
        write_map(root/'results/map_raw',grid,res,origin);write_map(root/'results/map_clean',clean,res,origin)
        for name,g in(('raw',grid),('clean',clean)):
            size,found,total,xy,off=score(g,res,origin);far=xy[size>.3]
            say(f'{name}: {len(size)} cells, error median {np.median(size)*1000:.0f} mm, 95% {np.percentile(size,95)*1000:.0f} mm, largest {size.max()*1000:.0f} mm; not a wall or pillar {len(far)}; pillars {found}/{total}, worst pillar {off*1000:.0f} mm')
        if len(far):say('leftovers near',np.unique(far.round(0),axis=0)[:12].tolist())
        say(f'simulation ran at {speed:.2f} x real time, position missing {lost} times')
        if short:sys.exit()
        good=np.percentile(size,95)<.10 and found==total and len(far)==0
        if good and 'save' in sys.argv:write_map(root/'maps/car_park',clean,res,origin);say('saved maps/car_park.png and .yaml')
        say('PASS' if good else 'FAILED: needs 95% below 100 mm, every pillar and no leftovers');sys.exit(not good)
    finally:
        for p in reversed(procs):
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
        for p in procs:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
