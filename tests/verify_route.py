"""Isolated Gazebo runs of driving to a bay. Needs: source /opt/ros/jazzy/setup.bash

    python3 tests/verify_route.py [enter|far|obstacle|lost|stop ...]

Runs each case in its own simulation, two at a time (each needs a few GB of memory). The bay is chosen
with /clicked_point like a click in RViz, and the real scripts/drive.py drives after the key G.
enter     to a parked car in another aisle, then the A key until it is ready to lift
far       to the bay furthest away
obstacle  a post appears in the aisle; the robot has to stop, wait and go on when it is gone
lost      AMCL is told a wrong position while driving; the robot has to stop and give up
stop      a key stops, G goes on, the window falls silent for a moment, the controller dies
True positions are only used for scoring and to place the post.
"""
from concurrent.futures import ThreadPoolExecutor
import csv,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
root=Path(__file__).resolve().parent.parent
CASES={'enter':'F1-C01','far':'F1-J24','obstacle':'F1-A15','lost':'F1-A25','stop':'F1-A15'}
LIMIT,LIMIT_DEG=.15,3.
if len(sys.argv)!=3 or sys.argv[1]!='--one':
    pick=sys.argv[1:] or list(CASES);t=time.monotonic()
    with ThreadPoolExecutor(2) as pool:codes=list(pool.map(lambda c:subprocess.call([sys.executable,__file__,'--one',c]),pick))
    bad=[c for c,code in zip(pick,codes) if code]
    print('PASS' if not bad else 'FAILED: '+', '.join(bad),f'({time.monotonic()-t:.0f} s)');sys.exit(bool(bad))
case=sys.argv[2];bay=CASES[case]
os.environ['GZ_PARTITION']=f'route_{case}_{os.getpid()}'
os.environ['ROS_DOMAIN_ID']=str(61+list(CASES).index(case))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
os.environ['OPENBLAS_NUM_THREADS']='1'
sys.path.insert(0,str(root/'vision'))
import rclpy
from geometry_msgs.msg import PointStamped,PoseWithCovarianceStamped
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from gz.transport13 import Node as GzNode
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from route_logic import AISLES,LANES,goal_pose
BAY=next((float(r['x_m']),float(r['y_m']),math.radians(float(r['yaw_deg']))) for r in csv.DictReader(open(root/'data/bays.csv')) if r['bay']==bay)
GOAL=goal_pose(BAY);true=[None];sim=[0.];states=[''];phases=[];beside=[0.];driven=[0.]
t0=time.monotonic();procs=[];ctrl=None
def say(*a):print(f'[{time.monotonic()-t0:4.0f} s] {case}:',*a,flush=True)
def on_pose(m):
    for p in m.pose:
        if p.name=='low_amr':
            new=p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)
            if true[0]:driven[0]+=math.dist(new[:2],true[0][:2])
            true[0]=new
            if abs(new[0]-GOAL[0])>.3:beside[0]=max(beside[0],min([abs(new[1]-a) for a in AISLES]+[abs(new[0]-a) for a in LANES]) if driven[0]>3 else 0)
def on_state(m):
    states[0]=m.data;p=m.data.split()[0]
    if not phases or phases[-1]!=p:phases.append(p);say(f'{sim[0]:6.1f} s ',m.data)
def ask(service,req,kind):
    for _ in range(8):
        ok,rep=gz.request('/world/parking/'+service,req,kind,Boolean,3000)
        if ok and rep.data:return
        time.sleep(.5)
    raise RuntimeError(service+' failed')
def keys(k,seconds,until=lambda:False):
    """Hold keys for some simulated seconds or until something happens"""
    end=sim[0]+seconds;quiet=time.monotonic();last=sim[0]
    while sim[0]<end and not until():
        if sim[0]!=last:last=sim[0];quiet=time.monotonic()
        assert time.monotonic()-quiet<30,'simulation stalled'
        if ctrl.poll() is None:print(k,file=ctrl.stdin,flush=True)
        for _ in range(10):rclpy.spin_once(node,timeout_sec=0)
        time.sleep(.03)
    return until()
def shows():return shown.read_text().split('\n')[-2]
def moving(seconds):a=true[0];keys('',seconds);return math.dist(a[:2],true[0][:2])
def error():
    x,y,a=true[0];return math.dist((x,y),GOAL[:2]),abs(math.degrees(math.remainder(a-GOAL[2],2*math.pi)))
signal.signal(signal.SIGTERM,lambda *_:sys.exit('terminated'))
def run(args,log):procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
(root/'results').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory() as tmp,open(root/f'results/route_{case}.log','w') as log:
    try:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp,'sensors'],check=True)
        world=Path(tmp)/'drive.sdf';world.write_text(world.read_text().replace('<real_time_factor>1<','<real_time_factor>0<'))
        run(['gz','sim','-r','-s',str(world)],log)
        run(['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],log)
        run(['ros2','launch',str(root/'vision/sensors.launch.py'),'rviz:=false','locate:=true'],log)
        rclpy.init();node=rclpy.create_node('route_check')
        node.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+1e-9*m.clock.nanosec),rclpy.qos.qos_profile_sensor_data)
        node.create_subscription(String,'/route/state',on_state,20)
        align=[''];node.create_subscription(String,'/align/state',lambda m:align.__setitem__(0,m.data),20)
        click=node.create_publisher(PointStamped,'/clicked_point',1);told=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',1)
        gz=GzNode();gz.subscribe(Pose_V,'/world/parking/dynamic_pose/info',on_pose)
        shown=root/f'results/route_{case}_driver.log'
        ctrl=subprocess.Popen([sys.executable,'-u',str(root/'scripts/drive.py')],stdin=subprocess.PIPE,text=True,stdout=shown.open('w'),
                              env=dict(os.environ,AMR_LOCK=f'/tmp/low-amr-route-{case}-{os.getpid()}.lock',AMR_WAIT='90'))
        end=time.monotonic()+90
        while not(true[0] and states[0].startswith('IDLE') and 'no position' not in states[0]):
            assert time.monotonic()<end,f'no position, see results/route_{case}.log'
            print('',file=ctrl.stdin,flush=True);rclpy.spin_once(node,timeout_sec=.05)
        keys('',1)
        if case=='stop':
            keys('G',.15);keys('',1);say('G without a bay:',shows());assert 'NOGOAL' in shows() and driven[0]<.01
        m=PointStamped();m.header.frame_id='map';m.point.x=BAY[0]+.4;m.point.y=BAY[1]-.8;click.publish(m)
        assert keys('',5,lambda:states[0].startswith('IDLE '+bay)),states[0]
        assert moving(1)<.005,'moves without G'
        s0,w0=sim[0],time.monotonic();keys('G',.15)
        go=lambda x:keys('',60,lambda:true[0][0]>x and states[0].startswith('DRIVE'))
        if case=='obstacle':
            assert go(-20),states[0]
            r=EntityFactory();r.sdf='<sdf version="1.10"><model name="post"><static>true</static><link name="l"><visual name="v"><geometry><cylinder><radius>0.06</radius><length>1</length></cylinder></geometry></visual></link></model></sdf>'
            at=true[0][0]+5.;r.pose.position.x=at;r.pose.position.y=-36.3;r.pose.position.z=.5;ask('create',r,EntityFactory)
            assert keys('',20,lambda:'BLOCKED' in states[0]),states[0]
            keys('',2);gap=at-.06-1.06-true[0][0];rolled=moving(3);say(f'stopped {gap:.2f} m before the post, then moved {rolled*1000:.0f} mm, {shows()}');assert gap>.3 and rolled<.01 and 'BLOCKED' in shows()
            q=Entity();q.name='post';q.type=Entity.MODEL;ask('remove',q,Entity);say('post removed')
        if case=='lost':
            assert go(-20),states[0]
            m=PoseWithCovarianceStamped();m.header.frame_id='map';m.pose.pose.position.x=true[0][0]+4.;m.pose.pose.position.y=true[0][1]
            m.pose.pose.orientation.w=1.;m.pose.covariance[0]=m.pose.covariance[7]=.01;m.pose.covariance[35]=.003;a=true[0];told.publish(m)
            assert keys('',15,lambda:'LOST' in shows()),states[0]
            keys('',2);say(f'told 4 m wrong: stopped after {math.dist(a[:2],true[0][:2]):.1f} m, {shows()}');rolled=moving(3);assert rolled<.01;say('ok');sys.exit()
        if case=='stop':
            assert go(-20),states[0];a=true[0];keys('S',.15);keys('',2.5);say(f'Space: stopped after {math.dist(a[:2],true[0][:2]):.2f} m, {shows()}');assert moving(2)<.01
            keys('G',.15);assert keys('',10,lambda:true[0][0]>a[0]+4),states[0]
            a=true[0];end=time.monotonic()+2.5
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
            b=true[0];keys('',.3);assert keys('',15,lambda:math.dist(b[:2],true[0][:2])>2),states[0];say(f'window silent for 2.5 s: rolled {math.dist(a[:2],b[:2]):.2f} m, then went on')
            pid=subprocess.run(['pgrep','-g',str(procs[-1].pid),'-f','route_controller.py'],capture_output=True,text=True).stdout.split();assert len(pid)==1,pid
            a=true[0];os.kill(int(pid[0]),signal.SIGKILL);keys('',3);say(f'controller killed: stopped after {math.dist(a[:2],true[0][:2]):.2f} m, {shows()}');assert moving(2)<.01
            a=true[0];keys('U',1);keys('',2.5);say(f'arrow key still drives: {math.dist(a[:2],true[0][:2]):.2f} m');assert math.dist(a[:2],true[0][:2])>.3
            say('ok');sys.exit()
        assert keys('',400,lambda:any(k in shows() for k in('ARRIVED','LOST','FAILED'))),states[0]
        took,speed=sim[0]-s0,(sim[0]-s0)/(time.monotonic()-w0);keys('',1.5);e=error()
        say(f'{shows()}: {e[0]*1000:.0f} mm and {e[1]:.2f} deg from the goal after {driven[0]:.0f} m, {took:.0f} s ({speed:.2f} x real time); at most {beside[0]*1000:.0f} mm beside the way')
        assert 'ARRIVED' in phases or 'ARRIVED' in shows();assert e[0]<LIMIT and e[1]<LIMIT_DEG and beside[0]<.40
        if case=='enter':
            assert keys('A',130,lambda:'ready to lift' in align[0] or align[0].split()[0] in('LOST','FAILED')),align[0]
            keys('A',1);x,y,a=true[0];say(f'A key: {align[0]}');say(f'true: {abs(y-BAY[1])*1000:.1f} mm along, {abs(x-BAY[0])*1000:.1f} mm aside');assert 'ready to lift' in align[0] and abs(y-BAY[1])<.03 and abs(x-BAY[0])<.03
        say('ok')
    except AssertionError as e:say('FAILED:',e,'|',states[0],'|',shows() if ctrl else '');raise
    finally:
        if ctrl:
            ctrl.stdin.close()
            try:ctrl.wait(timeout=6)
            except subprocess.TimeoutExpired:ctrl.kill()
        for p in reversed(procs):
            try:os.killpg(p.pid,signal.SIGINT)
            except ProcessLookupError:pass
        for p in procs:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
