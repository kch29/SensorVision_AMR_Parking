"""Isolated Gazebo runs of driving to a bay. Needs: source /opt/ros/jazzy/setup.bash

    python3 tests/verify_route.py [enter|far|obstacle|lost|stop|park|full|hidden|slip|moves|halt|wrong ...]

Runs each case in its own simulation, two at a time (each needs a few GB of memory). The bay is chosen
with /clicked_point like a click in RViz, and the real scripts/drive.py drives after the key G.
enter     to a parked car in another aisle, then the A key until it is ready to lift
far       to the bay furthest away
obstacle  a post appears in the aisle; the robot has to stop, wait and go on when it is gone
lost      AMCL is told a wrong position while driving; the robot has to stop and give up
stop      a key stops, G goes on, the window falls silent for a moment, the controller dies
With the car of F1-A02, fetched with the keys A and I:
park      into a bay with a pillar behind and cars on both sides, K, and away without the car
full      refuses a taken bay, then parks in another one, where a post appears while driving in
hidden    a post beside a corner, out of sight of the LiDARs when the robot turns, and one in the way
slip      the car is moved on the pads while driving; the robot has to stop, K lowers
With two clicks and the key M, which does all steps:
moves     the same car to three bays, one after the other
halt      a key stops every step, M goes on; a silent window; no car in the chosen bay
wrong     a car that cannot be lifted, a taken bay, then a car that slips
True positions are only used for scoring and to place the post.
"""
from concurrent.futures import ThreadPoolExecutor
import csv,math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
root=Path(__file__).resolve().parent.parent
CASES={'enter':'F1-C01','far':'F1-J24','obstacle':'F1-A15','lost':'F1-A25','stop':'F1-A15','park':'F1-G15','full':'F1-B03','hidden':'F1-C04','slip':'F1-A15',
       'moves':'F1-A02','halt':'F1-A02','wrong':'F1-A03'}
LOADED=('park','full','hidden','slip')
JOBS=('moves','halt','wrong')       # the M key, all steps
LIMIT,LIMIT_DEG=.15,3.
if len(sys.argv)!=3 or sys.argv[1]!='--one':
    pick=sys.argv[1:] or list(CASES);t=time.monotonic()
    with ThreadPoolExecutor(2) as pool:codes=list(pool.map(lambda c:subprocess.call([sys.executable,__file__,'--one',c]),pick))
    bad=[c for c,code in zip(pick,codes) if code]
    print('PASS' if not bad else 'FAILED: '+', '.join(bad),f'({time.monotonic()-t:.0f} s)');sys.exit(bool(bad))
case=sys.argv[2];bay=CASES[case]
os.environ['GZ_PARTITION']=f'route_{case}_{os.getpid()}'
os.environ['ROS_DOMAIN_ID']=str(41+list(CASES).index(case))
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
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from route_logic import AISLES,LANES,goal_pose
from route_cases import TAKEN,WALLS,apart
import numpy as np
def place(bay):return next((float(r['x_m']),float(r['y_m']),math.radians(float(r['yaw_deg']))) for r in csv.DictReader(open(root/'data/bays.csv')) if r['bay']==bay)
BAY=place(bay);GOAL=goal_pose(BAY,case in LOADED);cars={};lift=[0.];gap_to=[9.];count=[0]
OTHERS=np.vstack([WALLS]+[(b[0],b[1],.94,2.3) for b in TAKEN if abs(b[0]+29.7)+abs(b[1]+42.05)>.1])      # the parked cars stand still in this world
true=[None];sim=[0.];states=[''];phases=[];beside=[0.];driven=[0.]
t0=time.monotonic();procs=[];ctrl=None
def say(*a):print(f'[{time.monotonic()-t0:4.0f} s] {case}:',*a,flush=True)
def on_pose(m):
    for p in m.pose:
        if p.name=='lift':lift[0]=p.position.z
        if p.name.startswith('car_F1-'):cars[p.name[4:]]=(p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
        if p.name=='car_F1-A02' and lift[0]>.2:
            count[0]+=1
            if count[0]%10==0:gap_to[0]=min(gap_to[0],apart(cars['F1-A02'],OTHERS,(2.3,.94)))
        if p.name=='low_amr':
            new=p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w)
            if true[0]:driven[0]+=math.dist(new[:2],true[0][:2])
            true[0]=new
            if abs(new[0]-GOAL[0])>.3 and abs(new[0]+29.7)>.3:beside[0]=max(beside[0],min([abs(new[1]-a) for a in AISLES]+[abs(new[0]-a) for a in LANES]) if driven[0]>3 else 0)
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
def post(x,y,name='post'):
    r=EntityFactory();r.sdf=f'<sdf version="1.10"><model name="{name}"><static>true</static><link name="l"><visual name="v"><geometry><cylinder><radius>0.06</radius><length>1</length></cylinder></geometry></visual></link></model></sdf>'
    r.pose.position.x=x;r.pose.position.y=y;r.pose.position.z=.5;ask('create',r,EntityFactory)
def remove(name='post'):q=Entity();q.name=name;q.type=Entity.MODEL;ask('remove',q,Entity);say(name,'removed')
def choose(name):
    b=place(name);m=PointStamped();m.header.frame_id='map';m.point.x=b[0]+.4;m.point.y=b[1]-.8;click.publish(m)
    assert keys('',5,lambda:states[0].startswith('IDLE '+name)),states[0]
def fetch():
    """Drive under the car of F1-A02 and lift it"""
    assert keys('A',130,lambda:'ready to lift' in align[0] or align[0].split()[0] in('LOST','FAILED')) and 'ready' in align[0],align[0]
    keys('',1.5);keys('I',.15);assert keys('',20,lambda:'CARRY' in shows()),shows();say('car lifted');driven[0]=0.
def parked(name):
    keys('',1.5);b=place(name);x,y,a=cars['F1-A02'];d=x-b[0],y-b[1];e=abs(math.degrees(math.remainder(a-b[2],math.pi)))
    say(f'{shows()}: car {d[0]*1000:+.0f} mm aside, {d[1]*1000:+.0f} mm along, {e:.2f} deg from the middle of {name}; closest to a car, wall or pillar {gap_to[0]:.2f} m')
    assert 'ARRIVED' in phases and max(map(abs,d))<LIMIT and e<LIMIT_DEG and gap_to[0]>.2
def lower():keys('K',.15);keys('',5);say(f'K: lift {lift[0]*1000:.0f} mm, {shows()}');assert lift[0]<.002
ended=lambda:any(k in shows() for k in('ARRIVED','FULL','LOST','FAILED'))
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
        if case in LOADED:fetch()
        choose(bay)
        if case not in JOBS:assert moving(1)<.005,'moves without G'
        if case in JOBS:
            def job(source,target,until,seconds=600):
                """One press of M after two clicks"""
                if source:choose(source)
                choose(target);keys('',.5);phases.clear();keys('M',.15);assert keys('',seconds,until),(states[0],shows())
            def stop(what,limit):
                a=true[0];keys('S',.15);keys('',2.5);d=math.dist(a[:2],true[0][:2]);h=lift[0];say(f'key while {what}: rolled {d:.2f} m, {shows()}');assert d<limit and moving(4)<.01 and abs(lift[0]-h)<.002
            def again(until,seconds=300):keys('M',.15);assert keys('',seconds,until),(states[0],shows())
            y=lambda:abs(true[0][1]+42.05)
            over=lambda:any(k in shows() for k in('FINISHED','NO-CAR','REJECT','FULL','SLIP','LOST','FAILED','NOGOAL','ALIGN'))
        if case=='moves':
            at='F1-A02'
            for to in('F1-B02','F1-G15','F1-F14'):
                gap_to[0]=9.;driven[0]=0.;s0,w0=sim[0],time.monotonic();job(at,to,over);assert 'FINISHED' in shows(),(states[0],shows())
                say(f'{at} to {to}: {sim[0]-s0:.0f} s, {driven[0]:.0f} m, {(sim[0]-s0)/(time.monotonic()-w0):.2f} x real time');parked(to)
                b=goal_pose(place(to));d=math.dist(true[0][:2],b[:2]);say(f'robot {d*1000:.0f} mm from its place in front of {to}, lift {lift[0]*1000:.0f} mm');assert d<LIMIT and lift[0]<.002;at=to
            say('ok');sys.exit()
        if case=='halt':
            keys('M',.15);keys('',1);say('M with one bay:',shows());assert 'NOGOAL' in shows() and driven[0]<.01
            keys('',2);job('F1-A02','F1-B02',lambda:y()<3.3);stop('driving under the car',.1)
            again(lambda:y()>4.5);stop('driving to the car',.4)
            again(lambda:lift[0]>.09);stop('lifting',.01);assert 'HALT' in shows();again(lambda:True);assert moving(2)<.01 and 'HALT' in shows(),'M goes on with a halted lift';lower()
            at=true[0];far=[0.];phases.clear()
            def up():far[0]=max(far[0],math.dist(at[:2],true[0][:2]));return lift[0]>.2
            again(up,40);say(f'K, then M: lifted on the spot, robot moved {far[0]*1000:.0f} mm');assert far[0]<.03
            assert keys('',60,lambda:lift[0]>.2 and states[0].endswith('[CARRY]') and y()>1),states[0];stop('carrying',.6)
            again(lambda:y()>3);a=true[0];end=time.monotonic()+8
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
            b=true[0];keys('',3);say(f'window silent for 8 s: rolled {math.dist(a[:2],b[:2]):.2f} m, {shows()}');assert math.dist(b[:2],true[0][:2])<.01
            again(lambda:.05<lift[0]<.15);stop('lowering',.01);assert 'HALT' in shows();lower();keys('',2);parked('F1-B02')
            say('ready below a car that is already in its new bay:',shows());assert 'READY' in shows()
            c=cars['F1-A02'];again(over);say(f'the car is not in F1-A02 any more: {shows()}');assert 'NO-CAR' in shows() and moving(3)<.01 and lift[0]<.002 and math.dist(c[:2],cars['F1-A02'][:2])<.01
            say('ok');sys.exit()
        if case=='wrong':
            job('F1-A03','F1-B02',over);say(f'a car that cannot be lifted: {shows()}, lift {lift[0]*1000:.0f} mm');assert 'REJECT' in shows() and moving(6)<.01 and lift[0]<.002,shows()
            keys('',3);job('F1-A02','F1-B03',over);say(f'taken bay: {shows()}, {abs(true[0][1]+29.95):.2f} m from its middle');assert 'FULL' in shows() and lift[0]>.2 and abs(true[0][1]+29.95)>5.2 and moving(2)<.01
            keys('',3);job(None,'F1-B06',lambda:true[0][0]>-23.5 and states[0].startswith('DRIVE'))
            x,yy,a=true[0];r=Pose();r.name='low_amr';r.position.x=x+.2;r.position.y=yy+.06;r.position.z=.002;r.orientation.z=math.sin(a/2);r.orientation.w=math.cos(a/2);ask('set_pose',r,Pose)
            assert keys('',5,lambda:'SLIP' in shows()),shows();keys('',2);say(f'robot moved under the car: {shows()}');h=lift[0];assert moving(4)<.01 and h>.2 and abs(lift[0]-h)<.002
            keys('M',.15);assert moving(3)<.01,'M drives after a slip';lower();say('ok');sys.exit()
        s0,w0=sim[0],time.monotonic();keys('G',.15)
        go=lambda x:keys('',60,lambda:true[0][0]>x and states[0].startswith('DRIVE'))
        if case=='full':
            assert keys('',150,ended) and 'FULL' in shows(),states[0];keys('',1);d=abs(true[0][1]-BAY[1]);say(f'refused, {d:.2f} m from the middle of {bay}');assert d>5.2 and moving(1)<.01
            choose('F1-B02');phases.clear();keys('',5);keys('G',.15);b=place('F1-B02');assert keys('',100,lambda:abs(true[0][1]-b[1])<2.),states[0]
            y=b[1]+2.3+.25;post(b[0]+.4,y);assert keys('',10,lambda:'BLOCKED' in states[0]),states[0]
            keys('',2);say(f'stopped with {y-.06-2.3-true[0][1]:.2f} m between bumper and post');assert y-.06-2.3-true[0][1]>.1 and moving(2)<.01;remove()
            assert keys('',60,ended) and 'ARRIVED' in shows(),states[0];parked('F1-B02');lower();say('ok');sys.exit()
        if case=='hidden':
            post(-37.4,-33.8);assert keys('',90,lambda:'seen beside' in states[0]),states[0];d=math.dist(true[0][:2],(-37.4,-33.8));say(f'did not turn, {d:.2f} m from the post, {shows()}');assert moving(3)<.01
            remove();keys('S',.15);keys('',7);keys('G',.15);assert keys('',60,lambda:true[0][1]>-31 and states[0].startswith('DRIVE')),states[0]
            at=true[0][1]+6.;post(-37.6,at,'post2');assert keys('',20,lambda:'BLOCKED' in states[0]),states[0]
            keys('',2);gap=at-.06-2.3-true[0][1];say(f'stopped with {gap:.2f} m between bumper and post, {shows()}');assert gap>.3 and moving(2)<.01 and 'BLOCKED' in shows()
            remove('post2');y=true[0][1];assert keys('',30,lambda:true[0][1]>y+2),states[0];say('went on');say('ok');sys.exit()
        if case=='slip':
            assert keys('',90,lambda:true[0][0]>-20 and states[0].startswith('DRIVE')),states[0]
            x,y,a=true[0];r=Pose();r.name='low_amr';r.position.x=x+.2;r.position.y=y+.06;r.position.z=.002;r.orientation.z=math.sin(a/2);r.orientation.w=math.cos(a/2);ask('set_pose',r,Pose);a=true[0]
            assert keys('',5,lambda:'SLIP' in shows()),shows();keys('',2);say(f'robot moved under the car: {shows()}, rolled {math.dist(a[:2],true[0][:2]):.2f} m');assert moving(3)<.01
            keys('G',.15);assert moving(3)<.01,'G drives after a slip';lower();say('ok');sys.exit()
        if case=='park':
            assert keys('',500,ended),states[0]
            say(f'{sim[0]-s0:.0f} s, {driven[0]:.0f} m, {(sim[0]-s0)/(time.monotonic()-w0):.2f} x real time, at most {beside[0]*1000:.0f} mm beside the way');parked(bay);lower();keys('',2);c=cars['F1-A02']
            choose('F1-F13');keys('G',.15);assert keys('',60,lambda:abs(true[0][1]-18)<.3 and abs(true[0][2])<9 and states[0].startswith(('TURN','DRIVE'))),states[0]
            keys('',2);d=math.dist(c[:2],cars['F1-A02'][:2]);say(f'left the bay without the car, which moved {d*1000:.1f} mm');assert d<.01;say('ok');sys.exit()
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
