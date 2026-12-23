"""Isolated Gazebo run of the sensor-guided entry. Needs: source /opt/ros/jazzy/setup.bash

    python3 tests/verify_align.py [offset|push|release|obstacle|lift|crash|refuse|slip ...]
    LOCATE=true python3 tests/verify_align.py ...      the same with localisation on the map running

Runs each case in its own simulation, two at a time (each needs a few GB of memory). This script plays the part of the driver:
it "holds the key" and forwards /align/cmd_vel. In lift and crash the real scripts/drive.py drives
instead: lift enters, lifts, carries, lowers and leaves; crash kills the controller during entry;
refuse presses I in a wrong position and moves the robot while the lift rises; slip moves the car on
the pads while carrying and kills lift_monitor.py. True positions only score and disturb.
"""
from concurrent.futures import ThreadPoolExecutor
import math,os,signal,subprocess,sys,tempfile,time
from pathlib import Path
root=Path(__file__).resolve().parent.parent
CASES=['offset','push','release','obstacle','lift','crash','refuse','slip']
if len(sys.argv)!=3 or sys.argv[1]!='--one':
    pick=sys.argv[1:] or CASES
    t=time.monotonic()
    with ThreadPoolExecutor(2) as pool:
        codes=list(pool.map(lambda c:subprocess.call([sys.executable,__file__,'--one',c]),pick))
    bad=[c for c,code in zip(pick,codes) if code]
    print('PASS' if not bad else 'FAILED: '+', '.join(bad),f'({time.monotonic()-t:.0f} s)')
    sys.exit(bool(bad))
case=sys.argv[2]
os.environ['GZ_PARTITION']=f'align_{case}_{os.getpid()}'
os.environ['ROS_DOMAIN_ID']=str((53 if os.environ.get('LOCATE')=='true' else 71)+CASES.index(case))
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
os.environ['OPENBLAS_NUM_THREADS']='1'
import rclpy
from geometry_msgs.msg import Twist as RosTwist
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool,String
from gz.transport13 import Node as GzNode
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
CAR=(-29.7,-42.05);YAW=-math.pi/2
true={};height={};sim=[0.];state=[''];cmd=[(0.,0.,-1.)]
def on_pose(m):
    for p in m.pose:
        height[p.name]=p.position.z
        if p.name in('low_amr','car_F1-A02'):true[p.name]=(p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))
def robot():
    """distance to the car centre, side (+left), angle in degrees"""
    x,y,a=true['low_amr'];return y-CAR[1],x-CAR[0],math.degrees(math.remainder(a-YAW,2*math.pi))
def place(distance,side,angle):
    a=YAW+math.radians(angle);r=Pose();r.name='low_amr'
    r.position.x=CAR[0]+side;r.position.y=CAR[1]+distance;r.position.z=.002
    r.orientation.z=math.sin(a/2);r.orientation.w=math.cos(a/2)
    def there():
        d,e,b=robot();return abs(d-distance)<.05 and abs(e-side)<.03 and abs(b-angle)<1
    ask('set_pose',r,Pose,there)
def ask(service,req,kind,done=lambda:False):
    end=time.monotonic()+40                  # the service can appear late while the world is loading
    while '/world/parking/'+service not in gz.service_list() and time.monotonic()<end:time.sleep(.2)
    for _ in range(8):                       # answers can be late while several simulations run
        ok,rep=gz.request('/world/parking/'+service,req,kind,Boolean,3000)
        if ok and rep.data:return
        time.sleep(.5)
        if done():return                     # carried out, only the answer was lost
        say(service,'request: no answer' if not ok else 'request: refused')
    raise RuntimeError(service+' failed')
ctrl=None
def press(k):print(k,file=ctrl.stdin,flush=True)
def keys(k,seconds):
    end=sim[0]+seconds;wall=time.monotonic()+seconds*8+20
    while sim[0]<end:
        assert time.monotonic()<wall,'simulation stalled'
        press(k);rclpy.spin_once(node,timeout_sec=0);time.sleep(.02)
def tick(hold):
    for _ in range(20):rclpy.spin_once(node,timeout_sec=0)
    if ctrl:press('A' if hold else '');time.sleep(.02);return
    active.publish(Bool(data=hold))
    v,w,t=cmd[0];m=Twist()
    if hold and sim[0]-t<.3:m.linear.x=max(-.3,min(.3,v));m.angular.z=max(-.4,min(.4,w))
    pub.publish(m);time.sleep(.02)
def wait(seconds,until=lambda:False,hold=False):
    end=sim[0]+seconds;wall=time.monotonic()+seconds*8+20
    while sim[0]<end and not until():
        assert time.monotonic()<wall,'simulation stalled';tick(hold)
    return until()
def say(*a):print(f'[{case}]',*a,flush=True)
procs=[];signal.signal(signal.SIGTERM,lambda *_:sys.exit('terminated'))
def run(args,log):procs.append(subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
(root/'results').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory() as tmp,open(root/f'results/align_{case}.log','w') as log:
    try:
        subprocess.run([sys.executable,root/'scripts/prepare.py','parking-drive.sdf',tmp,'sensors'],check=True)
        run(['gz','sim','-r','-s',tmp+'/drive.sdf'],log)
        run(['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],log)
        run(['ros2','launch',str(root/'vision/sensors.launch.py'),'rviz:=false','locate:='+os.environ.get('LOCATE','false')],log)
        rclpy.init();node=rclpy.create_node('align_check')
        node.create_subscription(Clock,'/clock',lambda m:sim.__setitem__(0,m.clock.sec+1e-9*m.clock.nanosec),rclpy.qos.qos_profile_sensor_data)
        phases=[]
        def on_state(m):
            state[0]=m.data;p=m.data.split()[0]
            if p!='IDLE' and (not phases or phases[-1]!=p):phases.append(p);say(f'{sim[0]:6.1f} s ',m.data)
        node.create_subscription(String,'/align/state',on_state,20)
        node.create_subscription(RosTwist,'/align/cmd_vel',lambda m:cmd.__setitem__(0,(m.linear.x,m.angular.z,sim[0])),5)
        active=node.create_publisher(Bool,'/align/active',5)
        gz=GzNode();gz.subscribe(Pose_V,'/world/parking/dynamic_pose/info',on_pose);pub=gz.advertise('/amr/cmd_vel',Twist)
        end=time.monotonic()+50
        while not(len(true)==2 and ' m ' in state[0]):
            assert time.monotonic()<end,f'no data, see results/align_{case}.log';tick(False)
        if case in('offset','lift'):place(5.4,.30,10)
        if case in('refuse','slip'):place(0,.10 if case=='refuse' else 0,0)
        if case in('lift','crash','refuse','slip'):
            shown=root/f'results/align_{case}_driver.log'
            ctrl=subprocess.Popen([sys.executable,'-u',str(root/'scripts/drive.py')],stdin=subprocess.PIPE,text=True,stdout=shown.open('w'),
                                  env=dict(os.environ,AMR_LOCK=f'/tmp/low-amr-{case}-{os.getpid()}.lock',AMR_WAIT='60'))
        wait(3.5);before=true['car_F1-A02'];s=robot();say(f'start: {s[0]:.2f} m, {s[1]*1000:+.0f} mm, {s[2]:+.1f} deg')
        assert abs(cmd[0][0])+abs(cmd[0][1])==0,'moves without key'
        shows=lambda:shown.read_text().split('\n')[-2]
        def vision(name):
            pid=subprocess.run(['pgrep','-g',str(procs[-1].pid),'-f',name],capture_output=True,text=True).stdout.split()
            assert len(pid)==1,pid
            return int(pid[0])
        def until(text,seconds):
            end=sim[0]+seconds
            while text not in shows():
                assert sim[0]<end,f'expected {text}, window shows {shows()}'
                keys('',.05)
        def car():return true['car_F1-A02'],height['car_F1-A02']
        def drives():
            a=robot()[0];c=true['low_amr'];keys('D',.8);keys('',.8);d=true['low_amr'];return math.hypot(d[0]-c[0],d[1]-c[1])
        if case in('refuse','slip'):vision('lift_monitor.py')
        if case=='refuse':
            keys('I',.15);keys('',1.5);say(f'I at 100 mm to the side: lift {height["lift"]*1000:.0f} mm, {shows()}');assert height['lift']<.002 and any(l.startswith('ALIGN') for l in shown.read_text().split('\n')[-40:])
            place(0,0,0);wait(3.5);keys('I',.15)
            end=sim[0]+4
            while height['lift']<.03:
                assert sim[0]<end,shows()
                keys('',.02)
            place(0,.10,0);high=0;end=sim[0]+12
            while 'REJECT' not in shows() or height['lift']>.002:
                assert sim[0]<end,shows()
                keys('',.05);high=max(high,height['lift'])
            say(f'moved aside while rising: went to {high*1000:.0f} mm, lowered by itself, {shows()}')
            assert .17<high<.19
            place(0,0,0);wait(3.5);keys('I',.15);until('CARRY',14);say(f'centred again: car raised to {car()[1]*1000:.0f} mm');assert car()[1]>.11
            say('ok');sys.exit()
        if case=='slip':
            keys('I',.15);until('CARRY',14);m=drives();say(f'carrying: drove {m:.2f} m, {shows()}');assert m>.2 and 'CARRY' in shows()
            d,e,a=robot();place(d,e+.045,a);keys('',1.5);d2,e2,_=robot();say(f'robot moved {(e2-e)*1000:.0f} mm under the car: {shows()}')
            assert 'SLIP' in shows();m=drives();say(f'arrow key now moves it {m*1000:.1f} mm');assert m<.005
            keys('K',.15);keys('',4.6);say(f'K: lift {height["lift"]*1000:.0f} mm');assert height['lift']<.002
            # The car was carried away from its bay: put the robot under its present position
            c=true['car_F1-A02'];place(c[1]-CAR[1],c[0]-CAR[0],0);wait(3.5);keys('I',.15);until('CARRY',14)
            os.kill(vision('lift_monitor.py'),signal.SIGKILL);keys('',1.5);h=height['lift'];m=drives()
            say(f'lift monitor killed: lift {h*1000:.0f} mm, arrow key moves it {m*1000:.1f} mm, {shows()}');assert m<.005 and h>.22
            keys('K',.15);keys('',4.6);say(f'K still lowers: lift {height["lift"]*1000:.0f} mm');assert height['lift']<.002
            m=drives();say(f'and it can drive away: {m:.2f} m');assert m>.2
            say('ok');sys.exit()
        inside=lambda d:lambda:phases and phases[-1]=='ENTER' and robot()[0]<d
        if case=='push':
            assert wait(60,inside(2.0),True),state[0]
            d,e,a=robot();place(d,e+.05,a);say('pushed 50 mm to the left')
        if case=='release':
            assert wait(60,inside(1.6),True),state[0]
            wait(1);a=robot()[0];wait(2);b=robot()[0];say(f'key released for 3 s, moved {abs(a-b)*1000:.1f} mm after stopping')
            assert abs(a-b)<.002
        if case=='obstacle':
            leg='<sdf version="1.10"><model name="leg"><static>true</static><link name="l"><visual name="v"><geometry><cylinder><radius>0.06</radius><length>0.6</length></cylinder></geometry></visual></link></model></sdf>'
            r=EntityFactory();r.sdf=leg;r.pose.position.x=CAR[0]+.2;r.pose.position.y=CAR[1]-.3;r.pose.position.z=.3
            assert wait(60,inside(3.0),True)
            ask('create',r,EntityFactory)
            assert wait(30,lambda:'in the way' in state[0],True),'did not stop for the obstacle'
            wait(1,hold=True);a=robot()[0];wait(2,hold=True);b=robot()[0];gap=a-1.06+.3-.06
            say(f'stopped {gap:.2f} m before the obstacle, moved {abs(a-b)*1000:.1f} mm');assert abs(a-b)<.002 and gap>.2
            q=Entity();q.name='leg';q.type=Entity.MODEL
            ask('remove',q,Entity);say('obstacle removed')
        if case=='crash':
            assert wait(60,inside(2.0),True),state[0]
            os.kill(vision('align_controller.py'),signal.SIGKILL);a=robot()[0]
            wait(2,hold=True);b=robot()[0];wait(3,hold=True);c=robot()[0]
            last=shown.read_text().split('\n')[-2]
            say(f'controller killed: rolled {abs(a-b)*1000:.0f} mm, then {abs(b-c)*1000:.1f} mm; window shows {last}')
            assert abs(b-c)<.002 and abs(a-b)<.40 and last.startswith('WAIT')
            say('ok');sys.exit()
        done=wait(130,lambda:'ready to lift' in state[0] or phases and phases[-1] in('LOST','FAILED'),True)
        wait(1,hold=True)
        d,e,a=robot();c=true['car_F1-A02'];moved=math.hypot(c[0]-before[0],c[1]-before[1])*1000
        say(f'end: {state[0]}');say(f'true: along {d*1000:+.1f} mm, side {e*1000:+.1f} mm, angle {a:+.2f} deg, car moved {moved:.2f} mm')
        assert 'ready to lift' in state[0]
        assert abs(d)<.030 and abs(e)+.78*abs(math.sin(math.radians(a)))<.038 and moved<1
        assert ('BACK' in phases)==(case=='push'),phases
        if case=='lift':
            wait(.6);keys('I',.15);until('CARRY',14);z=height['car_F1-A02'];c=true['car_F1-A02'];say(f'I key: car raised to {z*1000:.0f} mm')
            assert z>.11
            keys('D',2.8);keys('',1.2);e=true['car_F1-A02'];say(f'carried {math.hypot(e[0]-c[0],e[1]-c[1]):.2f} m, height {height["car_F1-A02"]*1000:.0f} mm')
            assert math.hypot(e[0]-c[0],e[1]-c[1])>1 and height['car_F1-A02']>.11
            keys('K',.15);keys('',4.6);c=true['car_F1-A02'];a=robot()[0];assert height['lift']<.002 and height['car_F1-A02']<.05
            keys('D',.6);keys('',1.3);e=true['car_F1-A02'];say(f'lowered and left {abs(robot()[0]-a):.2f} m, car moved {math.hypot(e[0]-c[0],e[1]-c[1])*1000:.1f} mm')
            assert abs(robot()[0]-a)>.3 and math.hypot(e[0]-c[0],e[1]-c[1])<.01
        say('ok')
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
