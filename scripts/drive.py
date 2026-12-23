"""Manual AMR driver. Gazebo poses guard the simulated demonstration.

With sensors (start.sh drive sensors) the A key follows the speed proposed by
vision/align_controller.py, and the I key and driving with a car follow vision/lift_monitor.py.
In locate mode one press of G drives to the bay chosen in RViz with the speed proposed by
vision/route_controller.py, with a car on the lift into the bay; any key stops. One press of M does
all steps to move a car to another bay, in the order of scripts/job_logic.py. Gazebo poses are then used only to wait for the start.
This program still decides what is sent to the robot, and K lowers the lift without any of the
vision programs.
"""
import sys,os,time,math,signal,select,fcntl,json
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.model_pb2 import Model

from job_logic import DRIVES,Job,State

TOP=.230
snapshot=None
def receive(m):
    global snapshot
    carposes={};robot=platform=None
    for p in m.pose:
        if p.name=='low_amr':robot=p
        elif p.name=='lift':platform=p
        elif p.name.startswith('car_F1-'):carposes[p.name]=p
    if not robot or not platform or not carposes:return
    r=robot.position
    name=min(carposes,key=lambda k:math.hypot(carposes[k].position.x-r.x,carposes[k].position.y-r.y))
    c=carposes[name].position
    yaw=lambda p:2*math.atan2(p.orientation.z,p.orientation.w)
    angle=yaw(robot)
    dx,dy=c.x-r.x,c.y-r.y
    along=dx*math.cos(angle)+dy*math.sin(angle)
    cross=dy*math.cos(angle)-dx*math.sin(angle)
    err=math.remainder(angle-yaw(carposes[name]),math.pi)
    stamp=m.header.stamp.sec+1e-9*m.header.stamp.nsec
    snapshot=(time.monotonic(),stamp,platform.position.z,along,cross,err,c.z,name[4:],r.x,r.y,angle)

# Sensor guidance, bridged from ROS 2 by vision/bridge.yaml
PHASES={'ALIGN':'LINE-UP','CHECK':'CHECK','ENTER':'ENTER','DONE':'DONE','BACK':'RETRY','LOST':'LOST','FAILED':'FAILED'}
proposal=(0.,0.,0.)
phase='WAIT'
unseen=False
def receive_proposal(m):
    global proposal
    proposal=(time.monotonic(),m.linear.x,m.angular.z)
def receive_phase(m):
    global phase,unseen
    unseen='car not seen' in m.data
    phase='BLOCKED' if 'in the way' in m.data else PHASES.get(m.data.split(' ')[0],'WAIT')
odometry=(0.,0.,False)      # received, simulation time, moving
height=(0.,0.)              # received, lift height
guard=(0.,{})               # received, state of vision/lift_monitor.py
def receive_odometry(m):
    global odometry
    odometry=(time.monotonic(),m.header.stamp.sec+1e-9*m.header.stamp.nsec,abs(m.twist.linear.x)>.012 or abs(m.twist.angular.z)>.025)
def receive_height(m):
    global height
    height=(time.monotonic(),sum(j.axis1.position for j in m.joint))
def receive_guard(m):
    global guard
    guard=(time.monotonic(),json.loads(m.data))
way=(0.,'','-','')          # received, phase, bay and step of the job from vision/route_controller.py
at_car=False                # the robot stands in the bay of the car that M moves
course=(0.,0.,0.)
def receive_way(m):
    global way,at_car
    at_car=' at-car' in m.data
    way=(time.monotonic(),*m.data.split(' ')[:2],m.data.partition('[')[2].rstrip(']'))
def receive_course(m):
    global course
    course=(time.monotonic(),m.linear.x,m.angular.z)
def clamp(v,limit):return max(-limit,min(limit,v))

def end(*_):raise SystemExit
def main():
    lock=open(os.environ.get('AMR_LOCK','/tmp/low-amr-drive.lock'),'a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:sys.exit('AMR control already active.')
    node=Node()
    node.subscribe(Pose_V,'/world/parking/dynamic_pose/info',receive)
    pub=node.advertise('/amr/cmd_vel',Twist)
    lift=node.advertise('/amr/lift',Double)
    active=node.advertise('/amr/align/active',Boolean)
    node.subscribe(Twist,'/amr/align/cmd_vel',receive_proposal)
    node.subscribe(StringMsg,'/amr/align/state',receive_phase)
    request=node.advertise('/amr/lift_guard/request',Boolean)
    node.subscribe(Odometry,'/amr/odom',receive_odometry)
    node.subscribe(Model,'/amr/lift_joints',receive_height)
    node.subscribe(StringMsg,'/amr/lift_guard/state',receive_guard)
    driving=node.advertise('/amr/route/active',Boolean)
    node.subscribe(Twist,'/amr/route/cmd_vel',receive_course)
    node.subscribe(StringMsg,'/amr/route/state',receive_way)
    working=node.advertise('/amr/route/job',StringMsg)
    job=Job();sensors=False;look=0;lifting=False;auto=held=0
    for sig in [signal.SIGHUP,signal.SIGINT,signal.SIGTERM]:signal.signal(sig,end)
    buf=b'';line='';last=0
    try:
        deadline=time.monotonic()+float(os.getenv("AMR_WAIT", 9))
        while not (snapshot and pub.has_connections() and lift.has_connections()):
            if time.monotonic()>deadline:sys.exit('Restart parking with the updated AMR and press Play.')
            time.sleep(.05)
        print('READY',flush=True)
        target=None;previous=set();stationary=None;old=None;report=0;warn='';until=0
        while True:
            if select.select([0],[],[],.04)[0]:
                data=os.read(0,8192)
                if not data:break
                buf+=data
                if b'\n' in buf:
                    *lines,buf=buf.split(b'\n')
                    line=lines[-1].decode('ascii').strip()
                    last=time.monotonic()
            now=time.monotonic()
            keys=set(line) if now-last<.25 else set()
            fresh=keys-previous;previous=keys
            if not sensors and (fresh or now>look):
                sensors='/amr/front_lidar/scan' in node.topic_list();look=now+1
                if sensors:old=None
            tm,t,h,dx,dy,da,z,name,x,y,a=snapshot
            g={}
            if sensors:
                tm=min(odometry[0],height[0]);t=odometry[1];h=height[1]
                if now-guard[0]<.5:g=guard[1]
            if old is None or t<old[0]:stationary=t
            elif sensors:
                if odometry[2]:stationary=t
            elif t>old[0] and (math.hypot(x-old[1],y-old[2])>.012*(t-old[0]) or abs(math.remainder(a-old[3],2*math.pi))>.025*(t-old[0])):stationary=t
            old=t,x,y,a
            stale=now-tm>1.0
            aligned=abs(dx)<.065 and abs(dy)+.78*abs(math.sin(da))<.038
            down=h<.002;up=h>TOP-.002
            busy=not (down or up) or (target is not None and abs(h-target)>.002)
            stopped=t-stationary>.25
            carried=up and z>.11 and abs(dx)<.14 and abs(dy)<.075
            if sensors:
                aligned=g.get('ready',False)
                carried=up and lifting and g.get('drive',False)
                if down and not g.get('empty',True):busy=True      # something still rests on the pads
            if fresh & set('IK'):
                if stale or not stopped or keys & set('UDLRA'):
                    warn='STOP';until=now+2
                elif 'K' in fresh:
                    target=0.;until=0;lifting=False
                elif sensors and not down:pass                     # already up or on the way
                elif aligned:
                    target=h if sensors else TOP;until=0;lifting=sensors
                else:warn='ALIGN';until=now+2
            if lifting and g:
                # Height proposed by lift_monitor.py. If it falls silent, the lift stays where it is
                if g['phase']!='IDLE':target=clamp(g['target'],TOP)
                if g['phase']=='REJECT' and down:lifting=False;target=0.;warn='REJECT';until=now+4
            if target is not None:
                lift.publish(Double(data=target/3))
                busy=busy and sensors or abs(h-target)>.002
            if lifting and not up:busy=True
            msg=Twist();guided=False
            if auto:
                # Any key, a moving lift or a car that slipped ends the drive; G has to be pressed again.
                # When positions or the window fall silent the robot stands still, for good after 5 seconds
                pause=stale or now-last>.5 or up and not g
                if not pause:held=now
                if fresh or now-held>5 or not job.step and not pause and (busy or not(down or carried)):
                    auto=0
                    if job.step in ('LIFT','LOWER') and 'K' not in fresh:target=0. if down else h;lifting=False      # halt the lift too
                    job.step=''
                elif pause:auto=now
                elif job.step in ('',*DRIVES) and now-max(auto,way[0])>3:auto=0;job.step='';warn='NO-MAP';until=now+4
                elif job.step:
                    word=job.update(t,State(way[1] if way[3]==job.step else '',phase if now-proposal[0]<.5 else '',unseen,
                                            aligned,g.get('phase'),stopped,down,carried,busy))
                    if word:auto=0;warn=word;until=now+5
                    elif job.step=='LIFT' and not lifting:target=h;lifting=True
                    elif job.step=='LOWER':target=0.;lifting=False
                elif way[0]>auto+.3 and way[1] in ('ARRIVED','FULL','LOST','FAILED','NOGOAL'):auto=0;warn=way[1];until=now+5
                if auto and not pause and job.step=='ALIGN':
                    guided=True
                    if now-proposal[0]<.5:msg.linear.x=clamp(proposal[1],.25);msg.angular.z=clamp(proposal[2],.40)
                elif auto and not pause and now-course[0]<.5 and way[3]==job.step and job.step in ('',*DRIVES):
                    msg.linear.x=clamp(course[1],.85 if up else 1.25)
                    msg.angular.z=clamp(course[2],.45 if up else .80)
            elif fresh & set('GM') and (down or carried) and not busy and not stale:
                if sensors and now-way[0]<1:
                    auto=held=now;until=0
                    if 'M' in fresh:job.start(t,carried,aligned and stopped and at_car)
                else:warn='NO-MAP';until=now+4                  # only locate mode knows where the robot is
            if not auto and not stale and not busy and (down or carried) and not keys & set('IK'):
                if 'A' in keys and down and sensors:
                    # Never fall back to simulator positions: without a recent proposal, stand still
                    guided=True
                    if now-proposal[0]<.5:
                        msg.linear.x=clamp(proposal[1],.25)
                        msg.angular.z=clamp(proposal[2],.40)
                elif 'A' in keys and down:
                    if abs(dy)<.03 and abs(da)<.012 and abs(dx)<6.5:
                        msg.linear.x=math.copysign(min(.95,abs(dx)*1.50),dx) if abs(dx)>.009 else 0.
                    else:warn='ALIGN';until=now+.5
                else:
                    msg.linear.x=(.80 if up else 1.50)*(('U' in keys)-('D' in keys))
                    msg.angular.z=(.40 if up else .80)*(('L' in keys)-('R' in keys))
            pub.publish(msg)
            active.publish(Boolean(data=guided))
            driving.publish(Boolean(data=bool(auto) and held==now and job.step in ('',*DRIVES)))
            working.publish(StringMsg(data=job.step))
            request.publish(Boolean(data=lifting))
            if now-report>.15:
                status=('PAUSE' if stale else warn if now<until else
                        ({'DRIVE':'GO'}.get(way[1],way[1]) if now-course[0]<.5 and way[1]!='IDLE' else 'WAIT') if auto and job.step in ('',*DRIVES) else
                        'HALT' if sensors and target and not lifting and not down else
                        g.get('phase','WAIT') if lifting and g.get('phase') not in ('IDLE','RAISE','CARRY') else 'LIFT' if busy else
                        (phase if now-proposal[0]<.5 else 'WAIT') if guided else
                        'CARRY' if carried else 'LOWER' if up else 'MOVING' if not stopped else 'READY' if aligned else 'DRIVE')
                where=[round(dx*1000),round(dy*1000)]
                if sensors:
                    name=way[2]+(f'({job.number()})' if job.step else '') if auto or now<until and warn in ('ARRIVED','FULL','LOST','FAILED','FINISHED') else 'SENSOR';where=[round(v*1000) for v in g.get('offset') or ()] or ['-','-']
                print(status,name,round(h*1000),*where,flush=True)
                report=now
    finally:
        for _ in range(8):pub.publish(Twist());time.sleep(.03)
if __name__=='__main__':main()

