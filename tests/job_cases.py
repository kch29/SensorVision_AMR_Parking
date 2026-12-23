"""Quick checks of the order of steps in scripts/job_logic.py. No Gazebo or ROS needed.

    python3 tests/job_cases.py
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'scripts'))
from job_logic import STEPS,Job,State
NORMAL=dict(GO=[dict(route='DRIVE'),dict(route='ARRIVED',stopped=False),dict(route='ARRIVED')],
    ALIGN=[dict(align='ALIGN'),dict(align='ENTER'),dict(align='DONE'),dict(align='DONE',ready=True,stopped=False),dict(align='DONE',ready=True)],
    LIFT=[dict(guard='IDLE'),dict(guard='RAISE',down=False,busy=True),dict(guard='WEIGH',down=False,busy=True),dict(guard='CARRY',down=False,carried=True)],
    CARRY=[dict(up=1,route=''),dict(up=1,route='DRIVE'),dict(up=1,route='CHECK'),dict(up=1,route='ARRIVED')],
    LOWER=[dict(up=1),dict(down=False,busy=True),dict(busy=True),dict(),dict(),dict()],
    LEAVE=[dict(route=''),dict(route='DRIVE'),dict(route='ARRIVED')])
def state(d):
    d=dict(d)
    if d.pop('up',0):d.update(down=False,carried=True,guard=d.get('guard','CARRY'))
    return State(**{**dict(route='',align='',unseen=False,ready=False,guard='IDLE',stopped=True,down=True,carried=False,busy=False),**d})
def run(rows,start='GO',dt=.6):
    """Feed one state after another; returns the steps that were passed and the word at the end"""
    j=Job();j.start(0.,start=='CARRY');j.go(start,0.);seen=[start]
    for k,d in enumerate(rows):
        word=j.update(k*dt,state(d))
        if word:assert j.step=='';return seen,word
        if j.step!=seen[-1]:seen.append(j.step)
    return seen,''
def upto(step):return [d for s in STEPS[:STEPS.index(step)] for d in NORMAL[s]]
allrows=[d for s in STEPS for d in NORMAL[s]];ok=[]
def check(name,got,want):ok.append(got==want);print('ok  ' if ok[-1] else 'FAIL',name,'' if ok[-1] else f'{got} instead of {want}')
check('all steps in order',run(allrows),(list(STEPS),'FINISHED'))
j=Job();j.start(0.,True);check('starts with CARRY when a car is up',j.step,'CARRY')
j.start(0.,False,True);check('starts with LIFT when ready below the chosen car',j.step,'LIFT')
check('every step passes only with its last signal',[run(upto(s)+NORMAL[s][:-1])[0][-1] for s in STEPS],list(STEPS))
for step,row,word in(('GO',dict(route='LOST'),'LOST'),('GO',dict(route='NOGOAL'),'NOGOAL'),('GO',dict(route='FAILED'),'FAILED'),('GO',dict(down=False,busy=True),'LIFT'),
    ('ALIGN',dict(align='LOST',unseen=True),'NO-CAR'),('ALIGN',dict(align='LOST'),'LOST'),('ALIGN',dict(align='FAILED'),'FAILED'),
    ('LIFT',dict(guard='REJECT',down=False,busy=True),'REJECT'),('LIFT',dict(guard='BADLOAD',down=False),'BADLOAD'),
    ('CARRY',dict(guard='SLIP',down=False),'SLIP'),('CARRY',dict(up=1,route='FULL'),'FULL'),('CARRY',dict(up=1,route='LOST'),'LOST'),
    ('LEAVE',dict(route='FAILED'),'FAILED'),('LEAVE',dict(busy=True),'LIFT')):
    check(f'{step}: {word}',run(upto(step)+[row]),(list(STEPS[:STEPS.index(step)+1]),word))
check('under the car but never ready',run([dict(align='DONE')]*12,'ALIGN'),(['ALIGN'],'ALIGN'))
check('lift does not arrive',run([dict(guard='RAISE',down=False,busy=True)]*70,'LIFT'),(['LIFT'],'FAILED'))
check('car stays on the pads',run([dict(busy=True)]*36,'LOWER'),(['LOWER'],'FAILED'))
print('PASS' if all(ok) else 'FAILED',f'{sum(ok)}/{len(ok)}');sys.exit(not all(ok))
