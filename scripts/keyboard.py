"""Linux keyboard window. Only send motion while focused."""
import os,sys,time,signal,subprocess as sp
import tkinter as tk
from pathlib import Path
here=Path(__file__).resolve().parent
app=tk.Tk()
app.title('AMR 01 | Ubuntu')
app.configure(bg='#142436')
app.attributes('-topmost',True)
status=tk.StringVar(value='Starting Gazebo...')
for label in ['AMR 01    /    DRIVE + LIFT',status,'↑ Forward     ↓ Reverse\n← Left              Right →','A  Align     I  Lift     K  Lower','G  Go to bay     M  Move car\nany key  Stop','C  Camera    Space  Stop    Esc  Exit']:
    opts={'text':label} if isinstance(label,str) else {'textvariable':label}
    tk.Label(app,**opts,bg='#142436',fg='#59e2ce' if label is status else 'white',font=('Sans',12),pady=10,width=36).pack()
keys={'up':'U','down':'D','left':'L','right':'R','a':'A','i':'I','k':'K','g':'G','m':'M','space':'S'}
held=set()
pulse={}
pending={}
def clear(*_):
    held.clear()
    pulse.clear()
def press(event):
    key=event.keysym.lower()
    if key in pending:app.after_cancel(pending.pop(key))
    if key in held:return
    if key=='escape':app.destroy();return
    if key=='space':clear()
    if key=='c':sp.Popen([sys.executable,here/'control.py','focus'])
    if key not in keys and key!='c':pulse['space']=time.monotonic()+.18;return      # any other key also stops a drive to a bay
    if key in ('i','k','g','m','space'):pulse[key]=time.monotonic()+.18
    held.add(key)
def release(event):
    key=event.keysym.lower()
    def drop():
        pending.pop(key,None)
        held.discard(key)
    pending[key]=app.after_idle(drop)
app.bind('<KeyPress>',press)
app.bind('<KeyRelease>',release)
app.bind('<FocusOut>',clear)
app.bind('<Button>',lambda _:pulse.update(space=time.monotonic()+.18))      # so does a click into this window
signal.signal(signal.SIGTERM,lambda *_:app.destroy())
driver=sp.Popen([sys.executable,'-u',here/'drive.py'],stdin=sp.PIPE,stdout=sp.PIPE,env=dict(os.environ,AMR_WAIT='90'))
os.set_blocking(driver.stdout.fileno(),False)
buffer=b''
def tick():
    global buffer
    if driver.poll() is not None:
        status.set('Controller disconnected')
        app.after(1800,app.destroy)
        return
    buffer+=driver.stdout.read() or b''
    while b'\n' in buffer:
        line,buffer=buffer.split(b'\n',1)
        fields=line.decode().split()
        if len(fields)==5:
            status.set(f'{fields[0]}   {fields[1]}   {fields[2]} mm\nOffset   {fields[3]} / {fields[4]} mm')
    active=held|{k for k,t in pulse.items() if t>time.monotonic()}
    msg='S' if 'space' in active else ''.join(keys.get(k,'') for k in active)
    try:
        driver.stdin.write((msg+'\n').encode())
        driver.stdin.flush()
    except BrokenPipeError:app.destroy();return
    app.after(45,tick)
try:
    tick()
    app.mainloop()
finally:
    try:driver.stdin.close()
    except BrokenPipeError:pass
    try:driver.wait(timeout=2)
    except sp.TimeoutExpired:driver.terminate();driver.wait()
