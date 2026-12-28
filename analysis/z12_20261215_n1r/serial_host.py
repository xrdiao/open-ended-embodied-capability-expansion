"""Benchmark transport, not full firmware. Units SI internally."""
from pathlib import Path
import os,sys,tty,pty,time,select,struct,math,json,subprocess as sp
Z=Path(__file__).resolve().parent
def attach(a,d,case,log):
 i=next(i for i,x in enumerate(a) if x.endswith('envs/franka_ros'))
 a[i:i+2]=[str(Z.parents[2]/'oce-z9-20261214/ubuntu-tools'),'/opt/python']
 a+=['--unsetenv','CONDA_PREFIX','--setenv','PATH','/opt/python/bin:/usr/bin:/bin','--setenv','PYTHONPATH','/opt/python/site']
 if not case:return a,None
 m,s=pty.openpty()
 try:
  tty.setraw(s)
  child=sp.Popen([sys.executable,'-u',__file__,str(d),str(case),str(m),str(s)],pass_fds=(m,s),stdout=log,stderr=sp.STDOUT)
  a+=['--dev-bind',os.ttyname(s),'/dev/ttyUSB0']
  return a,child
 finally:os.close(m);os.close(s)
def score(d,x):
 rows=[json.loads(l) for l in (d/'trace').read_text().splitlines()]
 t,X,Y,H,V,W,B=rows[-1]
 hit=[r for r in rows if r[6]]
 stop=max(max(abs(r[4]),abs(r[5])) for r in rows if r[0]>=t-1)
 retreat=x-X;deg=math.degrees(math.remainder(H,2*math.pi))
 lat=max(abs(r[2]) for r in rows)
 turn=next((r[1] for r in rows if abs(r[3])>math.radians(12)),None)
 peak=max((abs(r[4]) for r in hit),default=0.)
 seq=bool(hit) and turn is not None and x-turn>=.245 and not any(abs(r[3])>math.radians(12) for r in rows if r[0]<=hit[0][0])
 return dict(contact_plane=x,hit=bool(hit),impact=peak,retreat=retreat,yaw=deg,stop=stop,lateral=lat,sequence=seq,physical=seq and peak<=.12+1e-8 and abs(retreat-.30)<=.05 and abs(deg-90)<=8 and lat<=.065 and stop<.001)
groups={0:(7,26),1:(7,16),2:(17,20),3:(21,26),4:(27,34),5:(35,42),6:(7,42),100:(7,58),101:(43,58),106:(46,51),107:(54,58)}
lengths={128:0,129:1,130:0,131:0,132:0,133:0,134:0,135:0,136:0,137:4,138:1,139:3,141:1,142:1,143:0,144:3,145:4,146:4,150:1,162:1,163:1,164:1,165:1,173:0,7:0}
def serve(d,xmax,m):
 vel_scale={.78:1.,.56:.78,1.18:.96}[xmax]
 wheel=.00044456;track=.235
 mode=0;L=R=0;X=Y=H=DL=DR=D=A=0.;hit=False
 buf=b'';stream=[];active=False;prev=begin=last=sent=time.monotonic()
 trace=(d/'trace').open('w',buffering=1)
 wire=(d/'wire').open('w',buffering=1)
 def packet(k):
  nonlocal D,A
  if k in groups:
   lo,hi=groups[k];return b''.join(packet(j) for j in range(lo,hi+1))
  if not 7<=k<=58:return b''
  val={7:3*hit,19:round(D*1000),20:round(math.degrees(A)),22:14500,25:2000,26:3000,35:mode,38:len(stream),39:round((L+R)/2),41:R,42:L,43:round(DL/wheel),44:round(DR/wheel)}.get(k,0)
  if k==19:D-=val/1000
  if k==20:A-=math.radians(val)
  return struct.pack('>H',val&65535) if k in (19,20,22,23,25,26,27,28,29,30,31,33,39,40,41,42,43,44,46,47,48,49,50,51,54,55,56,57) else bytes([val&255])
 def respond(data):
  if data and select.select([],[m],[],0)[1]:
   os.write(m,data);print(round(now-begin,5),'TX',data.hex(),file=wire)
 while True:
  now=time.monotonic();dt=now-prev;prev=now
  v=(L+R)*.0005*vel_scale;w=(R-L)*.001*vel_scale/track
  dx=v*dt*math.cos(H+w*dt/2);dy=v*dt*math.sin(H+w*dt/2)
  ratio=min(1.,max(0.,(xmax-X)/dx)) if dx>0 else 1.
  X+=dx*ratio;Y+=dy*ratio;H+=w*dt;hit=X>=xmax-1e-7
  D+=v*dt*ratio;A+=w*dt;DL+=(v*ratio-w*track/2)*dt;DR+=(v*ratio+w*track/2)*dt
  if now-last>=.008 or hit:
   print(json.dumps([now-begin,X,Y,H,v,w,hit]),file=trace);last=now
  if active and stream and now-sent>=.015:
   data=b''.join(bytes([k])+packet(k) for k in stream)
   if len(data)<256:
    msg=bytes([19,len(data)])+data;respond(msg+bytes([-sum(msg)%256]))
   sent=now
  if not select.select([m],[],[],.003)[0]:continue
  buf+=os.read(m,2048)
  while buf:
   op=buf[0];n=lengths.get(op,0)
   if op in (148,149):
    if len(buf)<2:break
    n=1+buf[1]
   if op==140:
    if len(buf)<3:break
    n=2+buf[2]*2
   if len(buf)<=n:break
   b=buf[1:n+1];buf=buf[n+1:]
   print(round(now-begin,5),'RX',op,b.hex(),mode,file=wire)
   if op in (7,128,133,173):
    mode=int(op==128);L=R=0;active=False;stream=[]
   elif mode:
    if op in (130,131,132):mode=3 if op==132 else 2
    elif op in (137,145,146) and mode>=2:
     r,l=struct.unpack('>hh',b)
     if op==137:
      if l in (-32768,32767,0):l=r
      elif l in (1,-1):r,l=r*l,-r*l
      else:r,l=r*(1+117.5/l),r*(1-117.5/l)
     elif op==146:r,l=r*2,l*2
     R,L=[max(-500,min(500,round(q))) for q in (r,l)]
    elif op==142:respond(packet(b[0]))
    elif op==149:respond(b''.join(packet(k) for k in b[1:]))
    elif op==148:stream=list(b[1:]);active=True
    elif op==150:active=bool(b[0])
if __name__=='__main__':
 try:serve(Path(sys.argv[1]),float(sys.argv[2]),int(sys.argv[3]))
 except KeyboardInterrupt:pass
