#!/usr/bin/env python3
# DOES THE EKF KEEP A VIO WHOSE SCALE IS OFF FOR SECONDS? ArduCopter SITL on a
# synthetic VIO with the errors measured on the no-GPS station trips (scale 0.25
# to 1.5 for 4-9 s at a time, drop-outs), a 560 m loop at 25 m, 3 m/s of wind.
# No camera and no world, so a minute or two a run.
#
#   AP=<dir with arducopter and the .parm files> OUT=<dir> \
#     ekf_gate.py NAME INSTANCE SEED ["PARAM=VALUE PARAM=VALUE"]
#
# the .parm files: copter.parm (ArduPilot's) and this directory's. "EK3_GLITCH_RAD=25"
# is ArduPilot's default, the arm kestrel_vio.parm's 0 was measured against.
import sys,os,time,math,random,subprocess,shutil
os.environ['MAVLINK20']='1'
from pymavlink import mavutil
name,inst,seed,over=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]),sys.argv[4] if len(sys.argv)>4 else ''
B=os.environ.get('AP','.');d=os.path.join(os.environ.get('OUT','ekf_gate'),name);shutil.rmtree(d,ignore_errors=True);os.makedirs(d)
for f in os.listdir(B):
    if f.endswith('.parm'): shutil.copy(f'{B}/{f}',d)
open(d+'/x.parm','w').write('\n'.join(p.replace('=',' ') for p in over.split())+'\nPRX1_TYPE 0\nSIM_WIND_SPD 3\nSIM_WIND_DIR 240\nSIM_WIND_TURB 1\nWPNAV_SPEED 500\nWP_SPD 5\n')
SP=float(os.environ.get("SP","2.5"))
ap=subprocess.Popen([os.path.abspath(B)+'/arducopter','--model','+','--speedup',str(SP),f'-I{inst}','-w','--defaults','copter.parm,kestrel_sitl.parm,kestrel_dock.parm,kestrel_vio.parm,x.parm'],cwd=d,stdout=open(d+'/ap.log','w'),stderr=subprocess.STDOUT)
time.sleep(1.0)
R=random.Random(seed)
m=mavutil.mavlink_connection(f'tcp:127.0.0.1:{5760+10*inst}',source_system=1,source_component=197);m.wait_heartbeat()
def interval(i,hz): m.mav.command_long_send(1,1,511,0,i,1e6/hz,0,0,0,0,0)
for i,h in((108,25),(32,10),(30,20)): interval(i,h)
import collections
tr=None;home=None;att=None;loc=None;simt=0;oe=on=0;last=None;nexto=0;armed=False;mode=None
# truth -> VIO: a scale that jumps for a few seconds at the forest's edges, drop-outs
ev=[];t=8.0
while t<200:
    dur=R.uniform(4,9);kind=R.random()
    ev.append((t,t+dur,None if kind<0.2 else R.choice([0.25,0.7,0.8,1.25,1.35,1.5])));t+=dur+R.uniform(4,12)
legs=[(90,90),(180,0),(90,-90),(0,0)];leg=0
E={'jump':0,'t':0,'worst':0,'far':0};t0=None;buf=collections.deque();cmdt=-9;t_start=time.time();lastlog=0;fc=[];stage=0;askt=-9;vtrack=0
rejoff=0
while time.time()-t_start<float(os.environ.get('W','110')):
    x=m.recv_match(blocking=True,timeout=1)
    if x is None: continue
    k=x.get_type()
    if k=='COMMAND_ACK' and os.environ.get('V') and x.command in (22,400): print(round(simt,1),'ACK',x.command,x.result,'mode',mode,'armed',armed)
    if k=='STATUSTEXT' and os.environ.get('V'): print(round(simt,1),x.text)
    if k=='HEARTBEAT' and x.get_srcComponent()==1: armed=bool(x.base_mode&128);mode=x.custom_mode
    elif k=='ATTITUDE': att=x;simt=x.time_boot_ms*1e-3
    elif k=='LOCAL_POSITION_NED': loc=x
    elif k=='SIM_STATE' and att:
        lat=x.lat_int*1e-7 if hasattr(x,'lat_int') and x.lat_int else x.lat;lon=x.lon_int*1e-7 if hasattr(x,'lon_int') and x.lon_int else x.lon
        if home is None: home=(lat,lon,x.alt);m.mav.set_gps_global_origin_send(1,int(lat*1e7),int(lon*1e7),int(x.alt*1000))
        n=(lat-home[0])*111319.5;e=(lon-home[1])*111319.5*math.cos(math.radians(home[0]));up=x.alt-home[2]
        if last:
            de,dn=e-last[0],n-last[1];sc=1.03
            if t0 is not None:
                for a,b,s in ev:
                    if a<=simt-t0<b: sc=s
            blind=sc is None
            if blind: de*=1.0;dn*=1.0
            else: de*=sc;dn*=sc
            oe+=de;on+=dn
            if simt>=nexto:
                nexto=simt+0.1
                if not blind:
                    cy,sy=math.cos(att.yaw/2),math.sin(att.yaw/2)
                    buf.append((simt+0.05,on+R.gauss(0,.05),oe+R.gauss(0,.05),-up,[cy,0,0,sy]))
        last=(e,n)
        while buf and buf[0][0]<=simt:
            _,pn,pe,pd,q=buf.popleft()
            nan=float('nan');cov=[nan]*21
            vx=vy=0.0
            m.mav.odometry_send(int(simt*1e6),20,12,pn,pe,pd,q,0,0,0,0,0,0,cov,cov,0,3,80)
        # fly
        if simt-askt>1.0 and home and simt>8:
            askt=simt
            if stage==0:
                if not armed: m.mav.set_gps_global_origin_send(1,int(home[0]*1e7),int(home[1]*1e7),int(home[2]*1000))
                if mode!=4: m.set_mode(4)
                elif not armed: m.mav.command_long_send(1,1,400,0,1,0,0,0,0,0,0)
                else: m.mav.command_long_send(1,1,22,0,0,0,0,0,0,0,25);stage=1;ts=simt
            elif stage==1 and up<2 and simt-ts>3: stage=0
            elif stage==1 and up>22: stage=2;t0=simt
        if stage==2 and loc:
            g=legs[leg]
            if simt-cmdt>0.5: cmdt=simt;m.mav.set_position_target_local_ned_send(0,1,1,1,0xDF8,g[0],g[1],-25,0,0,0,0,0,0,0,0)
            off=math.hypot(loc.y-oe,loc.x-on);E['worst']=max(E['worst'],off);E['far']+=off>3;E['t']+=1
            sp=math.hypot(x.ve,x.vn);E['vmax']=max(E.get('vmax',0),sp)
            if math.hypot(loc.x-g[0],loc.y-g[1])<2.5 and off<50:
                leg+=1
                if leg==len(legs): break
            if mode==9: E['land']=1;break
            if simt-t0>260: break
ok=leg==len(legs)
m.close();time.sleep(0.5);ap.terminate();time.sleep(0.5)
print(f"{name:14s} seed {seed} {'home' if ok else 'NOT HOME (leg %d%s)'%(leg,', forced LAND' if E.get('land') else '')} {simt-(t0 or simt):4.0f} s; FC vs its odometry: worst {E['worst']:5.1f} m, over 3 m {100*E['far']/max(1,E['t']):3.0f} % of the time; top speed {E.get('vmax',0):.1f} m/s")
