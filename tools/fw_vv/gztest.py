"""Single SITL return to the Saanich strip, through first contact. Run only on an isolated runner."""
import csv, json, math, os, re, select, signal, subprocess, sys, tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(ROOT / 'python')]
import run as vv
import powered
from rail import Rail
from fw_sitl import Link, qgc_plan
A = ROOT/'reports/sitl-091/traces/fwqgc02'
cfg = json.loads((A/'powered.json').read_text())
assert cfg == vv.CFG and qgc_plan(cfg) == json.loads((A/'Kestrel-E.plan').read_text())
P, dt = cfg['powered'], cfg['dt']
assert not any(cfg['wind_ned_mps']) and dt == .004
rail = Rail(**cfg['rail'])
exit_s, motion = rail.solve(P['mass_kg'])
cut = round(exit_s / dt)
dist, release, _ = motion(exit_s)
a = math.radians(rail.elevation_deg)
c,h = math.cos(a),math.sin(a)
z0 = rail.cg_height_m + dist*h
points = ET.fromstring('<all>'+powered.belly_contacts(P['span_m'])+'</all>')
skids = [tuple(float(loc.findtext(k)) for k in 'xyz') for loc in points.iter('location')]
assert len(skids)==7

def clearance(state):
    # Structural (aft,right,up) relative to CG to downward NED.
    r,p = map(math.radians,state[6:8])
    return -state[2]-max(x*math.sin(p)+math.cos(p)*(y*math.sin(r)-z*math.cos(r))
                          for x,y,z in skids)

def world(out):
    # As in the existing open-loop V&V fixture, read just the standard air density at 60 m.
    with tempfile.TemporaryDirectory() as src:
        f=powered.aircraft(src,P)
        vv.initialize(f,0,dt)
        rho=f['atmosphere/rho-slugs_ft3']*515.3788
        del f
    s=vv.world(dt,rho,a,[0.]*4).replace('open_loop','closed_loop')
    s=re.sub(r'<pose>[^<]+</pose>',f'<pose>0 {-dist*c} {z0} 0 {-a} {-math.pi/2}</pose>',s,count=1)
    s=s.replace('<alpha>',f'<release_mps>{release}</release_mps><release_agl>{z0}</release_agl><alpha>')
    (out/'world.sdf').write_text(s)
    print('MODEL',P,'exit',exit_s,'release',release,'rail boundary rounding [s]',cut*dt-exit_s,'rho60',rho)

def fly(out,build):
    world(out)
    os.environ['KESTREL_WING_TRACE']=str(out/'wing_hil.csv')
    env=dict(os.environ,GZ_SIM_SYSTEM_PLUGIN_PATH=str(out),GZ_IP='127.0.0.1',GZ_PARTITION=f'wing_{os.getpid()}')
    env.pop('GZ_SIM_SERVER_CONFIG_PATH',None)
    for name in ('commands.fifo','states.fifo'):
        os.mkfifo(out/name)
    with (out/'gazebo.log').open('w') as log, (out/'trace.csv').open('w') as stream, \
            os.fdopen(os.open(out/'commands.fifo',os.O_RDWR),'w') as cmd, \
            os.fdopen(os.open(out/'states.fifo',os.O_RDWR),'r') as src:
        proc=subprocess.Popen(['gz','sim','-s','-r','-v','4','--iterations','63000','world.sdf'],
                    cwd=out,env=env,start_new_session=True,stdout=log,stderr=subprocess.STDOUT)
        writer=csv.writer(stream)
        writer.writerow('time_s pos_n_m pos_e_m pos_d_m vn_mps ve_mps vd_mps roll_deg pitch_deg yaw_deg p_dps q_dps r_dps beta_deg clearance_m seq sensor_us reply_us throttle ail ele rud'.split())
        link=None
        last_seq=-1
        try:
            link=Link(cfg,out,build,1.,route='landing',qgc=False)
            for k in range(60001):
                t=k*dt
                if k<=cut:
                    s,v,accel=motion(t if k<cut else exit_s)
                    state=[0,c*s,-rail.cg_height_m-h*s,0,c*v,-h*v,0,rail.elevation_deg,90]
                    rates=[0.]*3
                    beta=0
                    imu=None
                else:
                    j=k-cut
                    print(j,*link.commands,file=cmd,flush=True)
                    if not select.select([src],[],[],50 if j==1 else 8)[0]:
                        raise TimeoutError(f'Gazebo step {j}, exit={proc.poll()}')
                    line=list(map(float,src.readline().split()))
                    assert len(line)==16 and line[0]==j and all(map(math.isfinite,line)),line
                    state=line[1:7]+list(map(math.degrees,line[7:10]))
                    state[8]%=360
                    rates=line[10:13]
                    beta=math.degrees(math.atan2(line[14],math.hypot(line[13],line[15])))
                    imu={'velocities/'+axis+'-rad_sec':v for axis,v in zip('pqr',rates)}
                    accel=0.
                    if j==1:
                        print('GZ_FIRST',line)
                        np.testing.assert_allclose(np.loadtxt(out/'gazebo.inertia'),
                            [P['mass_kg'],P['ixx'],P['iyy'],P['izz']]+[0.]*6,atol=1e-10)
                        assert abs(state[4]-release*c)<.5 and abs(state[5]+release*h)<.5,state
                gap=clearance(state)
                link.tick(state,accel,imu)
                stamp=1000000+(link.k-1)*4000
                writer.writerow([t,*state,*map(math.degrees,rates),beta,gap,link.seq,stamp,link.reply,*link.commands])
                print(t,stamp,link.reply,link.seq,*link.commands,sep=',',file=link.control)
                if link.seq!=last_seq:
                    print('SEQ',link.seq,t,state,flush=True)
                    last_seq=link.seq
                if gap<=0:
                    print('FIRST_CONTACT',t,link.seq,state,gap)
                    break
            else:
                raise RuntimeError('240 s flight budget reached')
        finally:
            try:
                if link: link.close()
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid,signal.SIGTERM)
                    try: proc.wait(4)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL)
                        proc.wait()
                for name in ('commands.fifo','states.fifo'):
                    (out/name).unlink(missing_ok=True)

def summarize(out):
    f=np.genfromtxt(out/'trace.csv',delimiter=',',names=True)
    t=f['time_s']
    print('ROWS',len(t),'HIL_MISMATCH',np.count_nonzero(f['sensor_us']!=f['reply_us']))
    log=(out/'gazebo.log').read_text(errors='replace')
    print('DART CHECK',[l[:275] for l in log.splitlines() if 'dartsim' in l.lower() or 'kestrel::Wing' in l][-8:])
    n=f['pos_n_m']+80
    e=f['pos_e_m']
    yaw=(f['yaw_deg']+270)%360-180
    i6=np.flatnonzero(f['seq']==6)[0]
    i7=np.flatnonzero(f['seq']==7)[0]
    k0=np.flatnonzero((n[1:]>=0)&(n[:-1]<0)&(e[1:]>900)&(f['vn_mps'][1:]>0))[-1]+1
    cross=np.where(np.signbit(n[1:])!=np.signbit(n[:-1]))[0]+1
    cross=cross[cross>=k0]
    peaks=[i+abs(n[i:j]).argmax() for i,j in zip(cross,cross[1:])]
    metrics=dict(start6=t[i6],land=t[i7],first_cross=t[k0],contact=t[-1],
        peaks=[[t[i],n[i]] for i in peaks[:8]],final10_max=abs(n[t>=t[-1]-10]).max(),
        land_error_max=abs(n[i7:]).max(),land_yaw_max=abs(yaw[i7:]).max(),
        beta_max=abs(f['beta_deg'][i6:i7]).max(),p_max=abs(f['p_dps'][i6:i7]).max(),
        ail_max=abs(f['ail'][i6:i7]).max(),rud_max=abs(f['rud'][i6:i7]).max())
    print('RETURN_METRICS',json.dumps(metrics))
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2))
    # Independently accessible, downsampled telemetry in Actions log.
    series=np.c_[t,e,n,yaw,f['roll_deg'],f['p_dps'],f['beta_deg'],f['ail']*100]
    ix=np.arange(max(0,k0-1500),min(len(t),k0+17000),50)
    for batch in range(0,len(ix),35):
        print('CURVE',json.dumps(series[ix[batch:batch+35]].round(3).tolist(),separators=(',',':')))
    try:
        from pyulog import ULog
        ul=ULog(str(max(out.rglob('*.ulg'),key=lambda p:p.stat().st_size)),
             message_name_filter_list=['vehicle_rates_setpoint','vehicle_attitude_setpoint'])
        def at(topic,key):
            d=ul.get_dataset('vehicle_'+topic+'_setpoint').data
            return np.interp(f['sensor_us'],d['timestamp'],d[key])
        rr=np.degrees(at('rates','roll'))
        w,x,y,z=[at('attitude',f'q_d[{i}]') for i in range(4)]
        bank=np.degrees(np.arctan2(2*(w*x+y*z),1-2*(x*x+y*y)))
        print('ULOG_RATE',abs(rr[i6:i7]).max(),'LIMIT_SECONDS',dt*int(sum(abs(rr[i6:i7])>=69.9)))
        for v in [bank,f['roll_deg']]:
            print('BANK_ZERO',t[np.where(np.signbit(v[1:])!=np.signbit(v[:-1]))[0][(t[np.where(np.signbit(v[1:])!=np.signbit(v[:-1]))[0]]>=t[k0])][:5]])
        print('PX4_PARAMS',{k:ul.initial_parameters.get(k) for k in ['FW_RR_P','FW_RR_FF','FW_RR_I','NPFG_PERIOD','FW_R_RMAX','FW_AIRSPD_TRIM','FW_WING_SPAN']})
        np.savetxt(out/'setpoint.csv',np.c_[t,rr,bank],delimiter=',',header='t,rollrate_sp,roll_sp',comments='')
    except Exception as err:
        print('ULog supplemental analysis:',repr(err))
    assert 'dartsim' in log.lower() and 'kestrel::Wing' in log
    assert f['seq'][-1]==7 and f['clearance_m'][-1]<=0 and (f['sensor_us']==f['reply_us']).all()

if __name__=='__main__':
    out=Path(sys.argv[1]).resolve()
    fly(out,Path(sys.argv[2]).resolve())
    summarize(out)
