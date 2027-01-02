"""Read the archived Gazebo mission only. No simulation or control connections."""
import ast, csv, json, math, sys
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
from pyulog import ULog
trial=Path(sys.argv[1])
a=Path('reports/sitl-091/traces/fwqgc02')
cfg=json.loads((a/'powered.json').read_text())
log=(trial/'gazebo.log').read_text(errors='replace')
print('GZ_LOG',len(log),log[:650])
test=(trial/'test.log').read_text(errors='replace')
for line in test.splitlines():
    if line.startswith(('GZ_FIRST','Mission verified','SEQ ','FIRST_CONTACT','ROWS ','PX4_PARAMS')):
        print(line)
world=ET.parse(trial/'world.sdf')
plugin=world.find('.//model/plugin')
assert plugin.get('name')=='kestrel::Wing' and plugin.get('filename')=='libWing.so'
for name,value in cfg['powered'].items():
    assert math.isclose(float(plugin.findtext(name)),value),name
p=cfg['powered']
inertia=np.loadtxt(trial/'gazebo.inertia')
np.testing.assert_allclose(inertia,[p[k] for k in ('mass_kg','ixx','iyy','izz')]+[0.]*6,atol=1e-10)
print('MODEL_CHECK',len(p),inertia.tolist(),world.findtext('.//engine/filename'),plugin.get('name'))
def load(path):
    return np.genfromtxt(path,delimiter=',',names=True,invalid_raise=True)
f=load(trial/'trace.csv')
t=f['time_s']
assert len(t)==43929 and np.max(abs(np.diff(t)-.004))<1e-9
assert np.all(f['reply_us']==f['sensor_us']) and np.all(np.diff(f['sensor_us'])==4000)
assert f['seq'][-1]==7 and f['clearance_m'][-1]<=0 and np.min(f['clearance_m'][:-1])>0
assert np.all(np.isfinite(f.view(float)))
ulog=ULog(str(max(trial.rglob('*.ulg'),key=lambda f:f.stat().st_size)),message_name_filter_list=['vehicle_attitude_setpoint','vehicle_rates_setpoint','vehicle_angular_velocity','mission_result','vehicle_status'])
# Extract literal parameter assignments, excluding the one wing-span lookup.
param={}
for node in ast.walk(ast.parse(Path('python/fw_sitl.py').read_text())):
    if not isinstance(node,ast.Call):continue
    if not ('FW_TKO_AIRSPD' in [k.arg for k in node.keywords] or 'FW_LND_USETER' in [k.arg for k in node.keywords]):continue
    for k in node.keywords:
        param[k.arg]=p['span_m'] if k.arg=='FW_WING_SPAN' else ast.literal_eval(k.value)
mismatch={k:[v,ulog.initial_parameters.get(k)] for k,v in param.items() if abs(ulog.initial_parameters.get(k,-1e6)-v)>1e-5}
print('PARAM_CHECK',len(param),mismatch,ulog.msg_info_dict.get('ver_sw'),ulog.initial_parameters.get('SYS_AUTOSTART'),len(ulog.changed_parameters))
def rel(ts):
    return (float(ts)-float(f['sensor_us'][0]))/1e6
for stamp,key,value in ulog.changed_parameters:
    print('PX4_WRITE',round(rel(stamp),4),key,ulog.initial_parameters.get(key),'->',value)
def field(topic,key):
    ds=ulog.get_dataset(topic).data
    return np.interp(f['sensor_us'],ds['timestamp'],ds[key])
mr=ulog.get_dataset('mission_result').data
print('ULOG_MISSION',[(round(rel(stamp),4),int(seq)) for stamp,seq in zip(mr['timestamp'],mr['seq_current']) if 0<=rel(stamp)<=t[-1]][:35])
for seq in range(8):
    times=[rel(stamp) for stamp,index in zip(mr['timestamp'],mr['seq_current']) if seq==index]
    if times:print('MISSION_SWITCH',seq, min(times))
sp=load(trial/'setpoint.csv')
gyro=np.degrees(field('vehicle_angular_velocity','xyz[0]'))
i6,i7=[np.flatnonzero(f['seq']==seq)[0] for seq in (6,7)]
sat=(abs(sp['rollrate_sp'])>=69.9)&(f['seq']==6)
print('GYRO_COMPARE',float(np.max(abs(gyro[i6:i7]))),np.median(abs(gyro[sat])),np.max(abs(f['roll_deg'][i6:i7]-sp['roll_sp'][i6:i7])))
for time_s in [114.0,114.008,115.544,119.132,120.732,124.028,125.424]:
    q=round(time_s/.004)
    print('GZ_BANK',t[q],sp['roll_sp'][q],f['roll_deg'][q],sp['rollrate_sp'][q],gyro[q])
print('SOURCE_STAMP',f['sensor_us'][0])
def analyze():
    err=f['pos_n_m']+80
    east=f['pos_e_m']
    yaw=(f['yaw_deg']+270)%360-180
    i6=np.flatnonzero(f['seq']==6)[0]
    i7=np.flatnonzero(f['seq']==7)[0]
    zero=np.flatnonzero(np.signbit(err[1:])!=np.signbit(err[:-1]))+1
    hits=zero[(zero>=i6)&(zero<i7)&(east[zero]>900)&(f['vn_mps'][zero]>0)]
    k0=hits[0]
    zero=zero[zero>=k0]
    peaks=[i+abs(err[i:j]).argmax() for i,j in zip(zero,zero[1:])]
    seg=slice(i6,i7)
    sat=abs(sp['rollrate_sp'][seg])>=69.9
    def zeros(v):
        return [t[i] for i in np.flatnonzero(np.signbit(v[1:])!=np.signbit(v[:-1]))+1 if t[k0]<t[i]<t[k0]+24]
    metrics=dict(start6=t[i6],land=t[i7],first_cross=t[k0],contact=t[-1],
        peaks=[[t[i],err[i]] for i in peaks[:8]],final10_max=abs(err[t>=t[-1]-10]).max(),
        final10_yaw=abs(yaw[t>=t[-1]-10]).max(),land_error_max=abs(err[i7:]).max(),land_yaw_max=abs(yaw[i7:]).max(),
        beta_max=abs(f['beta_deg'][seg]).max(),p_max=abs(f['p_dps'][seg]).max(),
        ail_max=abs(f['ail'][seg]).max(),rud_max=abs(f['rud'][seg]).max(),
        rate_at_limit_s=float(sum(sat)*.004),p_at_limit_median=np.median(abs(f['p_dps'][seg][sat])),
        rollsp_zeros=zeros(sp['roll_sp']),roll_zeros=zeros(f['roll_deg']),
        yaw_capture=abs(yaw[k0+2500:k0+7501]).max(),contact_err=err[-1])
    print('AUDIT_METRICS',json.dumps(metrics))
    series=np.c_[t,east,err,yaw,f['roll_deg'],f['p_dps'],f['beta_deg'],f['ail']*100,sp['roll_sp'],sp['rollrate_sp']]
    ix=np.arange(k0-1500,len(t),25)
    for q in range(0,len(ix),32):
        print('CURVE',json.dumps(series[ix[q:q+32]].round(4).tolist(),separators=(',',':')))
analyze()
assert len(param)==36 and not mismatch

# An interrupted Gazebo stdout write need not contain its banner. Independently
# verify the C++ dynamics stream against the state samples received by the HIL.
ll=(trial/'gazebo.csv').read_text().splitlines()
print('GZ_RECORDS',len(ll),ll[0])
g=np.loadtxt(ll[1:-1],delimiter=',')
offset=round(1.8482049833/.004)
print('MATCH',len(g),'plugin rows, first and last time',g[0,0],g[-1,0])
assert 43000<len(g)<=len(f)-offset-1
sl=slice(offset+1,offset+1+len(g))
np.testing.assert_allclose(g[:,0],t[sl]-t[offset],atol=1e-9)
for j,name in [(9,'pos_n_m'),(10,'pos_e_m'),(2,'roll_deg'),(3,'pitch_deg'),(5,'p_dps')]:
    np.testing.assert_allclose(g[:,j],f[name][sl],atol=1e-8)
print('GZ_MATCH_OK',len(g))
