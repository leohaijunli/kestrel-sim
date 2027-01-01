"""Upload KestrelSim's box60 to a local PX4 SITL instance. Does not arm."""
import argparse
import json
import math
from pathlib import Path
import time

X500_ORIGIN = (473979711, 85461637)

def route(lat,lon):
    # Coordinates match src/autopilot/demo_mission.rs, relative to launch.
    points=[(22,0,0,0,0),(178,0,0,1,5)]
    for i in range(1,25):
        a=math.tau*i/24
        points.append((16,30*math.sin(a),30*(1-math.cos(a)),0,2))
    points.extend((16,n,e,0,2) for n,e in [(120,0),(120,-80),(0,-80),(0,0)])
    points.append((20,0,0,0,0))
    for i,(cmd,n,e,a,b) in enumerate(points):
        nav=cmd in (16,22)
        x=round((lat+math.degrees(n/6378137))*1e7) if nav else 0
        y=round((lon+math.degrees(e/6378137/math.cos(math.radians(lat))))*1e7) if nav else 0
        yield (1,1,i,6 if nav else 2,cmd,int(i==0),1,a,b,-1 if cmd==178 else 0,math.nan if nav else 0,x,y,60 if nav else 0)

if __name__=='__main__':
    from pymavlink import mavutil
    parser=argparse.ArgumentParser()
    parser.add_argument('--site',choices=['ironman','x500','saanich'],default='saanich',
                        help='x500 selects the historical Zurich benchmark only')
    parser.add_argument('--home-from', type=Path, help='Read home.lat_deg/lon_deg from a project JSON')
    args=parser.parse_args()
    if args.home_from:
        home_cfg=json.loads(args.home_from.read_text(encoding='utf-8-sig'))['home']
        ref=(round(home_cfg['lat_deg']*1e7), round(home_cfg['lon_deg']*1e7))
    else:
        ref=X500_ORIGIN if args.site=='x500' else (485561400,-1233819400)
    m=mavutil.mavlink_connection("udpin:127.0.0.1:14540",source_system=253,source_component=191)
    hb=m.recv_match(type='HEARTBEAT',condition='HEARTBEAT.autopilot == 12',blocking=True,timeout=12)
    if not hb or hb.get_srcSystem()!=1 or hb.autopilot!=12 or hb.base_mode&128:
        raise SystemExit('Expected disarmed PX4 SITL SYSID 1')
    home=m.recv_match(type='HOME_POSITION',blocking=True,timeout=12)
    if not home or home.get_srcSystem()!=1 or abs(home.latitude-ref[0])>200 or abs(home.longitude-ref[1])>200:
        raise SystemExit('Unexpected test origin')
    items=list(route(ref[0]/1e7,ref[1]/1e7))  # Freeze coordinates across noisy HOME samples.
    m.mav.mission_count_send(1,1,len(items))
    requested=set()
    end=time.monotonic()+30
    while time.monotonic()<end:
        msg=m.recv_match(type=['MISSION_REQUEST_INT','MISSION_ACK','MISSION_REQUEST'],blocking=True,timeout=3)
        if msg is None or (msg.get_srcSystem(), msg.get_srcComponent()) != (1, 1):continue
        if msg.get_type()=='MISSION_ACK':
            if msg.type or len(requested)!=len(items):raise SystemExit(str(msg))
            print('PX4 accepted',len(items),'items',home)
            break
        if not 0 <= msg.seq < len(items):raise SystemExit('Invalid mission request index')
        requested.add(msg.seq)
        m.mav.mission_item_int_send(*items[msg.seq])
    else:raise SystemExit('Upload timed out')
