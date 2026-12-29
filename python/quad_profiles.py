"""JSBSim rigid-body profiles. X500 uses PX4-gazebo-models bb0b9cf.
IronMan650 is a provisional engineering estimate, not manufacturer data.
"""
import math
from pathlib import Path
from tempfile import TemporaryDirectory

# FR, rear left, front left, rear right, expressed in FRD coordinates.
LAYOUT = ((1, 1), (-1, -1), (1, -1), (-1, 1))
ROTOR = 0.016076923076923075
X_MASS = 2 + 4 * ROTOR
CG = 4 * ROTOR * .06 / X_MASS
PARALLEL = 2 * CG**2 + 4 * ROTOR * (.174**2 + (.06-CG)**2)
PROFILES = {
    'X500': dict(rotor_izz=2.649858234714004e-5, slowdown=10, mass=X_MASS, inertia=(.02166666666667+PARALLEL+4*3.8464910484e-7,
                 .02166666666667+PARALLEL+4*2.611585169e-5,
                 .04+4*(2*ROTOR*.174**2+2.649858235e-5)),
                 xy=(.174,.174), hub=.06-CG, height=.23+CG, max_w=1000,
                 k=8.54858e-6, torque=.016, up=.0125, down=.025, drag=8.06428e-5, rolling=1e-6),
    'IronMan650': dict(mass=2.6, inertia=(.057,.061,.106), xy=(.22564,.23391),
                       hub=.142, height=.15, max_w=850, k=1.9e-5,
                       torque=.019, up=.035, down=.06),
}

def xml(name, p):
    x,y=p['xy']
    i,j,k=p['inertia']
    # JSBSim structural axes are aft/right/up. Inertia is already in body FRD.
    cx,cy,cz=p.get('cg',(0,0,0))
    xy,xz,yz=p.get('cross',(0,0,0))
    spin = ""
    if "rotor_izz" in p:
        # JSBSim evaluates the motor-to-body reaction in lb ft. Signed
        # angular acceleration is opposite the relative FRD shaft spin.
        spin = f"""<property value="0">x500/shaft-alpha-rad-sec2</property>
        <moment name="shaft" frame="BODY">
          <direction><x>0</x><y>0</y><z>1</z></direction>
          <function><product><value>{p['rotor_izz']/p['slowdown']/1.355817948}</value>
            <property>x500/shaft-alpha-rad-sec2</property></product></function>
        </moment>"""
    feet=[]
    motors=[]
    for n,(a,b) in enumerate(LAYOUT):
        feet.append(f'''<contact type="STRUCTURE" name="foot{n}">
        <location unit="M"><x>{-a*x*.55}</x><y>{b*y*.55}</y><z>{-p['height']}</z></location>
        <static_friction>0.8</static_friction><dynamic_friction>0.5</dynamic_friction>
        <spring_coeff unit="N/M">3000</spring_coeff><damping_coeff unit="N/M/SEC">55</damping_coeff>
        </contact>''')
        mx,my,mz=p['motors'][n]['pos']
        motors.append(f'''<force name="motor{n}" frame="BODY">
        <location unit="M"><x>{-mx}</x><y>{my}</y><z>{-mz}</z></location>
        <direction><x>0</x><y>0</y><z>-1</z></direction></force>''')
        if p.get("drag"):
            for axis, direction in (("x","<x>1</x><y>0</y><z>0</z>"),
                                    ("y","<x>0</x><y>1</y><z>0</z>")):
                motors.append(f'<force name="drag{axis}{n}" frame="BODY">'
                              f'<location unit="M"><x>{-mx}</x><y>{my}</y><z>{-mz}</z></location>'
                              f'<direction>{direction}</direction></force>')
                if n == 0:
                    motors.append(f'<moment name="rolling{axis}" frame="BODY">'
                                  f'<direction>{direction}</direction></moment>')
    return f'''<fdm_config name="{name}" version="2.0" release="ALPHA">
    <metrics><wingarea unit="M2">0.04</wingarea><wingspan unit="M">{2*y}</wingspan>
    <chord unit="M">0.1</chord></metrics>
    <mass_balance negated_crossproduct_inertia="true"><emptywt unit="KG">{p['mass']}</emptywt>
    <location name="CG" unit="M"><x>{-cx}</x><y>{cy}</y><z>{-cz}</z></location>
    <ixy unit="KG*M2">{xy}</ixy><ixz unit="KG*M2">{xz}</ixz><iyz unit="KG*M2">{yz}</iyz>
    <ixx unit="KG*M2">{i}</ixx><iyy unit="KG*M2">{j}</iyy><izz unit="KG*M2">{k}</izz></mass_balance>
    <ground_reactions>{''.join(feet)}</ground_reactions>
    <external_reactions>{spin}{''.join(motors)}
    <moment name="reaction" frame="BODY"><direction><x>0</x><y>0</y><z>1</z></direction></moment>
    </external_reactions><aerodynamics/></fdm_config>'''

class Battery:
    """LiPo OCV curve and pack-level Thevenin resistance, integrated in sim time."""
    curve = [(0.,3.2),(.08,3.55),(.2,3.72),(.5,3.83),(.8,3.99),(1.,4.2)]

    def __init__(self, spec):
        self.spec = spec
        self.soc = spec['initial_soc']
        self.mah = self.wh = self.current = 0.
        self.voltage = self.ocv()

    def ocv(self):
        for (x,a),(y,b) in zip(self.curve,self.curve[1:]):
            if self.soc <= y:
                return (a + (b-a)*(self.soc-x)/(y-x))*self.spec['cells']
        return 4.2*self.spec['cells']

    def scale(self):
        return self.voltage/(3.7*self.spec['cells']) if self.soc > 0 else 0.

    def step(self, watts, dt):
        s = self.spec
        demand = watts/s['efficiency'] + s['aux_w']
        oc = self.ocv()
        r = s['resistance']
        # High-voltage root of P = I (Voc - I R). Limit to available power.
        self.voltage = (oc + math.sqrt(max(0.,oc*oc-4*r*demand)))/2
        self.current = (min(demand,oc*oc/(4*r)) if r else demand)/self.voltage
        if self.soc <= 0:
            self.voltage = self.current = 0.
        self.current = min(self.current,self.soc*s['capacity_ah']*3600/dt)
        self.mah += self.current*dt/3.6
        self.wh += self.current*self.voltage*dt/3600
        self.soc = max(0.,s['initial_soc']-self.mah/(1000*s['capacity_ah']))

    def record(self):
        return [self.voltage,self.current,self.soc,self.mah,self.wh]


class Quad:
    def __init__(self, name, fdm, physics=None):
        self.p=p=dict(PROFILES.get(name,dict(xy=(.1591,.1591),height=.15)))
        if physics:
            # Studio serializes a full motor list even for a payload-only edit.
            # Retain stock X500 shaft dynamics unless a different propulsion
            # kit is selected. Its rotor inertia is currently unspecified.
            if name == 'X500' and any(
                    m['k'] != p['k'] or m['omega'] != p['max_w'] or m['arm'] != p['torque']
                    for m in physics['motors']):
                p.pop('rotor_izz')
            body=physics['body']
            p.update(mass=body['mass'], cg=body['cg'], inertia=body['inertia'][:3],
                     cross=body['inertia'][3:], motors=physics['motors'])
        else:
            x,y=p['xy']
            p['motors']=[dict(pos=(a*x,b*y,-p['hub']),ccw=i<2,
                              omega=p['max_w'],k=p['k'],arm=p['torque'],
                              rise=p['up'],fall=p['down'])
                         for i,(a,b) in enumerate(LAYOUT)]
        power = (physics or {}).get('power') or {}
        self.battery = Battery(power) if power.get('enabled') else None
        self.contacts = ["contact/unit/compression-ft"] + [
            f"contact/unit[{i}]/compression-ft" for i in range(1, 4)
        ]
        self.speed=[0.0]*4
        self.force=[0.0]*4
        self.command=0.0
        with TemporaryDirectory() as root:
            path=Path(root)/name
            path.mkdir()
            (path/(name+'.xml')).write_text(xml(name,self.p),encoding='utf-8')
            fdm.set_aircraft_path(root)
            if not fdm.load_model(name):
                raise RuntimeError('Cannot load '+name)

    def rotor_drag(self, fdm):
        # Gazebo Sim 8.16 MulticopterMotorModel. Project each hub's air
        # velocity onto its rotor plane. JSBSim applies r cross F at the hub.
        u,v = (fdm[f'velocities/{key}-aero-fps']*.3048 for key in 'uv')
        p,q,r = (fdm[f'velocities/{key}-rad_sec'] for key in 'pqr')
        cg = self.p.get('cg',(0.,0.,0.))
        roll = [0.,0.]
        for i,motor in enumerate(self.p['motors']):
            x,y,z = (a-b for a,b in zip(motor['pos'],cg))
            lateral = (u+q*z-r*y, v+r*x-p*z)
            for j,axis in enumerate('xy'):
                scale = -abs(self.speed[i])*lateral[j]
                fdm[f'external_reactions/drag{axis}{i}/magnitude'] = scale*self.p['drag']/4.44822161526
                roll[j] += scale*self.p['rolling']
        for axis,value in zip('xy',roll):
            fdm[f'external_reactions/rolling{axis}/magnitude-lbsft'] = value/1.355817948

    def update(self,fdm,u,dt):
        # FRD: CCW rotors have negative spin. DART joints rotate at 1/10
        # of the reported motor speed. Exchange angular momentum with the
        # body this tick, separately from aerodynamic torque (previous rpm).
        signed_delta = 0.
        reaction=0.0
        watts=0.
        scale=self.battery.scale() if self.battery else 1.
        self.command=sum(u)/4
        for i,v in enumerate(u):
            p=self.p['motors'][i]
            target=max(0,min(1,v))*p['omega']*scale
            tau=p['rise'] if target>self.speed[i] else p['fall']
            delta = (target-self.speed[i])*(-math.expm1(-dt/tau))
            signed_delta += delta if p['ccw'] else -delta
            self.speed[i] += delta
            self.force[i]=p['k']*self.speed[i]**2
            watts+=self.force[i]*p['arm']*self.speed[i]
            reaction+=self.force[i]*p['arm']*(1 if p['ccw'] else -1)
        alpha = signed_delta / dt
        if 'rotor_izz' in self.p and abs(alpha) > 1e-7 and not fdm['forces/hold-down']:
            # JSBSim propagates with the last evaluated accelerations.
            # Refresh them without advancing time, retaining the previous
            # aerodynamic loads. The normal run below consumes the impulse.
            key = 'x500/shaft-alpha-rad-sec2'
            fdm[key] = alpha
            fdm.suspend_integration()
            try:
                if not fdm.run():
                    raise RuntimeError("X500 spin force refresh failed")
            finally:
                fdm.resume_integration()
                fdm[key] = 0.
        for i, force in enumerate(self.force):
            fdm[f'external_reactions/motor{i}/magnitude']=force/4.44822161526
        if self.p.get("drag"):
            self.rotor_drag(fdm)
        if self.battery:
            self.battery.step(watts,dt)
        fdm['external_reactions/reaction/magnitude-lbsft']=reaction/1.355817948
