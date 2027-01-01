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
    # FGMassBalance (negated_crossproduct_inertia=true) builds the
    # body matrix with entries -ixy, +ixz, -iyz. Config stores FRD entries.
    xy,xz,yz=p.get('cross',(0,0,0))
    spin = "".join(
        f'<moment name="shaft{axis}" frame="BODY"><direction>'
        f'<x>{int(axis=="x")}</x><y>{int(axis=="y")}</y><z>{int(axis=="z")}</z>'
        f'</direction></moment>' for axis in "xyz")
    feet=[]
    motors=[]
    if 'body_drag_arm_m' in p:
        # Optional airframe drag acts at the pressure centre relative to the CG.
        dx,dy,dz = p['body_drag_arm_m']
        for axis in 'xyz':
            motors.append(f'''<force name="body_drag_{axis}" frame="BODY">
            <location unit="M"><x>{-cx-dx}</x><y>{cy+dy}</y><z>{-cz-dz}</z></location>
            <direction><x>{int(axis=='x')}</x><y>{int(axis=='y')}</y><z>{int(axis=='z')}</z></direction></force>''')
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
    <ixy unit="KG*M2">{-xy}</ixy><ixz unit="KG*M2">{xz}</ixz><iyz unit="KG*M2">{-yz}</iyz>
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
    def __init__(self, name, fdm, physics=None, *, body_drag_arm_m=None):
        self.p=p=dict(PROFILES.get(name,dict(xy=(.1591,.1591),height=.15)))
        if body_drag_arm_m is not None:
            p['body_drag_arm_m'] = tuple(map(float, body_drag_arm_m))
        if physics:
            body=physics['body']
            p.update(mass=body['mass'], cg=body['cg'], inertia=body['inertia'][:3],
                     cross=body['inertia'][3:], motors=physics['motors'])
        else:
            x,y=p['xy']
            p['motors']=[dict(pos=(a*x,b*y,-p['hub']),ccw=i<2,
                              omega=p['max_w'],k=p['k'],arm=p['torque'],
                              rise=p['up'],fall=p['down'])
                         for i,(a,b) in enumerate(LAYOUT)]
        from rotor_dynamics import Rotors
        self.rotors = Rotors(p)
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

    def rotor_drag(self, fdm, density_ratio=1.):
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
                scale = -abs(self.speed[i])*lateral[j]*density_ratio
                fdm[f'external_reactions/drag{axis}{i}/magnitude'] = scale*self.p['drag']/4.44822161526
                roll[j] += scale*self.p['rolling']
        for axis,value in zip('xy',roll):
            fdm[f'external_reactions/rolling{axis}/magnitude-lbsft'] = value/1.355817948

    def advance_motors(self, u, dt):
        """Propagate shaft speeds for the interval with a held ESC command."""
        scale=self.battery.scale() if self.battery else 1.
        self.command=sum(u)/4
        for i,v in enumerate(u):
            p=self.p['motors'][i]
            target=max(0,min(1,v))*p['omega']*scale
            tau=p['rise'] if target>self.speed[i] else p['fall']
            delta = (target-self.speed[i])*(-math.expm1(-dt/tau))
            self.speed[i] += delta

    def motor_loads(self, dt, density_ratio=1.):
        """Compute loads at the current shaft speeds and account for battery use."""
        reaction=0.0
        watts=0.
        for i,p in enumerate(self.p['motors']):
            self.force[i]=p['k']*self.speed[i]**2*density_ratio
            watts+=self.force[i]*p['arm']*self.speed[i]
            reaction+=self.force[i]*p['arm']*(1 if p['ccw'] else -1)
        if self.battery:
            self.battery.step(watts,dt)
        return reaction

    def apply_loads(self, fdm, reaction, density_ratio=1.):
        for i, force in enumerate(self.force):
            fdm[f'external_reactions/motor{i}/magnitude']=force/4.44822161526
        if self.p.get('drag'):
            self.rotor_drag(fdm, density_ratio)
        fdm['external_reactions/reaction/magnitude-lbsft']=reaction/1.355817948

    def update(self,fdm,u,dt):
        old = self.speed.copy()
        self.advance_motors(u, dt)
        reaction = self.motor_loads(dt)
        if self.rotors.enabled and not fdm['forces/hold-down']:
            rates = [fdm[f'velocities/{c}-rad_sec'] for c in 'pqr']
            accel = [fdm[f'accelerations/{c}dot-rad_sec2'] for c in 'pqr']
            correction = self.rotors.correction(old, self.speed, dt, rates, accel)
            if max(map(abs, correction)) > 1e-12:
                # Refresh accelerations without advancing the JSBSim clock.
                keys = [f'external_reactions/shaft{c}/magnitude-lbsft' for c in 'xyz']
                for key, torque in zip(keys, correction):
                    fdm[key] = torque/1.355817948
                fdm.suspend_integration()
                try:
                    if not fdm.run():
                        raise RuntimeError("Rotor acceleration refresh failed")
                finally:
                    fdm.resume_integration()
                    for key in keys:
                        fdm[key] = 0.
        self.apply_loads(fdm, reaction)
