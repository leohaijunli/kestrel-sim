"""JSBSim rigid-body profiles. X500 uses PX4-gazebo-models d754381.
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
    'X500': dict(mass=X_MASS, inertia=(.02166666666667+PARALLEL+4*3.8464910484e-7,
                 .02166666666667+PARALLEL+4*2.611585169e-5,
                 .04+4*(2*ROTOR*.174**2+2.649858235e-5)),
                 xy=(.174,.174), hub=.06-CG, height=.23+CG, max_w=1000,
                 k=8.54858e-6, torque=.016, up=.0125, down=.025),
    'IronMan650': dict(mass=2.6, inertia=(.057,.061,.106), xy=(.22564,.23391),
                       hub=.142, height=.15, max_w=850, k=1.9e-5,
                       torque=.019, up=.035, down=.06),
}

def xml(name, p):
    x,y=p['xy']
    i,j,k=p['inertia']
    feet=[]
    motors=[]
    for n,(a,b) in enumerate(LAYOUT):
        feet.append(f'''<contact type="STRUCTURE" name="foot{n}">
        <location unit="M"><x>{-a*x*.55}</x><y>{b*y*.55}</y><z>{-p['height']}</z></location>
        <static_friction>0.8</static_friction><dynamic_friction>0.5</dynamic_friction>
        <spring_coeff unit="N/M">3000</spring_coeff><damping_coeff unit="N/M/SEC">55</damping_coeff>
        </contact>''')
        motors.append(f'''<force name="motor{n}" frame="BODY">
        <location unit="M"><x>{-a*x}</x><y>{b*y}</y><z>{p['hub']}</z></location>
        <direction><x>0</x><y>0</y><z>-1</z></direction></force>''')
    return f'''<fdm_config name="{name}" version="2.0" release="ALPHA">
    <metrics><wingarea unit="M2">0.04</wingarea><wingspan unit="M">{2*y}</wingspan>
    <chord unit="M">0.1</chord></metrics>
    <mass_balance><emptywt unit="KG">{p['mass']}</emptywt>
    <location name="CG" unit="M"><x>0</x><y>0</y><z>0</z></location>
    <ixx unit="KG*M2">{i}</ixx><iyy unit="KG*M2">{j}</iyy><izz unit="KG*M2">{k}</izz></mass_balance>
    <ground_reactions>{''.join(feet)}</ground_reactions>
    <external_reactions>{''.join(motors)}
    <moment name="reaction" frame="BODY"><direction><x>0</x><y>0</y><z>1</z></direction></moment>
    </external_reactions><aerodynamics/></fdm_config>'''

class Quad:
    def __init__(self, name, fdm):
        self.p=PROFILES[name]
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

    def update(self,fdm,u,dt):
        p=self.p
        self.command=sum(u)/4
        for i,v in enumerate(u):
            target=max(0,min(1,v))*p['max_w']
            tau=p['up'] if target>self.speed[i] else p['down']
            self.speed[i]+=(target-self.speed[i])*(-math.expm1(-dt/tau))
            self.force[i]=p['k']*self.speed[i]**2
            fdm[f'external_reactions/motor{i}/magnitude']=self.force[i]/4.44822161526
        f=self.force
        fdm['external_reactions/reaction/magnitude-lbsft']=(f[0]+f[1]-f[2]-f[3])*p['torque']/1.355817948
