import unittest, jsbsim, math
from jsbsim_bridge import Vehicle
from quad_profiles import PROFILES, Quad

class ProfileTest(unittest.TestCase):
    def test_rotor_drag_algebra(self):
        quad = object.__new__(Quad)
        quad.p = dict(PROFILES['X500'], motors=[dict(pos=(.2, .1, -.05))])
        quad.speed = [-500.]
        state = {'velocities/u-aero-fps': 2/.3048, 'velocities/v-aero-fps': -1/.3048,
                 'velocities/p-rad_sec': 2, 'velocities/q-rad_sec': 1, 'velocities/r-rad_sec': 3}
        quad.rotor_drag(state)
        for axis, v in [('x', 1.65), ('y', -.3)]:
            self.assertAlmostEqual(state[f'external_reactions/drag{axis}0/magnitude']*4.44822161526,
                                   -500*v*8.06428e-5)
            self.assertAlmostEqual(state[f'external_reactions/rolling{axis}/magnitude-lbsft']*1.355817948,
                                   -500*v*1e-6)

    def test_structure_contact(self):
        for model in PROFILES:
            with self.subTest(model=model):
                v = Vehicle(jsbsim, dict(model=model, alt_msl_m=.35), .004)
                self.assertEqual(v.record()[19], 0)
                for _ in range(300):
                    v.fdm.run()
                self.assertEqual(v.record()[19], 1)

    def test_project_motors(self):
        motors = [dict(pos=[.2,.15,0], ccw=True, omega=700., k=2e-5,
                       arm=.018, rise=.03, fall=.04) for _ in range(4)]
        body = dict(mass=2., cg=[0.,0.,0.], inertia=[.04,.04,.07,0.,0.,0.])
        for direction in (True,False):
            motors[0]['ccw'] = direction
            motors[1]['omega'] = 500.
            v = Vehicle(jsbsim,dict(model='X500',alt_msl_m=60,
                        physics=dict(body=body,motors=motors)),.004)
            for _ in range(20):
                v.apply_controls([1.,0.,0.,0.])
                v.fdm.run()
            rec = v.record()
            self.assertAlmostEqual(rec[20],2e-5*(700.*(1.-math.exp(-.08/.03)))**2)
            self.assertEqual(rec[11]>0, direction)
            self.assertLess(rec[9],0.)
            self.assertGreater(rec[10],0.)
            v.apply_controls([0.,1.,0.,0.])
            self.assertAlmostEqual(v.record()[21],2e-5*(500.*(1.-math.exp(-.004/.03)))**2)

    def test_pack(self):
        from quad_profiles import Battery
        spec = dict(cells=6,capacity_ah=8.,resistance=.024,initial_soc=1.,efficiency=.8,aux_w=8.)
        pack = Battery(spec)
        self.assertAlmostEqual(pack.voltage,25.2)
        pack.step(240.,1.)
        self.assertAlmostEqual(pack.current*pack.voltage,308.)
        self.assertAlmostEqual(pack.voltage,25.2-.024*pack.current)
        self.assertAlmostEqual(pack.wh,308./3600)
        self.assertAlmostEqual(pack.soc,1.-pack.mah/8000)
        v=pack.voltage
        pack.step(0.,1.)
        self.assertGreater(pack.voltage,v)
        pack.step(500.,1e6)
        self.assertEqual(pack.scale(),0.)
        self.assertAlmostEqual(pack.mah,8000.)

    def test_hover(self):
        for model,p in PROFILES.items():
            with self.subTest(model=model):
                v=Vehicle(jsbsim,dict(model=model,alt_msl_m=60),.004)
                self.assertAlmostEqual(v.get('inertia/mass-slugs')*14.59390294,p['mass'],places=4)
                hover=math.sqrt(p['mass']*9.81/(4*p['k']))/p['max_w']
                for _ in range(500):
                    v.apply_controls([hover]*4)
                    self.assertTrue(v.fdm.run())
                rec=v.record()
                print(model,hover,rec[2],rec[5],rec[20:24])
                self.assertLess(abs(rec[2]-60),2.)
                self.assertLess(abs(rec[5]),1.1)
                self.assertLess(abs(rec[6])+abs(rec[7]),.001)
                v.apply_controls([1,0,0,0])
                v.fdm.run()
                v.fdm.run()
                self.assertLess(v.record()[9],0)
                self.assertGreater(v.record()[10],0)
                self.assertGreater(v.record()[11],0)
                v.reset()
                self.assertEqual(v.record()[20:24],[0.]*4)

if __name__=='__main__':unittest.main()
