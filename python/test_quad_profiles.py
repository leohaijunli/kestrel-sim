import unittest, jsbsim, math
from jsbsim_bridge import Vehicle
from quad_profiles import PROFILES

class ProfileTest(unittest.TestCase):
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
