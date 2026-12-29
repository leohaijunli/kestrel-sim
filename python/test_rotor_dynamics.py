import unittest
from rotor_dynamics import Rotors, solve


class Momentum(unittest.TestCase):
    def test_direct_drive(self):
        m = dict(prop_izz=3e-5, ccw=True)
        r = Rotors(dict(inertia=[.02,.03,.04],motors=[m]))
        zero = (0.,)*3
        self.assertAlmostEqual(r.correction([0],[100],.004,zero,zero)[2], .75)
        x,y,z = r.correction([100],[100],.004,(2.,3.,4.),zero)
        self.assertAlmostEqual(x,.009)
        self.assertAlmostEqual(y,-.006)
        self.assertEqual(z,0.)
        self.assertAlmostEqual(2*x+3*y+4*z,0.)
        self.assertAlmostEqual(r.correction([100],[0],.004,zero,zero)[2],-.75)

    def test_rotating_inertia(self):
        from quad_profiles import PROFILES
        m = dict(ccw=True, omega=1000., arm=.016, k=8.54858e-6)
        r = Rotors(dict(PROFILES['X500'],motors=[m,dict(m,ccw=False)]))
        zero = (0.,)*3
        r.correction([0,0],[700,700],.004,zero,zero)
        x,y,z = r.correction([700,700],[700,700],.004,(1.,0.,0.),zero)
        self.assertLess(x,0.)
        self.assertAlmostEqual(y,0.)
        self.assertAlmostEqual(z,0.)
        self.assertAlmostEqual(r.phase[0],-.56)

    def test_invalid_inertia(self):
        with self.assertRaises(ValueError):
            solve((1,1,1,2,0,0),(0,1,1))
