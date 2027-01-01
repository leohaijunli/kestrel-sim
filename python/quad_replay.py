"""Offline JSBSim evaluation of built-in quads. SI, NED and body FRD.

The regular HIL bridge retains its own step ordering. Here a row at t uses
the state and shaft speeds at t, and the command held over [t, t + dt).
"""
import math

import numpy as np

from jsbsim_bridge import Vehicle, FT_TO_M, LBF_TO_N, PSF_TO_PA

EARTH_RADIUS = 6378137.0  # GeoHome convention in crates/config/src/math.rs
EARTH_RATE = 7.292115e-5  # JSBSim FGInertial, rad/s
SLUG_TO_KG = 14.59390294
LBFT_TO_NM = LBF_TO_N * FT_TO_M


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return np.array([y*w - z*v, z*u - x*w, x*v - y*u])


def refresh(fdm):
    """Refresh loads and derivatives at the same state, with no propagation."""
    fdm.suspend_integration()
    try:
        if not fdm.run():
            raise RuntimeError('JSBSim derivative calculation failed')
    finally:
        fdm.resume_integration()


class ReplayQuad:
    def __init__(self, model, origin, initial, command, cda, arm, scale_rotors):
        import jsbsim

        self.lat, self.lon, self.alt = origin
        self.north_scale = EARTH_RADIUS * math.pi / 180
        self.east_scale = self.north_scale * max(abs(math.cos(math.radians(self.lat))), 1e-6)
        self.dt = model['dt']
        self.cda = np.asarray(cda)
        self.arm = np.asarray(arm)
        self.scale_rotors = scale_rotors
        lat, lon, alt = self.geo(initial)
        # Airborne analysis has no terrain survey. Keep the JSBSim contact plane
        # clear of the aircraft; never clamp a measured EKF altitude to Home.
        spec = dict(model=model['model'], physics=model.get('physics'),
                    weather=model['weather'], lat_deg=lat, lon_deg=lon, alt_msl_m=alt,
                    terrain_elev_m=alt-10000, body_drag_arm_m=arm)
        self.vehicle = Vehicle(jsbsim, spec, self.dt)
        self.f = self.vehicle.fdm
        self.quad = self.vehicle.quad
        self.mass_slugs = self.f['inertia/mass-slugs']
        scale = self.quad.battery.scale() if self.quad.battery else 1.
        self.quad.speed = [float(u*m['omega']*scale) for u, m in zip(command, self.quad.p['motors'])]
        self.initial_speed = self.quad.speed.copy()

    def geo(self, state):
        return (self.lat + state[0]/self.north_scale,
                self.lon + state[1]/self.east_scale, self.alt - state[2])

    def set_state(self, state):
        # Keep motor, phase, battery and weather histories across kinematic resets.
        f = self.f
        lat, lon, alt = self.geo(state)
        f['ic/lat-geod-deg'] = lat
        f['ic/long-gc-deg'] = lon
        f['ic/h-sl-ft'] = alt / FT_TO_M
        for key, value in zip(('phi', 'theta', 'psi-true'), state[6:9]):
            f[f'ic/{key}-deg'] = value
        for key, value in zip('ned', state[3:6]):
            f[f'ic/v{key}-fps'] = value / FT_TO_M
        for key, value in zip('pqr', state[9:12]):
            f[f'ic/{key}-rad_sec'] = value
        if not f.run_ic():
            raise RuntimeError('JSBSim state reset failed')

    def state(self):
        r = self.vehicle.record()
        return [(r[0]-self.lat)*self.north_scale,
                math.remainder(r[1]-self.lon, 360)*self.east_scale, self.alt-r[2],
                *r[3:6], *map(math.degrees, r[6:9]), *r[9:12]]

    def gravity(self, ned_to_body):
        # FGAccelerations reports gravitational attraction separately from
        # centrifugal acceleration. Combine them for local apparent gravity.
        f = self.f
        grav = np.array([f[f'forces/fb{a}-weight-lbs'] for a in 'xyz']) * FT_TO_M/self.mass_slugs
        xy = np.array([f['position/ecef-x-ft'], f['position/ecef-y-ft'], 0.]) * FT_TO_M
        ecef_to_body = np.asarray(f.get_propagate().get_Tec2b())
        return ned_to_body.T @ (grav + EARTH_RATE**2 * (ecef_to_body @ xy))

    def evaluate(self, command, wind, rho_input=None):
        """Apply all loads once, return instantaneous observables and advance the ESCs."""
        f, q = self.f, self.quad
        self.vehicle.apply_wind(wind)
        for a in 'xyz':
            f[f'external_reactions/shaft{a}/magnitude-lbsft'] = 0.
        refresh(f)  # JSBSim updates u/v/w-aero after setting this tick's wind
        wind = [f[f'atmosphere/total-wind-{a}-fps'] * FT_TO_M for a in ('north', 'east', 'down')]
        air = np.array([f[f'velocities/{a}-aero-fps'] * FT_TO_M for a in 'uvw'])
        rates = [f[f'velocities/{a}-rad_sec'] for a in 'pqr']
        rho_model = f['atmosphere/rho-slugs_ft3'] * SLUG_TO_KG / FT_TO_M**3
        rho = rho_model if rho_input is None else rho_input
        ratio = rho/1.225 if self.scale_rotors else 1.
        v_cp = air + cross(rates, self.arm)
        body = -.5 * rho * self.cda * v_cp * abs(v_cp)
        for a, value in zip('xyz', body):
            f[f'external_reactions/body_drag_{a}/magnitude'] = value/LBF_TO_N

        # Use the actual shaft speed at t for thrust and hub drag. The change
        # over the next interval determines the reaction from shaft inertia.
        speed = q.speed.copy()
        reaction = q.motor_loads(self.dt, ratio)
        q.apply_loads(f, reaction, ratio)
        q.advance_motors(command, self.dt)
        refresh(f)

        def angular_accel():
            return [f[f'accelerations/{a}dot-rad_sec2'] for a in 'pqr']

        shaft = np.zeros(3)
        if q.rotors.enabled:
            shaft = np.asarray(q.rotors.correction(speed, q.speed, self.dt, rates, angular_accel()))
            for a, value in zip('xyz', shaft):
                f[f'external_reactions/shaft{a}/magnitude-lbsft'] = value/LBFT_TO_NM
            refresh(f)

        # Read the applied external wrench, including the hub lever arms and
        # rolling moments. The separation below never writes loads back to JSBSim.
        force = np.array([f[f'forces/fb{a}-external-lbs'] for a in 'xyz']) * LBF_TO_N
        torque = np.array([f[f'moments/{a}-external-lbsft'] for a in 'lmn']) * LBFT_TO_NM
        thrust = np.array([0., 0., -sum(q.force)])
        motor_moment = np.array([0., 0., reaction])
        cg = q.p.get('cg', (0., 0., 0.))
        for motor, t in zip(q.p['motors'], q.force):
            motor_moment[0] -= (motor['pos'][1] - cg[1]) * t
            motor_moment[1] += (motor['pos'][0] - cg[0]) * t
        body_moment = cross(self.arm, body)
        aero_force = force - thrust
        aero_moment = torque - shaft - motor_moment

        # The accelerometer measures specific force at the CG. JSBSim already
        # includes gravity and Earth rotation in the velocity derivatives.
        rotation = np.asarray(f.get_propagate().get_Tl2b())
        uvw = [f[f'velocities/{a}-fps'] * FT_TO_M for a in 'uvw']
        uvw_dot = [f[f'accelerations/{a}dot-ft_sec2'] * FT_TO_M for a in 'uvw']
        acceleration = rotation.T @ (uvw_dot + cross(rates, uvw))
        gravity = self.gravity(rotation)
        return dict(wind=wind, air=air, airspeed=math.sqrt(air @ air),
                    latitude=f['position/lat-geod-deg'], longitude=f['position/long-gc-deg'],
                    altitude=f['position/h-sl-meters'], pressure=f['atmosphere/P-psf']*PSF_TO_PA,
                    temperature=f['atmosphere/T-R']/1.8 - 273.15, rh=f['atmosphere/RH'],
                    density=rho_model, rho_used=rho, dynamic_pressure=.5*rho*(air @ air),
                    gravity=gravity, weight=gravity*self.mass_slugs*SLUG_TO_KG,
                    shaft_speed=speed, thrust=q.force.copy(), motor_moment=motor_moment,
                    body_drag=body, body_moment=body_moment,
                    rotor_drag=aero_force-body, rotor_moment=aero_moment-body_moment,
                    aero_force=aero_force, aero_moment=aero_moment, shaft_moment=shaft,
                    force=force, torque=torque, specific=force/(self.mass_slugs*SLUG_TO_KG),
                    acceleration=acceleration, angular=angular_accel())

    def propagate(self, reset):
        # Seed the multistep integrator with the current loads after every
        # kinematic reset. Otherwise its first step still uses the old forces.
        if reset and not self.f.run_ic():
            raise RuntimeError('JSBSim integrator initialization failed')
        if not self.f.run():
            raise RuntimeError('JSBSim integration failed')
        if self.f['position/h-agl-ft'] < 10:
            raise ValueError('开环轨迹已偏离空中模型范围，请缩短航段或选分段回放')
