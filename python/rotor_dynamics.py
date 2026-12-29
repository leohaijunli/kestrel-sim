"""Rotating inertia relative to a locked-rotor FRD inertia tensor."""
import math


def solve(i, t):
    """Solve symmetric positive definite I * alpha = torque."""
    a, b, c, d, e, f = i
    x, y, z = t
    det = a*b*c + 2*d*e*f - a*f*f - b*e*e - c*d*d
    if det <= 0 or a <= 0 or a*b <= d*d:
        raise ValueError("Rotor inertia makes total inertia indefinite")
    return (((b*c-f*f)*x+(e*f-c*d)*y+(d*f-b*e)*z)/det,
            ((e*f-c*d)*x+(a*c-e*e)*y+(d*e-a*f)*z)/det,
            ((d*f-b*e)*x+(d*e-a*f)*y+(a*b-d*d)*z)/det)


class Rotors:
    def __init__(self, profile):
        self.phase = [0.] * 4
        self.shafts = []
        for m in profile['motors']:
            custom = m.get('prop_izz', 0.)
            stock = (not custom and 'rotor_izz' in profile and
                     all(m[k] == profile[v] for k, v in
                         [('k','k'), ('omega','max_w'), ('arm','torque')]))
            # Stock DART slowdown affects joint speed, not rotor mass.
            # Custom propellers are direct drive, transversely symmetric.
            inertia = profile['rotor_izz'] if stock else custom
            ratio = profile['slowdown'] if stock else 1.
            anisotropy = (2.6115851691700804e-5-3.8464910483993325e-7) if stock else 0.
            self.shafts.append(((-1 if m['ccw'] else 1)/ratio, inertia, anisotropy))
        self.enabled = any(s[1] for s in self.shafts)
        self.locked = (*profile['inertia'], *profile.get('cross', (0.,)*3))

    def correction(self, old, new, dt, rates, accel):
        # Euler equation at the beginning of the step. The JSBSim rigid
        # body already includes all locked inertia and its gyroscopic term.
        h = dh = u = v = du = dv = 0.
        for j, (scale, iz, diff) in enumerate(self.shafts):
            speed = old[j]*scale
            h += iz*speed
            dh += iz*scale*(new[j]-old[j])/dt
            if diff:
                angle = self.phase[j]
                sn, cs = math.sin(2*angle), math.cos(2*angle)
                u += .5*diff*(1-cs)
                v -= .5*diff*sn
                du += diff*sn*speed
                dv -= diff*cs*speed
                self.phase[j] = math.remainder(angle+new[j]*scale*dt, math.tau)
        p,q,r = rates
        # Delta I = [[u,v,0],[v,-u,0],[0,0,0]]. Include both
        # -omega x (Delta I * omega + H) and -dI/dt * omega.
        x,y = u*p+v*q, v*p-u*q
        tx = -q*h+r*y-du*p-dv*q
        ty = p*h-r*x-dv*p+du*q
        tz = q*x-p*y-dh
        a,b,c,d,e,f = self.locked
        ax,ay,_ = accel
        dx,dy,_ = solve((a+u,b-u,c,d+v,e,f),
                        (tx-u*ax-v*ay, ty-v*ax+u*ay, tz))
        return tx-u*(ax+dx)-v*(ay+dy), ty-v*(ax+dx)+u*(ay+dy), tz
