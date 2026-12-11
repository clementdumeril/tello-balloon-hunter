"""A balloon hanging on a string (tetherball): Nix's pendulum model, used by the hunt to aim at a swinging balloon.

The equations are the ones of src/balloon_model/balloon_model.py (branch balloon_model, Nix): a spherical pendulum
of length L with quadratic air drag, integrated with RK4, the string kept at length L after every step, and the
impulse of a drone hitting the balloon. Here they are a class with its parameters (that file keeps them as module
constants and imports matplotlib) so that the hunt and the fake world can both use them.

    r: balloon centre relative to the anchor (m, map axes, z up), |r| = L;  v: its velocity (m/s)
    a = P F / m - (|v|^2 / L^2) r,   F = m g + drag,   drag = -1/2 rho Cd A |v| v,   P = I - r r^T / L^2

The anchor (where the string is tied) is given by hand (`tether_anchor`) or taken as the balloon at rest + L up.
"""
import numpy as np

from tello_driver.core.model import MASS


class Tether:
    def __init__(self, anchor, length=1.5, mass=0.020, radius=0.15, cd=0.47, rho=1.225, g=9.81):
        self.anchor = np.asarray(anchor, float)
        self.L, self.m, self.R, self.cd, self.rho, self.g = length, mass, radius, cd, rho, g
        self.A = np.pi * radius ** 2
        self.r = np.array([0.0, 0.0, -length])   # hanging straight down, at rest
        self.v = np.zeros(3)

    # ---------------------------------------------------------------- state in the map
    def position(self):
        return self.anchor + self.r

    def set_state(self, p, v):
        """Balloon centre p and velocity v in the map, projected onto the sphere of radius L (the string)."""
        r = np.asarray(p, float) - self.anchor
        n = np.linalg.norm(r)
        self.r = self.L * r / n if n > 1e-6 else np.array([0.0, 0.0, -self.L])
        self.v = np.asarray(v, float) - (np.dot(self.r, v) / self.L ** 2) * self.r

    # ---------------------------------------------------------------- Nix's dynamics
    def accel(self, r, v):
        F = self.m * np.array([0.0, 0.0, -self.g]) - 0.5 * self.rho * self.cd * self.A * np.linalg.norm(v) * v
        P = np.eye(3) - np.outer(r, r) / self.L ** 2
        return P @ F / self.m - (np.dot(v, v) / self.L ** 2) * r

    def step(self, dt):
        r, v = self.r, self.v
        k1r, k1v = v, self.accel(r, v)
        k2r, k2v = v + dt / 2 * k1v, self.accel(r + dt / 2 * k1r, v + dt / 2 * k1v)
        k3r, k3v = v + dt / 2 * k2v, self.accel(r + dt / 2 * k2r, v + dt / 2 * k2v)
        k4r, k4v = v + dt * k3v, self.accel(r + dt * k3r, v + dt * k3v)
        r = r + dt / 6 * (k1r + 2 * k2r + 2 * k3r + k4r)
        v = v + dt / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        r = self.L * r / np.linalg.norm(r)                 # string length kept at L
        self.r, self.v = r, v - (np.dot(r, v) / self.L ** 2) * r   # no velocity along the string

    def predict(self, p, v, horizon, dt=0.01):
        """Positions (map) every dt from now to `horizon` s, starting from centre p and velocity v: list of
        (t, position). The model's own state is not changed."""
        saved = self.r.copy(), self.v.copy()
        self.set_state(p, v)
        out, t = [(0.0, self.position())], 0.0
        while t < horizon - 1e-9:
            h = min(dt, horizon - t)
            self.step(h)
            t += h
            out.append((t, self.position()))
        self.r, self.v = saved
        return out

    def collide(self, drone_velocity, normal, drone_mass=MASS, restitution=0.5):
        """A drone (velocity in the map) hits the balloon along `normal` (unit, from the drone centre to the
        balloon centre): Nix's impulse, with the string constraint in the balloon's effective mass. True if the two
        were approaching (an impulse was applied)."""
        n = np.asarray(normal, float)
        n = n / np.linalg.norm(n)
        tangent = np.eye(3) - np.outer(self.r, self.r) / self.L ** 2
        approach = float(np.dot(self.v - np.asarray(drone_velocity, float), n))
        if approach >= 0:
            return False
        inv_mass = 1.0 / drone_mass + float(np.dot(n, tangent @ n)) / self.m
        impulse = -(1.0 + restitution) * approach / inv_mass * n
        self.set_state(self.position(), self.v + tangent @ impulse / self.m)
        return True


def fit_motion(samples, t_now, window=0.8):
    """Position and velocity at t_now from recent detections [(t, x, y, z)]: a parabola in time fitted to the last
    `window` s (a third of a swing: the curve of the swing fits, the noise averages out). None if the balloon was
    not seen enough (at least 6 detections over 0.4 s, the last one less than 0.4 s old)."""
    s = np.array([e for e in samples if t_now - e[0] < window])
    if len(s) < 6 or s[-1, 0] - s[0, 0] < 0.4 or t_now - s[-1, 0] > 0.4:
        return None
    t = s[:, 0] - t_now
    A = np.column_stack([np.ones_like(t), t, t * t])
    coef, *_ = np.linalg.lstsq(A, s[:, 1:], rcond=None)
    return coef[0], coef[1]


# ---------------------------------------------------------------- the real balloon, fitted to its detections
# Dec 7, 18:21 (30 cm air balloon, string 1.74 m): it swung back and forth in 4.1 s, not the 2.6 s of a pendulum of
# that length: an air balloon weighs little more than the air it displaces (the rubber only, ~10 g) but has to move
# that air too (its own air + the air around it), so gravity acts on it as ~4 m/s^2, not 9.81. And it is damped hard:
# each half swing ~0.8 of the previous one. Its height still follows the string's geometry (+6 cm at 45 cm out, as
# for L = 1.74 m). The external camera gives ~4.5 detections a second, 1 cm of noise.
G_AIR_BALLOON = 4.1     # m/s^2: effective gravity of an air-filled balloon on a string (measured Dec 7)
DAMPING = 0.12          # 1/s: the swing decays as exp(-DAMPING t) (measured Dec 7)


def swing_period(L, g=G_AIR_BALLOON):
    return 2 * np.pi * np.sqrt(L / g)


class SwingFit:
    """The balloon's swing around the point below the anchor, fitted to its last detections: a damped oscillation
    on each horizontal axis, x(t) = cx + exp(-k t) (a cos(w t) + b sin(w t)), t counted from t_now, the period and
    the damping known (learnt from the swing itself: learn_period), the centre known (the balloon at rest). Linear
    in (a, b): 4 unknowns from ~10 detections of the last 0.6 period, well conditioned even at 4.5 detections a
    second (the parabola of fit_motion needed 6 detections in 0.8 s: never with the real camera). Its height: the
    string's geometry. fit() is None if not seen enough, else the reason it does not fit (or "")."""

    def __init__(self, anchor, L, period, damping=DAMPING):
        self.anchor, self.L, self.T, self.k = np.asarray(anchor, float), float(L), float(period), float(damping)
        self.w = 2 * np.pi / self.T
        self.t0, self.coef, self.n, self.rms = None, None, 0, 9.0

    def basis(self, t):
        t = np.asarray(t, float)
        e = np.exp(-self.k * t)
        return np.column_stack([e * np.cos(self.w * t), e * np.sin(self.w * t)])

    def fit(self, samples, t_now, span=0.6, min_n=5, max_age=0.5):
        """Fit to the detections [(t, x, y, z)] of the last `span` periods. False if fewer than min_n of them over
        at least 0.3 period, or the last one older than max_age s."""
        W = span * self.T
        s = np.array([e for e in samples if t_now - W < e[0] <= t_now + 0.05], float).reshape(-1, 4)
        if len(s) < min_n or s[-1, 0] - s[0, 0] < 0.3 * self.T or t_now - s[-1, 0] > max_age:
            return False
        t = s[:, 0] - t_now
        d = s[:, 1:3] - self.anchor[:2]
        A = self.basis(t)
        keep = np.ones(len(s), bool)
        for _ in range(2):   # once more without the outliers (a detection elsewhere, a jump)
            coef, *_ = np.linalg.lstsq(A[keep], d[keep], rcond=None)
            res = np.linalg.norm(A @ coef - d, axis=1)
            new = res < max(0.06, 3.0 * float(np.median(res)))
            if new.sum() < min_n or (new == keep).all():
                break
            keep = new
        self.t0, self.coef, self.n = t_now, coef, int(keep.sum())
        self.rms = float(np.sqrt(np.mean(res[keep] ** 2)))
        return True

    def offset(self, tau):
        """Horizontal offset from the rest point tau s after t_now."""
        return (self.basis([tau]) @ self.coef)[0]

    def at(self, tau):
        """Balloon centre (map) tau s after t_now."""
        dx, dy = self.offset(tau)
        r2 = min(dx * dx + dy * dy, 0.8 * self.L ** 2)
        return np.array([self.anchor[0] + dx, self.anchor[1] + dy, self.anchor[2] - np.sqrt(self.L ** 2 - r2)])

    def velocity(self, tau=0.0, h=0.02):
        return (self.at(tau + h) - self.at(tau - h)) / (2 * h)

    def amplitude(self):
        """How far it swings out now (the largest offset of the current ellipse)."""
        th = np.linspace(0, 2 * np.pi, 36, endpoint=False)
        E = np.column_stack([np.cos(th), np.sin(th)]) @ self.coef
        return float(np.max(np.linalg.norm(E, axis=1)))


def learn_period(samples, t_now, anchor_xy, T_range=(2.0, 6.0), window=8.0, min_swing=0.15):
    """The period and damping of the swing from the last `window` s of detections, if it swings enough (> min_swing
    peak to peak) and was seen all along: (T, k, rms) of the best damped oscillation (centre free), else None."""
    s = np.array([e for e in samples if t_now - e[0] < window], float).reshape(-1, 4)
    if len(s) < 20 or s[-1, 0] - s[0, 0] < 0.8 * window or np.ptp(s[:, 1:3], axis=0).max() < min_swing:
        return None
    if np.max(np.diff(s[:, 0])) > 1.0:   # a hole in the detections
        return None
    t = s[:, 0] - t_now
    best = None
    for T in np.arange(T_range[0], T_range[1] + 1e-9, 0.05):
        w = 2 * np.pi / T
        for k in (0.0, 0.06, 0.12, 0.2, 0.3):
            e = np.exp(-k * t)
            A = np.column_stack([np.ones_like(t), e * np.cos(w * t), e * np.sin(w * t)])
            coef, *_ = np.linalg.lstsq(A, s[:, 1:3], rcond=None)
            r = float(np.sqrt(np.mean(np.sum((A @ coef - s[:, 1:3]) ** 2, axis=1))))
            if best is None or r < best[2]:
                best = (float(T), k, r)
    return best
