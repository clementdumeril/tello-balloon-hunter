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
