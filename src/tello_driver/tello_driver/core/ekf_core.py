"""Drone state EKF (pure numpy, no ROS: also used offline to replay recorded flights).

State  s = [x, y, z, vx, vy, vz, yaw, b, dx, dy]   (map frame; b = IMU yaw offset: yaw_imu = yaw + b;
                                                    dx, dy = drift velocity: the Tello moves with a zero command)
Input  u = [ux, uy, uz, wz]                   body-frame velocity command really sent to the Tello (m/s, rad/s)

Model, identified on the real drone (Nov 11): each velocity follows the command with a first-order lag and a
pure delay,  tau dv/dt = K R(yaw) u(t - L_u) + d - v,  position = integral of v,  yaw rate = K_w wz(t - L_u).
The drift d (its optical-flow hold does not work here: 5-10 cm/s with zero command, Nov 11) is a slowly varying
velocity learnt while the markers are in view, and kept when they are not.
The total delay command -> ArUco pose was ~0.5 s: L_u for the drone, L_v for the video + detection.

Measurements
  ArUco pose  [x, y, z, yaw]  taken L_v seconds ago: the filter goes back in time (stored states), applies the
              update there, and re-propagates to now with the stored inputs. Chi-square gate.
  ToF height  z  (the floor steps of furniture are taken out first, FloorSteps; then a gate)
  IMU heading yaw + b  (keeps the heading when the markers are out of view)

Without markers the position is predicted from the commands (dead reckoning): its covariance grows with the
real drift of the Tello (~5-10 cm/s, optical-flow hold not working), so the users know when to stop trusting it.
"""
import math
from collections import deque

import numpy as np

NX = 10
IX, IY, IZ, IVX, IVY, IVZ, IYAW, IB, IDX, IDY = range(NX)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class FloorSteps:
    """The distance sensor measures down to whatever is below: over the bed it reads ~0.85 m less. Dec 4 (the hunt
    that hit 3 balloons): flying over the edge of the bed, the reading fell 1.75 -> 0.90 m in 0.4 s, in steps of
    13-20 cm, each one small enough to pass the height gate: the EKF believed the drone sank 23 cm, its pose jumped
    25 cm and the drone flew 0.4 m too far towards the 46 wall. A change between two readings that the drone's own
    vertical speed (telemetry vgz) does not explain is the FLOOR changing (bed, table, chair): it goes into an
    offset, and reading + offset stays the height above the floor. The offset is dropped when the raw reading
    agrees with the estimated height again (back above the floor)."""

    def __init__(self, step=0.05, agree=0.06):
        self.step, self.agree = step, agree
        self.prev = None          # (t, reading)
        self.offset = 0.0         # m: floor height under the drone (+0.85 over the bed)
        self.n_steps = 0

    def reset(self):
        self.prev, self.offset = None, 0.0

    def __call__(self, t, tof_m, vz, z_est):
        """Height above the floor from the reading tof_m (m) at time t; vz: the drone's vertical speed (m/s, up),
        z_est: the EKF height."""
        if self.prev is not None and 0.0 < t - self.prev[0] < 0.5:
            r = (tof_m - self.prev[1]) - vz * (t - self.prev[0])
            if abs(r) > self.step:
                self.offset -= r
                self.n_steps += 1
        self.prev = (t, tof_m)
        if self.offset and abs(tof_m - z_est) < self.agree:
            self.offset = 0.0
        return tof_m + self.offset


class DroneEKF:
    # defaults: identification flight of Nov 11 (tau 0.55 s, total delay 0.5 s = 0.30 command + 0.20 video).
    # tau 0.40 fitted the near-hover replays better but made the estimate run ~0.25 s AHEAD of the drone at speed.
    def __init__(self, K_xy=1.15, tau_xy=0.55, K_z=0.9, tau_z=0.45, K_w=1.0, L_u=0.30, L_v=0.20, z_dead=0.0,
                 accel_noise=0.6, yaw_rate_noise=0.15, drift_noise=0.01, history_s=1.5, K_x=None, K_y=None):
        self.K_xy, self.tau_xy, self.K_z, self.tau_z, self.K_w = K_xy, tau_xy, K_z, tau_z, K_w
        self.z_dead = z_dead
        # per body axis gains (forward x and left y: model.py, re-identified Dec 7); K_xy if not given
        self.K_x = K_xy if K_x is None else K_x
        self.K_y = K_xy if K_y is None else K_y
        self.L_u, self.L_v = L_u, L_v #L_u = models the command delay, L_v = models the video + detection delay (total delay = 0.5 s) - NG
        # noise values identified from the Nov 11 flight; to re-identify on a newer flight - NG
        self.qa, self.qw, self.qd = accel_noise, yaw_rate_noise, drift_noise
        self.s = np.zeros(NX) #state vector: x, y, z, vx, vy, vz, yaw, b, dx, dy - NG
        self.P = np.diag([1e3] * 3 + [1.0] * 3 + [10.0, 10.0] + [0.1 ** 2] * 2) #covariance matrix: uncertainty of state - NG
        self.t = None
        self.initialised = False
        self.inputs = deque()                     # (t, u) commands, to apply them L_u later
        self.hist = deque()                       # (t, s, P) for delayed measurements
        self.meas = deque()                       # (t, kind, args) height / IMU updates, replayed after a rewind
        self.history_s = history_s
        self.rejected = 0
        self.t_vps = -1e18     # last time the Tello's own velocity (optical flow) reported the motion
        self.n_vel = 0         # Tello velocity updates used (video gaps)
        # m/s, largest drift believed. 0.10 -> 0.25 on Dec 7: the drone drifted 0.2 m/s at the hold point (camera
        # poses), the capped filter could not learn it and the mission could not cancel it. d_typ: the usual drift
        # spread, for the uncertainty once the drift is forgotten (without markers)
        self.d_max = 0.25
        self.d_typ = 0.10
        self.t_pose = -1e18    # time of the last accepted marker pose

    # ------------------------------------------------------------------ model
    def command_at(self, t):
        """Command in effect at time t - L_u (zero-order hold)."""
        #ZOH: expects discretised commands - NG
        tq = t - self.L_u
        u = np.zeros(4)
        for tu, uu in self.inputs:
            if tu <= tq:
                u = uu
            else:
                break
        return u

    def add_command(self, t, u):
        #stores command w a timestamp - NG
        self.inputs.append((t, np.asarray(u, float)))
        while len(self.inputs) > 2 and self.inputs[1][0] < t - self.L_u - self.history_s - 1.0:
            self.inputs.popleft()

    def _step(self, s, P, u, dt):
        #unpacks state vector + calcs cos/sin- NG
        x, y, z, vx, vy, vz, yaw, b, dx, dy = s
        c, sn = math.cos(yaw), math.sin(yaw)
        bx, by = self.K_x * u[0], self.K_y * u[1]   # body velocity the command leads to
        #commands in horizontal plane - NG
        cx = c * bx - sn * by
        cy = sn * bx + c * by
        #commands in vertical plane - NG
        uz = math.copysign(max(0.0, abs(u[2]) - self.z_dead), u[2])   # the Tello ignores |u| < z_dead (model.py)
        cz = self.K_z * uz
        #change in vel to gradually meet the commanded velocity (first-order lag). - NG
        a_xy, a_z = dt / self.tau_xy, dt / self.tau_z
        s2 = s.copy()
        #updates to new state using current velocity,velocity steps (a_xy, a_z),commands,drift
        s2[IX] += vx * dt
        s2[IY] += vy * dt
        s2[IZ] += vz * dt
        s2[IVX] += a_xy * (cx + dx - vx)
        s2[IVY] += a_xy * (cy + dy - vy)
        s2[IVZ] += a_z * (cz - vz)
        s2[IYAW] = wrap(yaw + self.K_w * u[3] * dt)
        #F is the state-transition jacobian. used to calculate the next uncertainty (covariance, P) - NG
        F = np.eye(NX)
        F[IX, IVX] = F[IY, IVY] = F[IZ, IVZ] = dt
        F[IVX, IVX] = F[IVY, IVY] = 1 - a_xy
        F[IVX, IDX] = F[IVY, IDY] = a_xy
        F[IVZ, IVZ] = 1 - a_z
        F[IVX, IYAW] = a_xy * (-sn * bx - c * by)
        F[IVY, IYAW] = a_xy * (c * bx - sn * by)
        #Q is additional noisse that accounts for model uncertainty + accumulates over each new state. - NG
        Q = np.zeros((NX, NX))
        Q[IVX, IVX] = Q[IVY, IVY] = (self.qa * dt) ** 2 + 1e-6
        Q[IVZ, IVZ] = (0.5 * self.qa * dt) ** 2 + 1e-6
        Q[IX, IX] = Q[IY, IY] = Q[IZ, IZ] = 1e-6
        Q[IYAW, IYAW] = (self.qw * dt) ** 2
        Q[IB, IB] = (0.002 * dt) ** 2
        Q[IDX, IDX] = Q[IDY, IDY] = self.qd ** 2 * dt  # random walk: the drift changes over seconds
        return s2, F @ P @ F.T + Q

    def predict(self, t):
        #predicts where drone may be and how uncertain it is of prediction - NG
        """Propagate to time t (small internal steps)."""
        if self.t is None:
            self.t = t
            return
        while self.t < t - 1e-6:
            dt = min(0.02, t - self.t)
            u = self.command_at(self.t)
            self.s, self.P = self._step(self.s, self.P, u, dt)
            # the drift is a few cm/s (Nov 11); a larger value is a model error learnt during fast flying. Without
            # markers it was extrapolated for tens of seconds (flight 225048: the estimate ran 5 m away while the
            # drone stayed in place): bounded, and faded out after 1 s without markers (tau 2 s)
            self.s[IDX] = max(-self.d_max, min(self.d_max, self.s[IDX]))
            self.s[IDY] = max(-self.d_max, min(self.d_max, self.s[IDY]))
            if self.t - self.t_pose > 1.0:
                self.s[[IDX, IDY]] *= 1.0 - dt / 2.0
                # forgetting the drift = not knowing it: its variance goes back to the real drift spread, so the
                # position uncertainty keeps up with the real error (it was > 3 sigma: guards trusted it too long)
                for i in (IDX, IDY):
                    self.P[i, i] += (self.d_typ ** 2 - self.P[i, i]) * dt / 2.0
            self.t += dt
            self.hist.append((self.t, self.s.copy(), self.P.copy()))
        while self.hist and self.hist[0][0] < t - self.history_s:
            self.hist.popleft()
        while self.meas and self.meas[0][0] < t - self.history_s:
            self.meas.popleft()

    # ------------------------------------------------------------------ updates
    def _update(self, s, P, z, h, H, R, angle_rows=()):
        #updates estimate of real drone using sensor data - NG
        y = z - h
        for i in angle_rows:
            y[i] = wrap(y[i])
        S = H @ P @ H.T + R
        # Kalman gain: how much the EKF trusts the measurement compared to its prediction, from both uncertainties - NG
        K = P @ H.T @ np.linalg.inv(S)
        s = s + K @ y
        s[IYAW] = wrap(s[IYAW])
        P = (np.eye(NX) - K @ H) @ P
        #returns s, P, consistency score - NG
        return s, 0.5 * (P + P.T), float(y @ np.linalg.solve(S, y))

    def takeoff(self):
        """The SDK takeoff lifts the drone to ~0.8 m without any rc command: the height is unknown again (with the
        5 cm of the pad prior, every distance-sensor reading was then gated out as furniture: sim, the estimate
        stayed at 0.8 m while the drone climbed to 1.8 m)."""
         #drone takes off to about 0.8 m without considertation of input/state. !!explains why drone pauses after an initial rise - NG
         #note: this function doesn't do that, this just records the event + calls _takeoff() - NG
        self.meas.append((self.t if self.t is not None else -1e18, "t", ()))
        self._takeoff()

    def _takeoff(self):
        # now moving: the height estimate can be off, the first vertical lift is not modelled from the rc commands - NG
        self.P[IZ, IZ] = max(self.P[IZ, IZ], 1.0)
        self.P[IVZ, IVZ] = max(self.P[IVZ, IVZ], 1.0)

    def init_at(self, t, x, y, z, yaw, sigma_p=0.25, sigma_yaw=math.radians(15)):
        """Start from a known spot (the takeoff pad) before any marker is seen. A wrong spot (drone not on the
        pad) is corrected by the markers: their poses are gated, then the filter restarts from them."""
        #initializes with starting position (marker on ground) - NG
        self.s[:] = 0.0
        self.s[[IX, IY, IZ, IYAW]] = x, y, z, yaw
        self.P = np.diag([sigma_p ** 2] * 2 + [0.05 ** 2] + [0.1 ** 2] * 3 + [sigma_yaw ** 2, 1.0] + [0.08 ** 2] * 2)
        self.t = t
        self.hist.clear()
        self.meas.clear()
        self.initialised = True
        self.b_init = False

    def update_pose(self, t_recv, pose, sigma_p, sigma_yaw, gate=16.3):
        """ArUco pose (x, y, z, yaw) received at t_recv, image taken L_v earlier."""
        #every time a new aruco pose is updated + pose is able to be calculated, this function is called to correct estimate. - NG
        pose = np.asarray(pose, float)
        R = np.diag([max(sigma_p, 0.02) ** 2] * 3 + [max(sigma_yaw, math.radians(1.5)) ** 2])
        H = np.zeros((4, NX))
        H[0, IX] = H[1, IY] = H[2, IZ] = H[3, IYAW] = 1.0
        if not self.initialised:
            # start only on 3 consistent poses (15 cm, 10 deg): a single wrong pose (wrong marker match, yaw
            # flipped 180 deg) taken as the start sent the hold the wrong way (offline stress test, seeds 27/327)
            self.init_buf = [b for b in getattr(self, "init_buf", []) if t_recv - b[0] < 1.0] + [(t_recv, pose)]
            if len(self.init_buf) < 3:
                return False
            P3 = np.array([b[1] for b in self.init_buf[-3:]])
            if (np.ptp(P3[:, :2], axis=0).max() > 0.15
                    or max(abs(wrap(a - P3[-1, 3])) for a in P3[:, 3]) > math.radians(10)):
                return False
            self.init_buf = []
            pose = P3[-1]
            self.s[:3] = np.median(P3[:, :3], axis=0)
            self.s[3:6] = 0.0
            self.s[IYAW] = pose[3]
            self.s[IDX] = self.s[IDY] = 0.0
            self.P = np.diag([0.05 ** 2] * 3 + [0.2 ** 2] * 3 + [0.05 ** 2, 1.0] + [0.08 ** 2] * 2)
            self.t = t_recv
            self.hist.clear()
            self.meas.clear()
            self.initialised = True
            self.b_init = False
            self.t_pose = t_recv
            return True
        self.predict(t_recv)
        t_meas = t_recv - self.L_v
        # state at the time of the image
        k = None
        for i in range(len(self.hist) - 1, -1, -1):
            if self.hist[i][0] <= t_meas:
                k = i
                break
        if k is None:
            s0, P0, t0 = self.s, self.P, self.t
        else:
            t0, s0, P0 = self.hist[k]
        gap = t_recv - self.t_pose
        if gap > 0.25:
            # no marker pose for a while (a video gap): the position predicted meanwhile is less certain than the
            # model's noise says. Dec 4: 0.72 s without images while the drone accelerated, 23 cm behind, sigma
            # 2.4 cm: the next 8 poses were rejected and the filter restarted (0.35 s more, then a jump). Up to 0.3 m/s
            # of speed error during the gap: the pose that comes back is taken at once.
            P0 = P0.copy()
            q = (0.3 * min(gap, 2.0)) ** 2
            P0[IX, IX] += q
            P0[IY, IY] += q
        s1, P1, d2 = self._update(s0.copy(), P0.copy(), pose, s0[[IX, IY, IZ, IYAW]], H, R, angle_rows=(3,))
        if d2 > gate:
            self.rejected += 1
            # rejected poses that agree with each other: the drone really is there (Dec 7 14:20: a balloon hit
            # spun and pushed it, 8 poses 0.5 m away were rejected for 0.5 s while it flew out of the zone)
            self.rej_buf = [r for r in getattr(self, "rej_buf", []) if t_recv - r[0] < 0.5] + [(t_recv, pose)]
            R4 = np.array([r[1] for r in self.rej_buf[-4:]])
            agree = (len(R4) == 4 and np.ptp(R4[:, :2], axis=0).max() < 0.15
                     and max(abs(wrap(a - R4[-1, 3])) for a in R4[:, 3]) < math.radians(10))
            if self.rejected < 8 and not agree:
                return False
            # many rejections in a row: the filter is lost (long dead reckoning), restart from the markers
            self.initialised = False
            self.rejected = 0
            self.rej_buf = []
            if agree:   # restart at once from these consistent poses (the start rule wants 3 of them)
                self.init_buf = [(r[0], r[1]) for r in [(t_recv - 0.02 * k, R4[-1 - k]) for k in (2, 1)]]
            return self.update_pose(t_recv, pose, sigma_p, sigma_yaw)
        self.rejected = 0
        self.rej_buf = []
        self.t_pose = t_recv
        # re-propagate from the image time to now with the stored commands
        # (the distance-sensor and IMU updates of that window are applied again in their order: without this, every
        # marker pose threw them away and with poses at 20-30 Hz the height came from the markers only, code book
        # v1.0 appendix A)
        t_now = self.t
        self.s, self.P, self.t = s1, P1, t0
        self.hist = deque(h for h in self.hist if h[0] <= t0)
        for tm, kind, args in [m for m in self.meas if m[0] > t0]:
            self.predict(tm)
            {"h": self._height, "w": self._imu_yaw, "t": self._takeoff, "v": self._velocity}[kind](*args)
        self.predict(t_now)
        return True

    def update_height(self, z_meas, sigma=0.05, gate=6.6):
        """Distance sensor: height above what is below (gated: over the bed it reads ~0.85 m less). Call after
        predict(now): it is applied at the filter time and kept to be replayed after a marker-pose rewind."""
        """Distance sensor: height above what is below (gated: over the bed it reads ~0.85 m less)."""
        #updates estimate of height using distance sensor (time of flight reading)- NG
        if not self.initialised:
            return False
        self.meas.append((self.t, "h", (z_meas, sigma, gate)))
        return self._height(z_meas, sigma, gate)

    def _height(self, z_meas, sigma, gate):
        H = np.zeros((1, NX))
        H[0, IZ] = 1.0
        s1, P1, d2 = self._update(self.s, self.P, np.array([z_meas]), np.array([self.s[IZ]]), H, np.array([[sigma ** 2]]))
        if d2 > gate:
            # each rejection loosens the height a little: over furniture for a few seconds nothing changes, but a
            # wrong height can never lock the sensor out for good (~12 s to accept a 0.85 m disagreement)
            self.P[IZ, IZ] += 0.03 ** 2
            return False
        self.s, self.P = s1, P1
        return True

    def update_tello_velocity(self, vgx, vgy, gap=0.12, sigma=0.15):
        """The Tello's own velocity (telemetry vgx, vgy, dm/s, from its optical flow): x along its heading at takeoff
        (the zero of its IMU heading), y to the RIGHT (fitted on the Dec 4 hunt: median error 0.09 m/s against the
        marker poses). Used only during a video gap (no marker pose for `gap` s: Dec 4, 0.72 s without images while
        the drone accelerated; the model said 0.22 m/s, the Tello 0.4 m/s, right) and only if its optical flow works
        (it reported motion in the last 20 s: on the first flight of Dec 4 it said 0 all along). Call after
        predict(now)."""
        if not self.initialised or not getattr(self, "b_init", False):
            return False
        v = np.array([vgx, -vgy], float) / 10.0                 # forward, left at takeoff (m/s)
        if np.linalg.norm(v) >= 0.1 and math.hypot(self.s[IVX], self.s[IVY]) > 0.15:
            self.t_vps = self.t
        if self.t - self.t_pose < gap or self.t - self.t_vps > 20.0:
            return False
        self.meas.append((self.t, "v", (v, sigma)))
        return self._velocity(v, sigma)

    def _velocity(self, v, sigma):
        a = -self.s[IB]   # map heading of the IMU zero (yaw_imu = yaw + b)
        c, sn = math.cos(a), math.sin(a)
        z = np.array([c * v[0] - sn * v[1], sn * v[0] + c * v[1]])
        H = np.zeros((2, NX))
        H[0, IVX] = H[1, IVY] = 1.0
        # without images the model is the only other source, and it was wrong by 0.15 m/s (Dec 4: K too small at
        # that moment): its velocity is made less certain so that the Tello's own measurement counts
        P = self.P.copy()
        P[IVX, IVX] += 0.1 ** 2
        P[IVY, IVY] += 0.1 ** 2
        s1, P1, d2 = self._update(self.s, P, z, self.s[[IVX, IVY]], H, np.eye(2) * sigma ** 2)
        if d2 > 13.8:   # chi-square, 2 values, 99.9 %
            return False
        self.s, self.P = s1, P1
        self.n_vel += 1
        return True

    def update_imu_yaw(self, yaw_imu, sigma=math.radians(1.0)):
        """IMU heading = yaw + b. Call after predict(now); kept to be replayed after a marker-pose rewind."""
        #icorporates the IMU yaw into the ekf (uses the data to get better estimates of yaw) - NG
        if not self.initialised:
            return False
        self.meas.append((self.t, "w", (yaw_imu, sigma)))
        return self._imu_yaw(yaw_imu, sigma)

    def _imu_yaw(self, yaw_imu, sigma):
        if not getattr(self, "b_init", False):  # the offset can be anything in [-pi, pi]: take it directly
            self.s[IB] = wrap(yaw_imu - self.s[IYAW])
            self.P[IB, :] = self.P[:, IB] = 0.0
            self.P[IB, IB] = self.P[IYAW, IYAW] + sigma ** 2
            self.b_init = True
            return True
        H = np.zeros((1, NX))
        H[0, IYAW] = H[0, IB] = 1.0
        h = np.array([wrap(self.s[IYAW] + self.s[IB])])
        self.s, self.P, _ = self._update(self.s, self.P, np.array([yaw_imu]), h, H, np.array([[sigma ** 2]]),
                                         angle_rows=(0,))
        return True

    # ------------------------------------------------------------------ outputs
    def sigma_xy(self):
        #returns the estimated horizontal position uncertainty - Ng
        return math.sqrt(max(self.P[IX, IX], self.P[IY, IY]))
