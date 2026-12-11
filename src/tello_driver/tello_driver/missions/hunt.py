"""Balloon hunt: the drone holds its position facing the marker 39 wall; when the external camera sees the RED
balloon, it flies straight through it, comes back just before it, then back to its hold point.

    tello.bat hunt                                            (Windows: Logitech detection + ROS + RViz)
    ros2 run tello_driver tello_hunt                          (WSL, "Tello commands" window; you stay next to it)
    ros2 run tello_driver tello_hunt --ros-args -p v_max:=1.0 -p repeat:=false -p standby_z:=1.6

ANY KEY = stop and land. Ctrl+C = land. The driver's guards (zone, ceiling, wall, no camera) always apply.

The flight (Dec 1, as the team asked after the flight where the drone took off on a frozen video and drifted):
0. ON THE PAD (marker 48 on the floor, config/home.yaml), facing the marker 46 wall (x = -1.25).
1. TAKEOFF AND CLIMB to `standby_z` = 1.80 m (tello.bat: takeoff_height:=1.5), the start point is measured on the
   46 wall markers (rows at 1.5 and 1.95 m, 1.75 m away).
2. TO THE HOLD POINT (point A: standby_x/y/z), same heading.
3. TURN LEFT to `face_yaw_deg` (-120: the camera on the y = 0 wall and the 46 wall corner), holding the height.
   Point A (the hold point) = standby_x/y/z, by default (0, 1.30, 1.80) m (Dec 7).
   From then on the heading never changes (Nov 19: turns made the drone sink and lose its markers): every move is a
   pure translation and the camera always sees the same wall.
4. HOLD there (the tracking controller on ONE zero-length trajectory, fixed target: drift compensation + PID on the
   EKF; a trajectory back only when more than `hold_replan` m away), `wait_timeout` s
   at most without a balloon, then back above the pad and land.
MARKERS LOST, in any phase: `lost_search` s of search around the wall heading, then the drone flies back BLIND above
the pad at the hold height (from its last known position, at the driver's blind speed, heading from the IMU, height
from the Tello's altimeter): the 1 m3 above the pad is free. There it turns slowly until it sees markers again and
goes back to the hold point; nothing after `hunt_lost_timeout` s: it lands, on the pad.
5. TRIGGER. The red balloon (/balloons, external camera) must be fresh, stable for `confirm` s (spread < 15 cm),
   within reach (centre at most `z_reach` from the flight band, a free point close enough to touch it) and the blue
   balloon, if known, not within `blue_clear` of the line. Otherwise the drone keeps holding and says why every 3 s.
6. DASH. Stop, re-read the balloon, one minimum-jerk trajectory (v_max, a_max) aimed `through` m BEYOND its centre
   (the cage touches it while still fast), same heading. Model feedforward per body axis (model.py: K forward / left)
   + PID on the EKF, `stop_margin` m of free space beyond its end (the drone overshoots); if the pose is lost the
   reference freezes and the drone hovers (reported as "blind").
7. BACK BEFORE THE BALLOON: back along the same line to `before` m before the balloon centre (on the side it came
   from), hover `hold` s there (the external camera says whether the balloon moved = hit), then back to the hold
   point to wait for the next balloon (repeat:=false: back above the pad and land).

TETHERBALL (tether:=true, tello.bat tether; Dec 5): the red balloon hangs from the ceiling on a string. The drone
hits it, flies back to the hold point, and hits it again while it swings, until `tether_hits` hits (0: no limit),
`wait_timeout` s without a chance, or a key. It aims at where the balloon WILL be when the drone gets there: its
swing fitted to its last detections (core/tether.py SwingFit: a damped oscillation around the point below the
anchor, height from the string) run forward. Dec 7, 18:21 (real flight, no attack): the real camera sees the
balloon ~4.5 times a second (the fake one: 15), so the parabola fit (6 detections in 0.8 s) never had enough:
"not seen steadily" for ever; and the real air balloon swings in 4.1 s, not the 2.6 s of Nix's pendulum with
g = 9.81 (it weighs little more than the air it moves): the period starts from tether_g = 4.1 m/s^2 and is learnt
from the swing (5 cm median error 2.2 s ahead on that flight's detections). With the balloon seen from the pad, the
drone turns there and flies straight to point A. Differences with the hunt:
- the string: tied at `tether_anchor` (by hand), or straight above the balloon the first time it hangs still, at the
  ceiling of config/markers.yaml (`tether_length` > 0: that far above instead);
- HIT AND RUN (Dec 7, after the flights): a slow drone near the balloon sucks it in (downwash, mostly when the
  drone is higher than the balloon), touches the string, and the balloon sticks to the cage. So:
  * FAST, but what the Tello can follow: `tether_v_max` 0.6 m/s, `tether_a_max` 0.7 m/s2 (19:14: at 0.8 / 1.0 it
    lagged, then overshot past A into the zone brake; Dec 8 16:42: at 0.6 it hit at 0.66-0.81 m/s and each hit spun
    it 36-56 deg; Dec 8 17:52, lane, hits from behind at 0.4: too soft, the balloon stuck to the drone), measured speed
    capped at `tether_v_cap` (0.75 m/s: the catch-up cannot push it faster), and the
    dash is aimed `tether_through`
    (0.10 m) BEYOND the balloon centre, so the cage meets the balloon still fast (a dash ending AT the balloon
    reached it at ~0 m/s and pushed it slowly, the balloon stayed on the cage). While the drone lags more than
    `gov_e0` (0.12 m) behind the dash, its reference slows down (`gov_max` 0.4 s at most): 22:58, the Tello stood
    still 0.9 s, then the catch-up launched it at ~0.8 m/s;
  * AT MID-HEIGHT (Dec 8, the team: at the centre; it was -0.04, a little low, then +0.02, a little high):
    the drone centre at `tether_dz` (0.0 m) from the balloon centre, i.e. the cage hits
    the side of the balloon, almost horizontally (a hit from below throws it up, the string goes slack and the
    pendulum prediction is lost; from above the downwash sucks it in). If, at the meeting point, the drone cannot be
    between `tether_dz` and `tether_dz - hit_dz` (0.03 m) from the centre (the balloon high in its swing, the
    string above it), it waits for a better moment;
  * HIT AND BACK AT ONCE: at the balloon, a REVERSE BRAKE (`brake_u` 1.0 of stick backwards along the dash,
    `brake_min` 0.35 to `brake_max` 1.5 s, until the EKF says it already moves away at `brake_away` 0.2 m/s), then
    back to point A at `tether_back_v` (0.6 m/s, `tether_back_a` 0.8 m/s2: away before the downwash sucks the
    balloon in), at the same height. It starts at the first of: the drone `brake_lead` (0.6 s) ahead
    at the balloon centre, the planned time of the meeting (+0.1 s: the pose lags during a hit), the external
    camera seeing the balloon pushed. (22:58: a zero command let the driver's hold stop it where it would stop by
    itself: 1 m past the balloon, into the wall, STOP);
  * SETTLED BEFORE EACH ATTACK (19:14: attack 1 started while still descending to A and passed 30 cm under the
    balloon, attack 2 on the move): at A, horizontal speed < `settle_v` (0.10 m/s), |vz| < `settle_vz`, height
    within `settle_z` (6 cm), medians over `settle_t` (0.7 s); then the next attack as soon as it can be met;
- THE STRING (Dec 7): the lowest point the string can ever reach is the top of the balloon at rest (z_rest + r:
  the balloon only rises when it swings). Once the string is known, the drone flies so that the top of its cage
  stays `string_margin` (0.05 m) below that point: hold point, side points and dashes all at that height (no
  climb near the balloon). Every trajectory is also checked (extra_check): a point near the string's cone
  (horizontally within the largest swing seen + cage + 10 cm of the anchor) must be below that height, or the
  trajectory is refused. A balloon hanging so low that this height is under the flight band: no attack (say so);
- SIDES (Dec 7, `tether_sides`, default OFF since the hit-and-run): after a hit the drone does not go back to the hold point: it moves
  90 deg to the side, around the string, to a point `side_r` from it (auto: as far as the flight zone allows,
  1.0 m down to 0.55 m), and attacks again from there in the balloon's momentum: no wait for it to calm down below
  `swing_max`, only while its swing could reach the drone where it waits (distance - balloon - cage - 5 cm) or
  exceeds `swing_wild` (0.6 m). The next exit turns 90 deg further the same way, so the
  drone goes round the balloon; a side out of the flight zone or with fewer than 3 markers in view: the other
  side, else back to the hold point (at the low height);
- LANE (Dec 8, `tether_lane`, tello.bat lane): the drone always faces the 49 / 23 wall corner (face_yaw_deg -135)
  and the balloon hangs BEHIND it: it waits at the points of `lane` (P1..P4, a line perpendicular to that heading),
  backs into the balloon (the camera never leaves the markers, and the hit pushes it forward, not round), brakes
  forward, goes back to the point it came from, then to the next point (P1 P2 P3 P4 P3 P2 P1 ...), so the balloon is
  hit from 4 directions. Lane and balloon spot (+0.62, +1.92) from the marker-visibility map
  logs/strike_lane_3d.html: 8-10 markers at each point, 13-14 behind the balloon, balloon inside the Logitech image;
  a lane point less than the balloon's reach from the string is skipped (Dec 8 17:12: the balloon hung elsewhere and
  the drone waited under it). LANE TOUR (`lane_tour`, tello.bat lanetour): no balloon, the drone only flies the lane
  P1 -> P4 -> P1 and reports the markers it really sees at each point (lane_tour.csv), the lane drawn in RViz;
- hit = closest approach to the predicted balloon below contact + 3 cm, or the balloon left its predicted path by
  more than 10 cm in the second after the expected contact.

TESTS OF DEC 5 (tello.bat hang / hunt / throw):
- hang  (reattack:=true, through:=0.0): the hunt as above, NO balloon model, on the hanging balloon: straight line
  to where the balloon is (once it hangs still), stopping at its centre (not beyond: the string is above it), and
  the same balloon is attacked again once it hangs still again.
- hunt: the balloon held by hand (as on Dec 4).
- throw (chase:=true): the balloon is thrown; as soon as the external camera sees it move faster than `chase_speed`
  (0.4 m/s), the drone CHASES it: velocity command towards where it is (+ `chase_lead` s of its velocity: 0.3),
  re-aimed at every step (20 Hz), height kept in the flight band, the aim kept in the free space; it stops on
  contact, after `chase_time` s (5), when the balloon is lost or below the band, then back to the hold point.
"""
import csv
import json
import math
import time

import numpy as np
import yaml
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from tello_driver.core import model as M
from tello_driver.core.tether import DAMPING, G_AIR_BALLOON, SwingFit, Tether, fit_motion, learn_period, swing_period
from tello_driver.core.zone import clearance
from tello_driver.missions.base import RATE, Abort, run, wrap
from tello_driver.missions.strike import Strike
from tello_driver.missions.trajectory import Quintic, check

CAGE_R = 0.10      # m: Tello cage radius
CAGE_HALF_H = 0.06  # m: from the drone centre to the top of its cage (tetherball: the string must stay above it)


class Hunt(Strike):
    NODE_NAME = "tello_hunt"
    PREFIX = "hunt"
    MOVE_TO_ZONE_CENTRE = False   # the hold point is defined from the pad, not the middle of the zone
    # Dec 7: at 0.8 m/s the drone slid ~1 m past its targets (it keeps going much longer than the model said) and
    # hit the x = -1.25 wall after the second dash: 0.5 m/s until the re-identified model is checked in flight
    V_MAX = 0.5

    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        from tello_driver.core.home import load_home
        self.pad = load_home(self.get_parameter("home_file").value)   # marker 48 on the floor: x, y, yaw_deg
        self.lost_max = p("hunt_lost_timeout", 40.0).value    # s without markers (search + flight to the pad): land
        self.lost_search = p("lost_search", 3.0).value        # s searching on the spot before flying back to the pad
        self.blind_u = p("blind_command", 0.15).value         # m/s command without a pose (driver blind_speed 0.15)
        self.blind = None                                     # the current blind return (one per loss)
        # heading kept all along: -120 = the marker 39 wall and the 46 wall corner (8 markers in view at the hold).
        # Dec 7 14:21: the hunt relaunched by hand without tello.bat's settings held at the old defaults (1.50 m,
        # -90 deg): the markers were above the image and the drone got lost. The defaults are now tello.bat's.
        self.face = math.radians(p("face_yaw_deg", -120.0).value)
        self.balloon_r = p("diameter", 0.20).value / 2.0          # contact when centres < CAGE_R + balloon_r
        # (replaced by the diameter the external camera assumes, sent in /balloons: one value for both)
        self.wait_timeout = p("wait_timeout", 180.0).value      # s holding without a red balloon: land
        # s the red balloon must be seen steadily (Dec 7 14:52: 1 s + the climb felt slow: "as soon as it sees the
        # balloon, it goes")
        self.confirm = p("confirm", 0.3).value
        self.through = p("through", 0.25).value                  # m aimed beyond the balloon centre
        self.before = p("before", 0.5).value                     # m before the balloon centre, after the hit
        self.hold = p("hold", 1.0).value                         # s hovering there
        # m of free space required BEYOND the end of a dash, along it: the drone does not stop where the trajectory
        # ends (Dec 7: ~0.6 m past the aim point, into the wall). The dash is shortened (less `through`) until it fits
        self.stop_margin = p("stop_margin", 0.35).value
        # m from the hold point: fly a smooth trajectory back to it first (a step on the hold overshot 27 -> 42 cm in
        # the simulation); the hold itself then lasts up to 30 s, not 2 s (no re-planning cycle)
        self.hold_replan = p("hold_replan", 0.15).value
        # height: no climb before the dash any more (14:52: 6-10 s from detection to dash). The hold point's height
        # follows the red balloon as soon as it is seen (`follow_z`), and the dash climbs on its way, its duration
        # long enough for the vertical speed `dash_vz` (the Tello climbs ~0.35 m/s at most, vz_gain / uz_dead)
        # follow_z OFF by default (Dec 7 15:58: the hold point moved up and down with the balloon carried around,
        # one more height loop): the drone waits at standby_z and the dash alone goes to the balloon's height
        self.follow_z = p("follow_z", False).value
        self.dash_vz = p("dash_vz", 0.25).value
        self.rehit_after = p("rehit_after", 5.0).value   # s: the balloon just hit can be attacked again after that
        # the height reference of a dash runs z_lead s ahead of x, y: the Tello reaches a new height ~1 s late
        self.z_lead = p("z_lead", 0.8).value
        self.vz_inverse = True                           # strike.py: vertical command from the inverted model
        self.z_reach_p = p("z_reach", -1.0).value  # balloon centre this far from the band: reachable (< 0: from contact)
        self.blue_clear = p("blue_clear", 0.5).value
        self.repeat = p("repeat", True).value                    # after a hit: back to the hold point, wait again
        # where the drone waits (point A): standby_x / standby_y / standby_z; standby_x:=-99 gives the old rule, the
        # pad + `standby_forward` m in the direction it faces on the pad (the 46 wall)
        # point A, Dec 7: (0, 1.30) 40 cm closer to the 49 wall than (0, 1.70): 6 markers in view (17 20 21 22 39 47)
        z = min(max(p("standby_z", 1.80).value, self.z_lim[0]), self.z_lim[1] - 0.05)
        sx, sy = p("standby_x", 0.0).value, p("standby_y", 1.30).value
        fwd = p("standby_forward", 0.20).value
        if sx > -50:
            self.standby = np.array([sx, sy, z])
        elif self.pad is not None:
            a = math.radians(self.pad["yaw_deg"])
            self.standby = np.array([self.pad["x"] + fwd * math.cos(a), self.pad["y"] + fwd * math.sin(a), z])
        else:
            self.standby = None
        # vertical: only the markers well inside the image count (the ones near the top/bottom edge are often missed)
        self.hfov, self.vfov = math.radians(p("cam_hfov_deg", 60.0).value), math.radians(p("cam_vfov_deg", 30.0).value)
        self.see_max = p("see_max", 3.5).value                   # m: markers farther than that are not detected
        self.hold_z = None                                       # height held during the turn
        self.faced = False                                       # True once turned to `face`: searches keep it
        self.K_body = (M.K_X, M.K_Y)
        self.red, self.blue = [], None                           # red: [(t, x, y, z)] fresh detections
        self.create_subscription(String, "/balloons", self.on_balloons, 10)
        self._why, self._why_t = "", 0.0
        self._ready_t, self._ready = 0.0, False
        self.hunts = []
        self.hit_at = None   # where the last HIT balloon was: the same balloon still there is not attacked again
        self.hit_t = 0.0     # ... for `rehit_after` s only (14:52: the balloon held out again was ignored 13 s)
        self.a_z = None      # height of the hold point now (follows the red balloon), None: standby_z
        self.red_first = None  # monotonic time of the first detection of the current red balloon (latency log)
        # ---- tetherball (tether:=true): the red balloon hangs on a string; hit it, come back, hit it again
        self.tether = p("tether", False).value
        self.tether_L = p("tether_length", -1.0).value          # m, anchor -> balloon centre (< 0: up to the ceiling)
        a = [float(v) for v in p("tether_anchor", [-99.0, -99.0, -99.0]).value]   # where the string is tied (map)
        self.anchor = np.array(a) if a[0] > -50 else None
        self.swing_max = p("swing_max", 0.35).value             # m: swinging more than that, the drone waits
        # Dec 8: the team wants the hit AT the balloon's mid-height (18:10: +0.02 looked too high): drone centre at the
        # balloon centre, at most hit_dz below it (when the string forces it lower), else it waits
        self.tether_dz = p("tether_dz", 0.0).value              # m: drone height - balloon centre
        self.hit_dz = p("hit_dz", 0.04).value                   # m: tolerance below the centre at the hit
        self.tether_hits = int(p("tether_hits", 0).value)       # stop after that many hits (0: no limit)
        self.tether_sides = p("tether_sides", False).value      # after a hit: 90 deg to the side, attack from there
        # m/s, m/s2: back to point A (lane: the lane point) after the hit and the brake. Dec 8 17:52: the balloon was
        # sucked in by the slow drone (it stayed 3 s against it, then was knocked 44 deg): away fast
        self.tether_back_v = p("tether_back_v", 0.6).value
        self.tether_back_a = p("tether_back_a", 0.8).value
        self.side_r = p("side_r", -1.0).value                   # m from the string (< 0: from the swing)
        self.swing_wild = p("swing_wild", 0.6).value            # m: swinging more than that, wait (sides mode)
        self.string_margin = p("string_margin", 0.05).value     # m: cage top below the lowest point of the string
        self.wait_pt = None      # tetherball: where the drone waits now (hold point or a side point)
        self.side_sign = 1.0     # tetherball: the way round the balloon (+1: 90 deg to the left of the attack)
        self.amp_seen = 0.0      # tetherball: largest swing seen (m), for the string's cone
        # the real balloon swings slower than a pendulum of its string (an air balloon: ~4 m/s^2 of gravity, Dec 7)
        self.tether_g = p("tether_g", G_AIR_BALLOON).value      # m/s^2: its effective gravity (start value)
        self.tether_damping = p("tether_damping", DAMPING).value  # 1/s (start value)
        self.T_swing = None      # s: its period, from tether_g, then learnt from its own swing
        self._sw, self._lp_t, self._T_said = None, 0.0, None
        self.lead = p("lead", 0.3).value                         # s from the decision to the drone moving
        self.ext_latency = p("ext_latency", 0.10).value          # s: Logitech image -> detection sent
        # Dec 7 19:14: attacks started on the move (still descending to A, or arriving at A fast) missed. Before an
        # attack the drone must be settled at A: horizontal speed < settle_v, |vz| < settle_vz, height within
        # settle_z, for settle_t s (EKF velocity)
        # Dec 8 18:10, the team: react faster, stabilise less (a tolerance rather than a long wait): 0.15 m/s,
        # 8 cm, 0.4 s (was 0.10 m/s, 6 cm, 0.7 s)
        self.settle_v = p("settle_v", 0.15).value
        self.settle_vz = p("settle_vz", 0.12).value
        self.settle_z = p("settle_z", 0.08).value
        self.settle_t = p("settle_t", 0.4).value
        self._settled = None     # [(monotonic t, |v_xy|, vz, z - z_wait)] at the waiting point (None: away)
        # Dec 8 18:36: after strike 4 the Tello's own height reading jumped from 1.4 to 2.1 m and from then on it did
        # not climb any more: 2 min at 1.52 m under a steady "up" stick, 17 cm under the waiting point, the mission
        # "settling" for ever. Too low there for stuck_low_t s: it says so and lands (landing resets the Tello).
        self.stuck_low_t = p("stuck_low_t", 12.0).value
        self._low_since, self.stuck_low = None, None
        # at the balloon (Dec 7 22:58: hit at ~0.8 m/s, then 1 m on into the wall): reverse_brake, `brake_u` of stick
        # backwards along the dash, brake_min..brake_max s; it starts when the drone, `brake_lead` s ahead, reaches
        # the balloon centre (or at the planned time, or when the external camera sees the balloon pushed)
        # (model.py: a zero command glides 0.55 s x v + tau x v = 1.1 m from 0.8 m/s, as at 22:58; full reverse from
        # 0.6 m/s: ~0.43 m)
        # Dec 8 (0.6 m/s dashes, simulation): 0.9 from 0.45 s ahead still went on 0.4-0.6 m past the balloon, to the
        # edge of the zone (the balloon hangs 0.6 m from it): full stick, from 0.6 s ahead, up to 1.5 s
        self.brake_u = p("brake_u", 1.0).value
        self.brake_min, self.brake_max = p("brake_min", 0.35).value, p("brake_max", 1.5).value
        # the brake goes on until the drone already moves AWAY from the balloon at brake_away m/s (Dec 8 17:52: it
        # stopped at ~0 m/s and the slow start of the way back let the downwash suck the balloon in)
        self.brake_away = p("brake_away", 0.2).value
        self.brake_lead = p("brake_lead", 0.6).value
        # the dash reference slows down while the drone lags more than gov_e0 m (waits at gov_e0 + gov_e1), at most
        # gov_max s in all (more would make it miss a swinging balloon)
        self.gov_e0, self.gov_e1, self.gov_max = p("gov_e0", 0.12).value, p("gov_e1", 0.15).value, p("gov_max", 0.4).value
        if self.tether:
            # beyond the centre: the cage meets it still fast (0.30 before the reverse brake, 22:58)
            # Dec 8: 0.15 -> 0.10 with the slower dash (less overshoot behind the balloon)
            # (0.20 tried in the simulation with 0.6 m/s: 0.4-0.6 m past the balloon, the zone guard pushed it back)
            self.through = p("tether_through", 0.10).value
            # Dec 7 19:14: at 0.8 m/s / 1.0 m/s2 the Tello lagged 1-2 s, then overshot (1.3 m/s, 45 cm past A, zone
            # brake, STOP); the hunts at 0.5 m/s overshot < 10 cm. Dec 8 16:42: 4 hits at 0.66-0.81 m/s with 0.6,
            # each one spun the drone 36-56 deg, the 4th lost its markers: 0.4 m/s, and `tether_v_cap` (measured
            # speed above which the catch-up is cut, strike.track v_cap)
            # Dec 8 17:52 (lane, hit from behind): 0.4 hit at 0.30-0.49 m/s, too soft: the balloon was not thrown
            # away and stuck to the drone: 0.6 m/s, cap 0.75 (from behind a hit pushes the drone forward, it does not
            # spin it as the side hits at 0.66-0.81 did)
            self.v_max = p("tether_v_max", 0.6).value
            self.a_max = p("tether_a_max", 0.7).value
        self.v_cap = p("tether_v_cap", 0.75).value
        # LANE (Dec 8, tether_lane:=true, tello.bat lane): the drone waits on a line of points (P1, P2, ...) facing
        # the 49 / 23 wall corner (face_yaw_deg -135), the balloon BEHIND it: it backs into it (the camera never
        # leaves the markers), brakes forward, back to the point it came from, then on to the next point (P1 -> P4
        # -> P1 ...). Lane from the 3D marker-visibility map (logs/strike_lane_3d.html): 8-10 markers at each point,
        # 13-14 behind the balloon; the balloon hanging at (+0.62, +1.92), centre ~1.82 m.
        self.tether_lane = self.tether and p("tether_lane", False).value
        lane = [float(v) for v in p("lane", [-0.22, 1.92, 0.06, 1.64, 0.34, 1.36, 0.62, 1.08]).value]
        self.lane = [np.array(lane[i:i + 2]) for i in range(0, len(lane) - 1, 2)]
        self.lane_i, self.lane_step = 0, 1
        # LANE TOUR (Dec 8, lane_tour:=true, tello.bat lanetour): no balloon, the drone only flies the lane (P1 -> P4
        # -> P1, `tour_laps` times, `tour_hold` s at each point, at `tour_v` m/s) facing the corner, and reports the
        # markers the camera REALLY sees (/aruco/ids) at each point and on the way: to check the lane before hanging
        # the balloon. The lane is drawn in RViz (/hunt/lane, tello.bat lanetour rviz).
        self.lane_tour = p("lane_tour", False).value
        self.tour_laps = int(p("tour_laps", 2).value)
        self.tour_hold = p("tour_hold", 3.0).value
        self.tour_v = p("tour_v", 0.3).value
        self.ids = (0.0, [])
        self.create_subscription(String, "/aruco/ids", self.on_ids, 20)
        self.pub_lane = None
        if self.tether_lane or self.lane_tour:
            self.pub_lane = self.create_publisher(
                MarkerArray, "/hunt/lane", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            with open(self.get_parameter("markers_file").value) as f:
                self.ceiling = float(yaml.safe_load(f)["room"]["height"])
        except (OSError, KeyError, TypeError, ValueError):
            self.ceiling = 2.6
        # ---- Dec 5 tests: attack the same balloon again (hanging balloon), chase a thrown balloon
        self.reattack = p("reattack", False).value
        self.chase = p("chase", False).value
        self.chase_speed = p("chase_speed", 0.4).value     # m/s: the balloon moves faster: it was thrown, chase it
        self.chase_time = p("chase_time", 5.0).value       # s: longest chase
        self.chase_lead = p("chase_lead", 0.3).value       # s of the balloon's velocity added to its position
        self.model = None   # Tether (Nix's pendulum), once the anchor is known
        self.raw = []       # [(t_detection, x, y, z)]: the individual red detections (tetherball)

    # ---------------------------------------------------------------- balloons
    def on_balloons(self, m):
        try:
            b = json.loads(m.data)
        except ValueError:
            return
        now = time.monotonic()
        d = b.get("diameter")
        if d and abs(d / 2.0 - self.balloon_r) > 0.005:
            self.say(f"  balloon diameter {d:.2f} m (from the external camera, its --diameter)")
            self.balloon_r = d / 2.0
        r = b.get("red")
        if r and not r.get("stale") and r.get("age", 9) < 0.5:
            if not self.red or now - self.red[-1][0] > 1.0:   # a balloon (re)appears: start of the reaction time
                self.red_first = now
            self.red.append((now, r["x"], r["y"], r["z"]))
        # the individual detections (oldest first), dated from when the message was SENT: a message read late
        # (the mission busy planning) must not make its detections look recent
        t_sent = min(b.get("t_steady", now), now)
        for age, x, y, z in (r or {}).get("recent", []):
            t = t_sent - age - self.ext_latency
            if not self.raw or t > self.raw[-1][0] + 0.01:
                self.raw.append((t, x, y, z))
        self.raw = [e for e in self.raw if now - e[0] < 8.0]
        self.red = [e for e in self.red if now - e[0] < self.confirm + 0.5]
        bl = b.get("blue")
        # only a blue balloon seen NOW blocks a dash (14:52: a blue false detection, kept for ever as "stale",
        # blocked the attacks for 4 s; it was not even a balloon)
        self.blue = (np.array([bl["x"], bl["y"], bl["z"]]) if bl and not bl.get("stale") and bl.get("age", 9) < 1.0
                     else None)

    def on_ids(self, m):
        """/aruco/ids: "id:u:edge,..." of the markers detected in the last image."""
        self.ids = (time.monotonic(), [e.split(":")[0] for e in m.data.split(",") if e])

    def ids_now(self):
        """The marker ids seen in the last image, None if no fresh image (video late)."""
        return self.ids[1] if time.monotonic() - self.ids[0] < 0.3 else None

    def red_stable(self):
        """Median red position if it was seen steadily for `confirm` s and did not move, else None."""
        now = time.monotonic()
        h = [e for e in self.red if now - e[0] < self.confirm]
        if len(h) < max(2, 0.6 * 10 * self.confirm) or now - h[-1][0] > 0.3 or h[0][0] > now - 0.6 * self.confirm:
            return None
        P = np.array([e[1:] for e in h])
        c = np.median(P, axis=0)
        return c if np.max(np.linalg.norm(P - c, axis=1)) < 0.15 else None

    def red_now(self):
        h = [e for e in self.red if time.monotonic() - e[0] < 0.5]
        return np.median(np.array([e[1:] for e in h]), axis=0) if len(h) >= 3 else None

    def wait_reason(self, text):
        if text != self._why or time.monotonic() - self._why_t > 3.0:
            self.say(f"  red balloon: {text}")
            self._why, self._why_t = text, time.monotonic()

    def z_reach(self):
        """How far above/below the band the balloon centre may be: the drone, held in the band, still touches it
        (centres closer than CAGE_R + balloon_r) with 5 cm left for the tracking error. 0.15 m for 20 cm."""
        return self.z_reach_p if self.z_reach_p >= 0 else CAGE_R + self.balloon_r - 0.05

    def search_yaw(self):
        """Markers lost: search around the fixed heading (its markers), not the takeoff heading."""
        return self.face if self.faced else self.p0[3]

    # ---------------------------------------------------------------- what the Tello camera sees
    def visible(self, p, yaw):
        """(number of markers the camera sees from p with heading yaw, distance of the nearest one)."""
        n, near = 0, 9.0
        for m in self.markers.values():
            v = m.t - p
            d = float(np.linalg.norm(v))
            if d < 0.2 or d > self.see_max:
                continue
            if abs(wrap(math.atan2(v[1], v[0]) - yaw)) > self.hfov / 2:
                continue
            if abs(math.atan2(v[2], math.hypot(v[0], v[1]))) > self.vfov / 2:
                continue
            if float(np.dot(m.R[:, 2], -v / d)) < 0.5:  # seen at more than 60 deg from its front: not detected
                continue
            n += 1
            near = min(near, d)
        return n, near

    # ---------------------------------------------------------------- planning
    def plan_dash(self, start, B):
        """Trajectory from start through the balloon centre B (to `through` m beyond, shortened until it is safe);
        (traj, end, direction) or (None, reason, None). The duration uses the drone's gain in the direction of
        the dash relative to the fixed heading (K forward and left differ, model.py)."""
        zt = min(max(B[2], self.z_lim[0]), self.z_lim[1])
        reach = self.z_reach()
        if abs(B[2] - zt) > reach:
            return None, f"centre at {B[2]:.2f} m, the drone flies {self.z_lim[0]:.2f}-{self.z_lim[1]:.2f} m: " \
                         f"put it between {self.z_lim[0] - reach + 0.03:.2f} and {self.z_lim[1] + reach - 0.03:.2f} m", None
        u = np.array([B[0] - start[0], B[1] - start[1], 0.0])
        if np.linalg.norm(u) < 0.05:
            u = np.array([math.cos(self.face), math.sin(self.face), 0.0])
        u /= np.linalg.norm(u)
        Bt = np.array([B[0], B[1], zt])
        if self.blue is not None:
            a, b = start[:2], Bt[:2]
            s = np.clip(np.dot(self.blue[:2] - a, b - a) / max(np.dot(b - a, b - a), 1e-6), 0, 1)
            if np.linalg.norm(a + s * (b - a) - self.blue[:2]) < self.blue_clear:
                return None, "the blue balloon is on the way", None
        kw = self.qkw()
        phi = math.atan2(u[1], u[0]) - self.face  # direction of the dash in the body frame
        kw["K"] = 1.0 / math.hypot(math.cos(phi) / self.K_body[0], math.sin(phi) / self.K_body[1])
        for k in range(int((self.through + 0.25) / 0.05) + 1):
            beyond = self.through - 0.05 * k
            if beyond < -(CAGE_R + self.balloon_r - 0.04):
                break
            end = Bt + beyond * u
            # long enough for the climb (the dash climbs on its way: no climb before it)
            traj = Quintic(start, end, self.v_max, self.a_max, t_min=self.vz_time(start, end), **kw)
            # the same line, stop_margin longer: the overshoot must stay in the free space as well
            ext = Quintic(start, end + self.stop_margin * u, self.v_max, self.a_max, **kw)
            if check(traj, self.zone, clearance, self.z_lim) is None and check(ext, self.zone, clearance, self.z_lim) is None:
                return traj, end, u
        return None, f"at ({B[0]:+.2f}, {B[1]:+.2f}): too close to an obstacle / outside the flight zone", None

    def qkw(self):
        return {"u_max": self.u_max, "tau": self.tau, "K": min(self.K_body)}

    # ---------------------------------------------------------------- waiting in front of the wall
    def red_ready(self):
        """Balloon stable and reachable? Evaluated at most 5 times a second (it plans a trajectory)."""
        if self.tether:
            return self.tether_ready()
        if self.chase:
            return self.chase_ready()
        if time.monotonic() - self._ready_t < 0.2:
            return self._ready
        self._ready_t = time.monotonic()
        self._ready = False
        B = self.red_stable()
        if B is None:
            seen = np.array([e[1:] for e in self.red if time.monotonic() - e[0] < 0.8])
            if not len(seen):
                self.wait_reason("not seen by the external camera")
            elif np.ptp(seen, axis=0).max() > 0.15:
                self.wait_reason("moving (not steady yet)")
            return False
        if (self.hit_at is not None and not self.reattack and np.linalg.norm(B - self.hit_at) < 0.3
                and time.monotonic() - self.hit_t < self.rehit_after):
            self.wait_reason(f"the balloon just hit is still there (attacked again after {self.rehit_after:.0f} s)")
            return False
        if B is not None:
            self.hit_at = None   # another balloon (or this one moved): fair game
            traj, why, _ = self.plan_dash(self.here(), B)
            if traj is None:
                self.wait_reason(why)
            else:
                self._ready = True
        return self._ready

    def forward_to_hold(self):
        """Step 2: from the start point straight to the hold point (pad + 20 cm towards the 46 wall), keeping the
        heading the drone had on the pad, at the hold height."""
        self.hold_z = self.standby[2]
        here = self.here()
        self.say(f"Forward {np.linalg.norm(self.standby[:2] - here[:2]):.2f} m to the hold point "
                 f"({self.standby[0]:+.2f}, {self.standby[1]:+.2f}, {self.standby[2]:.2f}) m, heading "
                 f"{math.degrees(self.p0[3]):.0f} deg (towards the marker 46 wall)")
        self.track(Quintic(here, self.standby, 0.3, 0.6, **self.qkw()), self.p0[3], "forward", settle=1.0, tol=0.08)

    def wall_name(self):
        return "49 / 23 wall corner" if self.tether_lane or self.lane_tour else "marker 39 wall"

    def face_wall(self):
        """Step 3, the one turn of the flight: to the fixed heading (left, towards the marker 39 wall), holding
        the height."""
        self.hold_z = self.standby[2]
        e = math.degrees(wrap(self.face - self.pose[4]))
        self.say(f"Turning {e:+.0f} deg ({'left' if e > 0 else 'right'}) to face the {self.wall_name()} "
                 f"(heading {math.degrees(self.face):.0f}) at {self.standby[2]:.2f} m")
        self.turn_to(self.face, timeout=8.0)
        self.faced = True

    def wait_for_red(self):
        """Hold the hold point, camera on the 39 wall, until the red balloon is ready (True) or `wait_timeout` s
        (False). Holding = the tracking controller on a zero-length trajectory, 2 s at a time; away from it (after
        an attack, or a blind return to the pad): a trajectory back to it first."""
        problem = check(Quintic(self.standby, self.standby), self.zone, clearance, self.z_lim)
        if problem:  # every hold would be refused (track returns at once): stop here, do not spin
            raise Abort(f"hold point ({self.standby[0]:+.2f}, {self.standby[1]:+.2f}) not flyable: {problem}")
        W = self.point_a()
        n = self.visible(W, self.face)[0]
        msg = (f"Holding at ({W[0]:+.2f}, {W[1]:+.2f}, {W[2]:.2f}) m facing the "
               f"{self.wall_name()}, ~{n} markers in view. Waiting for the red balloon (external camera)"
               f"{': TETHERBALL LANE' if self.tether_lane else ': TETHERBALL' if self.tether else ': CHASE (throw it)' if self.chase else ''}.")
        # once, not again after every attack refused at the last moment (the sim log: 40 times in a row)
        if msg != getattr(self, "_hold_msg", None) or len(self.hunts) != getattr(self, "_hold_n", -1):
            self.say(msg)
            self._hold_msg, self._hold_n = msg, len(self.hunts)
        t0 = time.monotonic()
        # One FIXED target: the hold is one long zero-length trajectory. Dec 7: a new trajectory every 2 s started
        # from where the drift had pushed the drone (the error reset to 0 each time), so it never came back. A
        # trajectory back only when far (after an attack, a blind return): hold_replan.
        # the hold point's height follows the red balloon (follow_z): the climb is done while the balloon is shown
        # (tetherball: also when the waiting point changes, e.g. down to the safe height once the string is known)
        A = self.point_a()
        stop = lambda: (self.red_ready() or self.follow_red_height()  # noqa: E731
                        or float(np.linalg.norm(self.point_a() - A)) > 0.03 or self.stuck_low is not None)
        while time.monotonic() - t0 < self.wait_timeout:
            if self.red_ready():
                return True
            if self.stuck_low is not None:
                self.say(f"STOP: {self.stuck_low}")
                return False
            self.follow_red_height()
            A = self.point_a()
            # horizontal distance only: the hold trajectory itself brings the height back (no separate height check)
            # (or a height change of more than 15 cm: tetherball, down to the safe height, smoothly)
            if self.pose_age() < 0.6 and (np.linalg.norm(self.here()[:2] - A[:2]) > self.hold_replan
                                          or abs(self.here()[2] - A[2]) > 0.15):
                # lane: 0.3 m/s (Dec 8 18:10: 1.0 m sideways to P1 at 0.5 m/s overshot 0.65 m and swung 18 s; the lane
                # tour's 0.3 m/s legs held within 1-18 cm)
                v, a = (0.3, 0.4) if self.tether_lane else (0.5, 0.6)
                self.track(Quintic(self.here(), A, v, a, t_min=self.vz_time(self.here(), A), **self.qkw()),
                           self.face, "to-hold", settle=1.0, tol=0.08, stop=stop)
                if self.refused:
                    self.run(1.0, lambda: (self.send(), None)[1])   # refused: hover 1 s (the driver holds), retry
            else:
                left = self.wait_timeout - (time.monotonic() - t0)
                self.track(Quintic(A, A, **self.qkw()), self.face, "hold",
                           settle=max(1.0, min(30.0, left)), tol=0.0, stop=stop)
        self.say(f"No red balloon in {self.wait_timeout:.0f} s.")
        return False

    # ---------------------------------------------------------------- markers lost
    def lost_step(self):
        """One command while the markers are lost (EKF pose older than 0.6 s), whatever the phase:
        1. the first `lost_search` s: hover, sweeping +-40 deg around the wall heading;
        2. then back BLIND above the pad, at the hold height: a straight line from the last known position, at the
           driver's blind speed, heading from the IMU, height from the Tello's altimeter (h, cm above the takeoff
           point = the floor). The current trajectory is dropped (self.abandon): once the markers are back the
           mission goes on from where the drone is (back to the hold point);
        3. above the pad (estimated): turn slowly on the spot until markers come into view.
        safety() lands after `hunt_lost_timeout` s without markers: then on the pad."""
        age = self.pose_age()
        h = self.tel.get("h")
        z_hold = self.hold_z if self.hold_z is not None else (self.standby[2] if self.standby is not None else 1.5)
        cz = max(-0.3, min(0.3, 0.8 * (z_hold - h / 100.0))) if isinstance(h, (int, float)) and h > 20 else 0.0
        if age < self.lost_search or self.pad is None or self.pose is None:
            self.search_heading(self.search_yaw())
            return
        if self.blind is None or self.blind["t_pose"] != self.pose[0]:   # a new loss: plan the way back
            p = np.array(self.pose[1:3])
            d = np.array([self.pad["x"], self.pad["y"]]) - p
            self.blind = {"t_pose": self.pose[0], "t0": time.monotonic(), "d": d, "there": False}
            self.abandon = True
            self.say(f"  markers lost for {age:.0f} s: flying back BLIND above the pad, {np.linalg.norm(d):.2f} m from "
                     f"the last known position ({p[0]:+.2f}, {p[1]:+.2f}), at {z_hold:.2f} m")
        yaw = self.yaw_estimate()
        if yaw is None:
            self.send(cz=cz, blind=True)
            return
        d = self.blind["d"]
        dist = float(np.linalg.norm(d))
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = (c * d[0] + s * d[1]) / max(dist, 1e-6), (-s * d[0] + c * d[1]) / max(dist, 1e-6)
        k = 1.0 / math.hypot(bx / self.K_body[0], by / self.K_body[1])   # real speed / command in that direction
        T = dist / (self.blind_u * k)
        cw = max(-0.3, min(0.3, 0.8 * wrap(self.search_yaw() - yaw)))   # keep the wall heading on the way
        if time.monotonic() - self.blind["t0"] < T and dist > 0.05:
            self.send(self.blind_u * bx, self.blind_u * by, cz, cw, blind=True)
            return
        if not self.blind["there"]:
            self.blind["there"] = True
            self.say("  above the pad (estimated): turning slowly to find the markers")
        self.send(cz=cz, cw=0.35, blind=True)

    def search_until_found(self, base_yaw, timeout=None):
        """run()'s search (markers lost outside a trajectory): the same as in track()."""
        t0 = time.monotonic()
        while self.pose_age() > 0.3:
            self.safety()
            self.lost_step()
            self.spin(1.0 / RATE)
            if timeout and time.monotonic() - t0 > timeout:
                return False
        return True

    def turn_to(self, yaw_t, timeout=6.0):
        """Turn in place HOLDING THE HEIGHT (Nov 19: a plain yaw command let the drone sink 1.79 -> 1.59 m) and
        slowly enough (0.6) for the markers to stay detected while the image sweeps."""
        def step():
            fresh = self.pose_age() <= 0.6
            yaw = self.pose[4] if fresh else self.yaw_estimate()
            if yaw is None:
                self.send()
                return None
            cz = 0.0
            if fresh and self.hold_z is not None:
                cz = max(-0.4, min(0.4, 1.5 * (self.hold_z - self.pose[3])))
            e = wrap(yaw_t - yaw)
            if abs(e) < math.radians(6):
                self.send(cz=cz)
                return False
            self.send(cz=cz, cw=max(-0.6, min(0.6, 1.2 * e)), blind=True)
            return None
        self.run(timeout, step, search_on_loss=False)

    # ---------------------------------------------------------------- attack
    def attack(self):
        """True when a dash was flown."""
        if self.tether:
            return self.tether_attack()
        if self.chase:
            return self.chase_attack()
        t_seen = time.monotonic()
        B = self.red_stable()
        if B is None:
            return False
        # stop first: a dash started while the drone still moved the other way (back to the hold point) fell 0.4 m
        # behind, caught up too hard and overshot 0.47 m into the wall zone (simulation). Brake until < 0.12 m/s
        t_b = time.monotonic()

        def brake():
            self.send()
            v = self.vel
            still = v is not None and time.monotonic() - v[0] < 0.3 and math.hypot(v[1], v[2]) < 0.12
            return False if (still and time.monotonic() - t_b > 0.15) or time.monotonic() - t_b > 1.0 else None
        self.run(1.2, brake)
        B2 = self.red_now()                   # aim at where the balloon is NOW (if it moved a little)
        if B2 is not None and 0.03 < np.linalg.norm(B2 - B) < 0.4:
            B = B2
        # from point A: a dash started where the previous attack ended (near the wall) was braked by the zone guard,
        # fell behind, then overshot (simulation). Away from A: back there first, fast, at the same height, but only
        # when it must: with room around the drone (margin + 35 cm) and the balloon >= 0.4 m away, dash from here
        # (the detour to A cost 3-4 s from detection to dash in the simulation)
        here, A = self.here(), self.point_a()
        direct = (self.roomy(here[0], here[1], 0.35) and np.linalg.norm(B[:2] - here[:2]) >= 0.4
                  and self.plan_dash(here, B)[0] is not None)
        if np.linalg.norm(here[:2] - A[:2]) > 0.25 and not direct:
            goal = np.array([A[0], A[1], here[2]])
            self.track(Quintic(here, goal, 0.5, 0.6, **self.qkw()), self.face, "to-A", settle=0.3, tol=0.15)
            B2 = self.red_now()
            if B2 is not None and 0.03 < np.linalg.norm(B2 - B) < 0.4:
                B = B2
        start = self.here()
        traj, end, u = self.plan_dash(start, B)
        if traj is None:
            self.say(f"  cannot attack: {end}")
            return False
        seen = f", {t_seen - self.red_first:.1f} s after it was first seen" if self.red_first else ""
        self.say(f"RED BALLOON at ({B[0]:+.2f}, {B[1]:+.2f}, {B[2]:.2f}) m: dash {traj.d:.2f} m in {traj.T:.1f} s, "
                 f"climbing {end[2] - start[2]:+.2f} m on the way{seen} ({self.visible(start, self.face)[0]} markers in view)")
        t_dash = time.monotonic()
        r = self.track(traj, self.face, "dash", settle=0.4, tol=0.15, zlead=self.z_lead)
        closest = self.closest_to(B, t_dash)
        # back along the same line to `before` m before the balloon centre (the side it came from)
        zt = end[2]
        back = np.array([B[0], B[1], zt]) - self.before * u
        if not self.roomy(back[0], back[1], 0.0):
            back = start
        self.track(Quintic(self.here(), back, 0.5, 0.6, **self.qkw()), self.face, "back", settle=0.5, tol=0.12)
        self.run(self.hold, lambda: self.send())
        moved = None
        after = self.red_now()
        if after is not None:
            moved = float(np.linalg.norm(after - B))
        contact = CAGE_R + self.balloon_r
        hit = closest < contact + 0.03 or (moved is not None and moved > 0.10)
        res = {"t_react": t_dash - t_seen, "t_dash": r["elapsed"] if r else float("nan"),
               "closest": closest, "blind": r["frozen"] if r else float("nan"), "moved": moved,
               "rms": r["rms"] if r else float("nan"), "hit": hit, "B": B}
        self.hunts.append(res)
        self.hit_at, self.hit_t = (B if hit else None), time.monotonic()
        self.red_first = None
        self.say(f"  {'HIT' if hit else 'MISSED'}: closest approach {closest * 100:.0f} cm from the balloon centre "
                 f"(contact below ~{contact * 100:.0f} cm), dash {res['t_dash']:.1f} s, "
                 f"{res['t_react']:.1f} s from detection to dash, blind {res['blind']:.1f} s, "
                 f"balloon moved {'?' if moved is None else f'{moved * 100:.0f} cm'}; now {self.before:.1f} m before it")
        return True

    def point_a(self):
        """The hold point now: standby x, y and the height of the last red balloon seen (follow_z)."""
        if self.tether and self.wait_pt is not None:
            return self.wait_pt.copy()
        return np.array([self.standby[0], self.standby[1], self.a_z if self.a_z is not None else self.standby[2]])

    def follow_red_height(self):
        """While holding: the hold point's height goes to the red balloon's height (inside the flight band) as soon
        as it is seen, so that the drone climbs while the balloon is being placed. True when it changed (> 8 cm):
        the hold is then re-planned to the new height."""
        if not self.follow_z:
            return False
        r = self.red_now()
        if r is None:
            return False
        z = min(max(r[2], self.z_lim[0]), self.z_lim[1] - 0.05)
        if abs(z - self.point_a()[2]) < 0.08:
            return False
        self.a_z = self.hold_z = z
        return True

    def vz_time(self, a, b):
        """Shortest duration of a minimum-jerk move from a to b whose vertical speed stays under dash_vz (the
        peak speed of a quintic is 15/8 of the mean)."""
        return max(0.6, 15.0 / 8.0 * abs(b[2] - a[2]) / self.dash_vz)

    def closest_to(self, B, t0):
        self.log_f.flush()
        best = 9.0
        with open(self.out / "tracking.csv") as f:
            for r in csv.DictReader(f):
                if float(r["t_steady"]) >= t0:
                    best = min(best, math.dist((float(r["x"]), float(r["y"]), float(r["z"])), B))
        return best


    # ---------------------------------------------------------------- tetherball
    def swing(self):
        """The hanging balloon's swing fitted to its last detections (SwingFit: where it is, will be, how far it
        swings), or None if not seen enough. At most one fit every 50 ms."""
        now = time.monotonic()
        if self._sw is not None and now - self._sw.t0 < 0.05:
            return self._sw
        self.learn_swing(now)
        sw = SwingFit(self.model.anchor, self.model.L, self.period(), self.tether_damping)
        if not sw.fit(self.raw, now):
            return None
        self._sw = sw
        return sw

    def learn_swing(self, now):
        """Once a second: the period and the damping of the swing, from the last 8 s of detections, when it swings
        enough and fits well (2 cm). Dec 7: 4.0-4.3 s for the 30 cm balloon on 1.74 m of string (2.6 s computed)."""
        if now - self._lp_t < 1.0:
            return
        self._lp_t = now
        r = learn_period(self.raw, now, self.model.anchor[:2])
        if r is None or r[2] > 0.025:
            return
        self.T_swing = 0.5 * self.period() + 0.5 * r[0]
        self.tether_damping = 0.5 * self.tether_damping + 0.5 * r[1]
        if self._T_said is None or abs(self.T_swing - self._T_said) > 0.2:
            self._T_said = self.T_swing
            self.say(f"  tetherball: the balloon swings back and forth in {self.T_swing:.1f} s (seen: "
                     f"{r[0]:.2f} s, fit {r[2] * 100:.0f} cm)")

    def period(self):
        return self.T_swing if self.T_swing else swing_period(self.model.L, self.tether_g)

    def seen_rate(self):
        now = time.monotonic()
        return sum(1 for e in self.raw if now - e[0] < 2.0) / 2.0

    def learn_anchor(self, B):
        """The balloon hangs still at B: the string goes from B straight up (to the ceiling, or `tether_length`),
        or to the anchor given by hand."""
        if self.anchor is not None:
            anchor = self.anchor
        else:
            L = self.tether_L if self.tether_L > 0 else self.ceiling - B[2]
            anchor = np.array([B[0], B[1], B[2] + L])
        L = float(np.linalg.norm(anchor - B))
        if self.model is not None and abs(self.model.L - L) > 0.05:
            self.T_swing = None   # another string: its period from tether_g again
        self.model = Tether(anchor, L, radius=self.balloon_r)
        self._sw = None
        self.say(f"  tetherball: string tied at ({anchor[0]:+.2f}, {anchor[1]:+.2f}, {anchor[2]:.2f}) m, {L:.2f} m "
                 f"to the balloon centre: it swings back and forth in {self.period():.1f} s (air balloon; learnt "
                 f"from its swing as it goes)")
        zc, zr = self.z_cap(), self.z_rest()
        self.say(f"  tetherball: balloon {2 * self.balloon_r * 100:.0f} cm, centre at rest {zr:.2f} m, string from "
                 f"{zr + self.balloon_r:.2f} m up: the drone flies at {self.z_safe():.2f} m, never above {zc:.2f} m near it "
                 f"(cage top {self.string_margin * 100:.0f} cm below the string)")
        if zc < self.z_lim[0]:
            self.say(f"  tetherball: TOO LOW for the flight band ({self.z_lim[0]:.2f}-{self.z_lim[1]:.2f} m): hang the "
                     f"balloon centre at {self.z_lim[0] - zc + zr:.2f} m or higher")
        A = np.array([self.standby[0], self.standby[1]])
        if np.linalg.norm(A - anchor[:2]) < self.cone_r():
            self.say(f"  tetherball: the hold point is {np.linalg.norm(A - anchor[:2]):.2f} m from the string: it stays "
                     f"at the low height there too")
        self.wait_pt = self.tether_start(B)
        self.hold_z = self.wait_pt[2]

    def free_beyond(self, B, d, s_max=1.3):
        """How far the flight zone is free beyond the balloon B in the direction d (unit, horizontal)."""
        for t in np.arange(0.05, s_max + 1e-6, 0.05):
            if not self.roomy(B[0] + t * d[0], B[1] + t * d[1], 0.0):
                return float(t - 0.05)
        return s_max

    def tether_start(self, B):
        """The point A of the tetherball: 0.9 m (else 0.75 m) from the balloon at rest, on the side that leaves
        the most free space BEHIND the balloon in the direction of the dash (at ~0.8 m/s the drone needs ~0.6 m
        to turn back: the fixed hold point dashed into the wall zone in the simulation), inside the zone with room,
        >= 3 markers in view, at the tetherball height. The fixed hold point if nothing better."""
        if self.tether_lane:
            ok = [i for i in range(len(self.lane)) if self.lane_ok(i, B)]
            if ok:
                return self.lane_point(ok[0], B)
            self.say(f"  lane: every lane point is too close to the string at ({B[0]:+.2f}, {B[1]:+.2f}): hang the "
                     f"balloon at its lane spot (logs/strike_lane_3d.html); waiting at the hold point")
            return np.array([self.standby[0], self.standby[1], self.z_safe()])
        best, A0 = None, np.array([self.standby[0], self.standby[1]])
        for D in (0.9, 0.75):
            for ang in np.radians(np.arange(0, 360, 20)):
                d = np.array([math.cos(ang), math.sin(ang)])        # dash direction: from A to the balloon
                A = B[:2] - D * d
                if not self.roomy(A[0], A[1], 0.35) or self.visible(np.array([A[0], A[1], self.z_safe()]), self.face)[0] < 3:
                    continue
                score = self.free_beyond(B, d) - 0.1 * float(np.linalg.norm(A - A0))   # room first, then near A
                if best is None or score > best[0]:
                    best = (score, A, d)
            if best is not None and best[0] >= 0.6:
                break
        if best is None:
            self.say("  tetherball: no good start point around the balloon: the hold point")
            return np.array([self.standby[0], self.standby[1], self.z_safe()])
        A, d = best[1], best[2]
        self.say(f"  tetherball: point A = ({A[0]:+.2f}, {A[1]:+.2f}) m, {np.linalg.norm(B[:2] - A):.2f} m from the "
                 f"balloon, dash heading {math.degrees(math.atan2(d[1], d[0])):+.0f} deg (map), "
                 f"{self.free_beyond(B, d):.2f} m free behind the balloon")
        return np.array([A[0], A[1], self.z_safe()])

    def lane_ok(self, i, B=None):
        """Lane point i far enough from the string: out of the balloon's reach (its largest swing + cage + 10 cm).
        Dec 8 17:12: the balloon hung at (+0.26, +1.63) instead of its lane spot: P2 was 0.20 m from it, the drone
        waited UNDER the balloon."""
        a = self.model.anchor if self.model is not None else B
        if a is None:
            return True
        d = float(np.linalg.norm(self.lane[i] - np.asarray(a)[:2]))
        if d < self.cone_r():
            self.say(f"  lane: P{i + 1} skipped, {d:.2f} m from the string (needs {self.cone_r():.2f} m)")
            return False
        return True

    def publish_lane(self, z, active=None):
        """RViz (/hunt/lane): the lane, its points (the current one yellow) and their names."""
        if self.pub_lane is None:
            return
        arr, now = MarkerArray(), self.get_clock().now().to_msg()

        def mk(i, kind):
            m = Marker()
            m.header.frame_id, m.header.stamp, m.ns, m.id, m.type, m.action = "map", now, "lane", i, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            return m
        line = mk(0, Marker.LINE_STRIP)
        line.scale.x = 0.03
        line.color.r, line.color.g, line.color.b, line.color.a = 0.15, 0.4, 0.95, 0.9
        line.points = [Point(x=float(q[0]), y=float(q[1]), z=float(z)) for q in self.lane]
        arr.markers.append(line)
        for i, q in enumerate(self.lane):
            s = mk(1 + i, Marker.SPHERE)
            s.pose.position = Point(x=float(q[0]), y=float(q[1]), z=float(z))
            s.scale.x = s.scale.y = s.scale.z = 0.10
            s.color.r, s.color.g, s.color.b, s.color.a = (1.0, 0.85, 0.1, 1.0) if i == active else (0.1, 0.3, 0.9, 1.0)
            arr.markers.append(s)
            t = mk(20 + i, Marker.TEXT_VIEW_FACING)
            t.pose.position = Point(x=float(q[0]), y=float(q[1]), z=float(z) + 0.15)
            t.scale.z = 0.10
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"P{i + 1}"
            arr.markers.append(t)
        self.pub_lane.publish(arr)

    def lane_point(self, i, B=None):
        """Lane mode: the waiting point P(i+1) at the tetherball height (and says where it is)."""
        self.lane_i = i
        P = np.array([self.lane[i][0], self.lane[i][1], self.z_safe()])
        self.publish_lane(P[2], i)
        n = self.visible(P, self.face)[0]
        d = f", balloon {np.linalg.norm(B[:2] - P[:2]):.2f} m away" if B is not None else ""
        warn = "" if self.roomy(P[0], P[1], 0.2) else " (close to the edge of the flight zone)"
        self.say(f"  lane: P{i + 1} = ({P[0]:+.2f}, {P[1]:+.2f}, {P[2]:.2f}) m, ~{n} markers in view{d}{warn}")
        return P

    def lane_next(self):
        """Lane mode, after an attack: the next point, back and forth along the lane (P1 P2 P3 P4 P3 P2 P1 ...)."""
        if len(self.lane) < 2:
            return
        i = self.lane_i
        for _ in range(2 * len(self.lane)):
            if not 0 <= i + self.lane_step < len(self.lane):
                self.lane_step = -self.lane_step
            i += self.lane_step
            if self.lane_ok(i):
                break
        else:
            return   # no other point far enough from the string: stay on this one
        if i == self.lane_i:
            return
        self.wait_pt = self.lane_point(i)
        self.hold_z = self.wait_pt[2]
        self._settled = None

    # ---- the string: never above its lowest point
    def z_rest(self):
        """Balloon centre at rest (straight below the anchor)."""
        return float(self.model.anchor[2] - self.model.L)

    def z_cap(self):
        """Highest drone centre near the string: its cage top `string_margin` below the top of the balloon at rest
        (the lowest the string ever gets: the balloon rises when it swings)."""
        return self.z_rest() + self.balloon_r - self.string_margin - CAGE_HALF_H

    def z_safe(self):
        """The tetherball flying height: the balloon centre at rest (+ tether_dz), never above z_cap, in the band."""
        return float(min(max(self.z_rest() + self.tether_dz, self.z_lim[0]), self.z_cap(), self.z_lim[1]))

    def cone_r(self):
        """Horizontal reach of the string from the anchor axis (largest swing seen, at least swing_max) + cage +
        10 cm: outside it the drone can be at any height."""
        return max(self.amp_seen, self.swing_max) + CAGE_R + 0.10

    def extra_check(self, traj):
        """Tetherball: no point of the trajectory near the string's cone above z_cap."""
        if not self.tether or self.model is None:
            return None
        a, cap, R = self.model.anchor, self.z_cap(), self.cone_r()
        leaving, last = True, 9.0   # starting in the forbidden part (above the cap near the string): accepted while
        for t in np.linspace(0.0, traj.T, 40):   # it gets out of it (lower, or farther), never deeper
            q = traj.at(t)[0]
            dh = math.hypot(q[0] - a[0], q[1] - a[1])
            if q[2] > cap + 0.01 and dh < R:
                bad = min(q[2] - cap, R - dh)
                if leaving and bad <= last + 0.005:
                    last = bad
                    continue
                return f"passes at {q[2]:.2f} m {dh:.2f} m from the string (above {cap:.2f} m there: the string)"
            leaving = False
        return None

    def tether_target(self, aim):
        """Where the drone aims for a balloon at `aim`: at its centre or a little above (tether_dz), never above z_cap (the
        string). None + why if it would have to be lower than that by more than hit_dz (the balloon high in its swing):
        the hit would then throw the balloon up."""
        z = min(aim[2] + self.tether_dz, self.z_cap())
        # between tether_dz and tether_dz - hit_dz from the centre: the cage hits the side of the balloon
        if z < aim[2] + self.tether_dz - self.hit_dz:
            return None, (f"balloon at {aim[2]:.2f} m there in its swing, the drone may go up to {self.z_cap():.2f} m "
                          f"(string): the hit would push it up, waiting for a lower meeting point")
        if z < self.z_lim[0] - 0.02:
            return None, f"balloon too low: the drone would fly at {z:.2f} m, below the band ({self.z_lim[0]:.2f} m)"
        return np.array([aim[0], aim[1], z]), None

    def still(self, tol=0.05):
        """True if the balloon hangs still: its detections of the last 2 s all within `tol` of their mean (a
        stable median is not enough: half a slow swing can look stable)."""
        now = time.monotonic()
        P = np.array([e[1:] for e in self.raw if now - e[0] < 2.0])
        return len(P) >= 6 and float(np.max(np.linalg.norm(P - P.mean(axis=0), axis=1))) < tol   # ~4.5 detections/s

    def swing_centre(self):
        """The balloon already swinging (not still): where it hangs at rest, from 3 s of detections: the middle of
        its swing horizontally (it swings around the point below the anchor) and its lowest height (it passes
        there at the bottom of each swing). None if fewer than 3 s seen or it moves too much (> 0.5 m: carried)."""
        now = time.monotonic()
        W = 4.0   # ~ one period of the real balloon (4.1 s): the mean of a whole swing is its middle
        P = np.array([e[1:] for e in self.raw if now - e[0] < W])
        if len(P) < 10 or now - min(e[0] for e in self.raw if now - e[0] < W) < W - 0.3:   # ~4.5 detections/s
            return None
        c = P[:, :2].mean(axis=0)
        if float(np.max(np.linalg.norm(P[:, :2] - c, axis=1))) > 0.5:
            return None
        return np.array([c[0], c[1], float(np.percentile(P[:, 2], 5))])

    def amplitude(self):
        """Horizontal swing now: the largest offset from the point below the anchor of the fitted swing (one
        detection off does not count, as it did with the farthest detection)."""
        sw = self.swing()
        if sw is None:
            return None
        amp = sw.amplitude()
        self.amp_seen = max(self.amp_seen, amp)
        return amp

    def plan_intercept(self, start):
        """Aim at where the swinging balloon will be when the drone gets there: its fitted swing run forward (Nix's
        pendulum with g = 9.81 swung 1.6 x too fast for the real air balloon); the meeting time is iterated.
        (traj, end, u, plan) or (None, reason, None, None); plan: the aim point and the predicted path."""
        sw = self.swing()
        if sw is None:
            return None, (f"not seen steadily by the external camera ({self.seen_rate():.1f} detections/s)"), None, None
        if sw.rms > 0.05:
            return None, f"not swinging regularly (fit off by {sw.rms * 100:.0f} cm: pushed, or just hit)", None, None
        t0 = sw.t0
        at = sw.at   # the fitted damped swing run forward (Dec 7: 5 cm median error 2.2 s ahead on the real balloon)
        # the meeting time, iterated on a plain dash (no safety checks: plan_dash shortens its end until it is safe,
        # ~10 checked trajectories a call; 5 such calls every 0.2 s kept the mission too busy to read the camera in
        # the simulation): then ONE checked dash to the final meeting point
        tic = time.monotonic()
        t_meet = self.lead
        kw = self.qkw()
        for _ in range(5):
            aim = at(t_meet)
            goal, why = self.tether_target(aim)
            if goal is None:
                return None, why, None, None
            u = np.array([goal[0] - start[0], goal[1] - start[1], 0.0])
            u = u / max(np.linalg.norm(u), 1e-6)
            end = goal + self.through * u
            traj = Quintic(start, end, self.v_max, self.a_max, t_min=self.vz_time(start, end), **kw)
            ts = np.linspace(0.0, traj.T, 40)
            t_meet = self.lead + ts[int(np.argmin([np.linalg.norm(traj.at(t)[0] - goal) for t in ts]))]
        aim = at(t_meet)
        goal, why = self.tether_target(aim)
        if goal is None:
            return None, why, None, None
        traj, end, u = self.plan_dash(start, goal)
        if traj is None:
            return None, end, None, None
        problem = self.extra_check(traj)
        if problem:
            return None, f"dash {problem}", None, None
        dt = time.monotonic() - tic
        if dt > 0.15:
            self.wait_reason(f"tetherball: planning took {dt:.2f} s (slow: the camera is read less often)")
        return traj, end, u, {"aim": aim, "at": at, "t0": t0, "t_meet": t_meet}

    def tether_learn(self):
        """At the start: where the string hangs, from the balloon seen by the external camera (still, or swinging
        for 4 s), waiting up to 5 s for it. True if known (then point A is known)."""
        t0 = time.monotonic()
        while self.model is None and time.monotonic() - t0 < 5.0:
            B = self.red_stable() if self.still() else None
            if B is None:
                B = self.swing_centre()
            if B is not None:
                self.learn_anchor(B)
                break
            self.run(0.25, lambda: (self.send(), None)[1])
        return self.model is not None

    def tether_ready(self):
        """A hit possible now? (at most 5 checks a second)"""
        now = time.monotonic()
        if now - self._ready_t < 0.2:
            return self._ready
        self._ready_t, self._ready = now, False
        B = self.red_stable() if self.still() else None
        if self.model is None:
            if B is None:
                B = self.swing_centre()
            if B is None:
                self.wait_reason("tetherball: watching the balloon (3 s) to find where its string hangs")
                return False
            self.learn_anchor(B)
        elif B is not None and self.anchor is None and np.linalg.norm(B[:2] - self.model.anchor[:2]) > 0.15:
            self.say("  tetherball: the balloon hangs still somewhere else: string moved")
            self.learn_anchor(B)
        W = self.wait_pt if self.wait_pt is not None else self.standby
        low = self.pose_age() < 0.3 and np.linalg.norm(self.here()[:2] - W[:2]) < 0.25 and self.here()[2] - W[2] < -self.settle_z
        if not low:
            self._low_since = None
        elif self._low_since is None:
            self._low_since = now
        elif now - self._low_since > self.stuck_low_t and self.stuck_low is None:
            h = self.tel.get("h")
            self.stuck_low = (f"the drone stays {100 * (W[2] - self.here()[2]):.0f} cm under the waiting point "
                              f"({self.here()[2]:.2f} m instead of {W[2]:.2f} m) for {self.stuck_low_t:.0f} s although "
                              f"it is told to climb: the Tello does not climb any more"
                              + (f" (its own height reading says {h / 100:.2f} m)" if isinstance(h, (int, float)) else "")
                              + ". Landing: take off again to go on.")
        if self.pose_age() > 0.3 or np.linalg.norm(self.here()[:2] - W[:2]) > 0.15 or abs(self.here()[2] - W[2]) > 0.12:
            self._settled = None
            return False   # not at the waiting point (on its way to it)
        # settled? (19:14: attack 1 started while still descending to A and passed under the balloon, attack 2 while
        # arriving at A at speed)
        # MEDIANS over the last settle_t s (one sample per check, 5 a second): a marker correction makes the EKF jump
        # (1.6 m/s spikes on 19:14), one spike must not reset the wait
        v = self.vel
        if v is None or now - v[0] > 0.3:
            self._settled = None
            self.wait_reason("tetherball: settling at the waiting point (no EKF velocity)")
            return False
        if self._settled is None:
            self._settled = []
        self._settled = [s for s in self._settled if now - s[0] <= self.settle_t] + [
            (now, math.hypot(v[1], v[2]), v[3], self.here()[2] - W[2])]
        S = np.array(self._settled)
        vh, vz, dz = float(np.median(S[:, 1])), float(np.median(S[:, 2])), float(np.median(S[:, 3]))
        if vh > self.settle_v:   # (no numbers in the text: wait_reason repeats a changed text at once)
            why = f"still moving faster than {self.settle_v:.2f} m/s"
        elif abs(vz) > self.settle_vz:
            why = f"still {'climbing' if vz > 0 else 'descending'}"
        elif abs(dz) > self.settle_z:
            why = f"more than {self.settle_z * 100:.0f} cm too {'high' if dz > 0 else 'low'}"
        else:
            why = None
        if why is not None:
            self.wait_reason(f"tetherball: settling at the waiting point ({why})")
            return False
        if now - S[0, 0] < self.settle_t - 0.25 or len(S) < 2:   # (5 checks a second: 0.4 s = 2-3 samples)
            return False   # not watched long enough yet
        if self.z_cap() < self.z_lim[0]:
            self.wait_reason(f"tetherball: balloon hangs too low (the drone would have to fly under "
                             f"{self.z_cap():.2f} m to stay below the string)")
            return False
        amp = self.amplitude()
        if amp is None:
            self.wait_reason(f"tetherball: not seen steadily by the external camera ({self.seen_rate():.1f} detections/s)")
            return False
        # sides mode: no wait for the balloon to calm down, only while it could swing into the drone where it is
        calm = min(self.swing_wild, self.reach_ok(W)) if self.tether_sides else self.swing_max
        if amp > calm:
            self.wait_reason(f"tetherball: swinging {amp * 100:.0f} cm, waiting until below {calm * 100:.0f} cm "
                             f"(it could reach the drone where it is)" if self.tether_sides else
                             f"tetherball: swinging {amp * 100:.0f} cm, waiting until below {calm * 100:.0f} cm")
            return False
        traj, why, _, _ = self.plan_intercept(self.here())
        if traj is None:
            self.wait_reason(f"tetherball: {why}")
            return False
        self._ready = True
        return True

    def tether_attack(self):
        """One hit on the hanging balloon, then straight back to the hold point. True when a dash was flown."""
        t_seen = time.monotonic()
        start = self.here()
        amp = self.amplitude() or 0.0
        traj, end, u, plan = self.plan_intercept(start)
        if traj is None:
            self.wait_reason(f"cannot attack: {end}")   # (at most every few seconds, not at every try)
            return False
        aim = plan["aim"]
        self.say(f"TETHERBALL: balloon swinging {amp * 100:.0f} cm, aiming at ({aim[0]:+.2f}, {aim[1]:+.2f}, "
                 f"{aim[2]:.2f}) m, where it will be in {plan['t_meet']:.1f} s: dash {traj.d:.2f} m in {traj.T:.1f} s "
                 f"({self.visible(start, self.face)[0]} markers in view)")
        t_dash = time.monotonic()
        # no settling at the end (the balloon would stick to a hovering cage), and not even the end of the dash: at
        # the balloon the drone BRAKES IN REVERSE and goes back (Dec 7 22:58: the end of the dash was only noticed
        # 0.5 s late, the EKF lagging behind the hit, and a zero command let the Tello glide 1 m on, into the wall)
        goal = plan["aim"]   # the meeting point (end may have been pulled back by plan_dash, near a wall)
        uh = np.array([u[0], u[1]]) / max(math.hypot(u[0], u[1]), 1e-6)
        # reference time at which the trajectory reaches the balloon centre
        ts = np.linspace(0.0, traj.T, 200)
        t_ref_hit = next((t for t in ts if float(np.dot(traj.at(t)[0][:2] - goal[:2], uh)) >= 0.0), traj.T)
        why = {"w": "end of the dash"}

        def at_balloon():
            # 1. the drone, brake_lead s ahead, at the balloon centre: it goes on that far anyway during its delay, so
            # it still hits (the cage touches ~0.25 m before the centre) and stops soon after. Its speed along the
            # dash clipped to 1.2 v_max (EKF spikes up to 1.6 m/s at 22:58 would brake before the contact)
            v = self.vel
            if self.pose_age() < 0.3:
                p = self.here()[:2]
                if v is not None and time.monotonic() - v[0] < 0.3:
                    vu = min(max(float(np.dot([v[1], v[2]], uh)), 0.0), 1.2 * self.v_max)
                    p = p + self.brake_lead * vu * uh
                if float(np.dot(p - goal[:2], uh)) >= 0.0:
                    why["w"] = "drone at the balloon"
                    return True
            # 2. the clock: the reference has been there for 0.1 s (the pose lags during a hit: 22:58); with a FRESH
            # pose 0.6 s (Dec 8 sim, short dashes from 0.7-0.9 m: the drone still 30-35 cm behind its reference
            # braked there, 2 misses in 4; check 1 brakes it when it really gets there)
            if self.track_t >= t_ref_hit + (0.6 if self.pose_age() < 0.3 else 0.1):
                why["w"] = "time of the meeting"
                return True
            # 3. the external camera: the balloon left its predicted path (hit) AND the drone is touching it where it
            # is SEEN (Dec 8 sim: right after a hit the swing is badly predicted, > 10 cm off with the drone still 0.4 m
            # away: braked at 0.15 m/s, 3 misses in 11)
            for e in self.raw[-3:]:
                if e[0] > t_dash + 0.3 and math.dist(e[1:], plan["at"](e[0] - plan["t0"])) > 0.10 \
                        and math.dist(self.here()[:2], e[1:3]) < CAGE_R + self.balloon_r + 0.10:
                    why["w"] = "balloon pushed (external camera)"
                    return True
            return False
        r = self.track(traj, self.face, "dash", settle=0.0, tol=9.0, stop=at_balloon,
                       govern=(self.gov_e0, self.gov_e1, self.gov_max), v_cap=self.v_cap)
        # reverse brake only after a real dash still moving forward: not when it was refused (r None), not after the
        # markers were lost (abandon: the drone flew back blind towards the pad, "backwards along the dash" means
        # nothing there), not after the spin guard stopped it (already hovering, turned back)
        v = self.vel
        vu = float(np.dot([v[1], v[2]], uh)) if v is not None and time.monotonic() - v[0] < 0.3 else 0.0
        if r is not None and not self.abandon and (why["w"] != "end of the dash" or vu > 0.15):
            self.reverse_brake(uh, why["w"], r)
        elif r is not None:
            self.say(f"  no reverse brake ({'markers were lost' if self.abandon else f'not moving forward: {vu:+.2f} m/s'})")
        self._settled = None
        # closest approach to the balloon as predicted (without the hit), along the logged track
        self.log_f.flush()
        closest, t_close = 9.0, t_dash
        with open(self.out / "tracking.csv") as f:
            for row in csv.DictReader(f):
                ts = float(row["t_steady"])
                if ts >= t_dash:
                    d = math.dist((float(row["x"]), float(row["y"]), float(row["z"])), plan["at"](ts - plan["t0"]))
                    if d < closest:
                        closest, t_close = d, ts
        # out: 90 deg to the side around the string (tether_sides), or back to the hold point, at the low height
        # (below the lowest point of the string): the next attack starts from there, in the balloon's momentum
        self.tether_exit(np.array([aim[0] - start[0], aim[1] - start[1]]))
        # did the balloon leave its predicted path in the second after the contact?
        dev = [math.dist(e[1:], plan["at"](e[0] - plan["t0"])) for e in self.raw if t_close + 0.2 <= e[0] <= t_close + 1.2]
        moved = max(dev) if len(dev) >= 3 else None
        contact = CAGE_R + self.balloon_r
        hit = closest < contact + 0.03 or (moved is not None and moved > 0.10)
        res = {"t_react": t_dash - t_seen, "t_dash": r["elapsed"] if r else float("nan"),
               "closest": closest, "blind": r["frozen"] if r else float("nan"), "moved": moved,
               "rms": r["rms"] if r else float("nan"), "hit": hit, "B": aim}
        self.hunts.append(res)
        hits = sum(h["hit"] for h in self.hunts)
        self.say(f"  {'HIT' if hit else 'MISSED'} ({hits} hits / {len(self.hunts)}): closest approach "
                 f"{closest * 100:.0f} cm from the predicted balloon (contact below ~{contact * 100:.0f} cm), balloon "
                 f"{'?' if moved is None else f'{moved * 100:.0f} cm'} off its predicted path, dash {res['t_dash']:.1f} s, "
                 f"blind {res['blind']:.1f} s; now at ({self.wait_pt[0]:+.2f}, {self.wait_pt[1]:+.2f}, {self.wait_pt[2]:.2f})")
        return True   # (lane: the exit already flew to the next point)

    def reverse_brake(self, uh, why, r):
        """Right after the hit: full stick BACKWARDS along the dash (uh, map), at least brake_min s (the Tello's
        delay), until the EKF says it already moves AWAY at brake_away m/s, brake_max s at most. Then the way back.
        (A zero command only lets the driver's hold stop it where it would stop by itself: 1 m on, 22:58.)"""
        t_b = time.monotonic()
        v0 = self.vel
        vu0 = float(np.dot([v0[1], v0[2]], uh)) if v0 is not None and t_b - v0[0] < 0.3 else float("nan")

        def step():
            dt = time.monotonic() - t_b
            v = self.vel
            vu = float(np.dot([v[1], v[2]], uh)) if v is not None and time.monotonic() - v[0] < 0.3 else None
            if dt > self.brake_max or (dt > self.brake_min and vu is not None and vu < -self.brake_away):
                return False
            yaw = self.yaw_estimate()
            yaw = self.face if yaw is None else yaw
            c, s = math.cos(yaw), math.sin(yaw)
            bf, bl = (c * -uh[0] + s * -uh[1]) / self.K_body[0], (-s * -uh[0] + c * -uh[1]) / self.K_body[1]
            n = max(math.hypot(bf, bl), 1e-6)
            wz = max(-0.5, min(0.5, self.kp_yaw * wrap(self.face - yaw)))
            # blind: the pose may be lost during the hit; the way back is the free way the drone came
            self.send(self.brake_u * bf / n, self.brake_u * bl / n, 0.0, wz, blind=True)
            if self.pose is not None:   # logged too: the closest approach to the balloon is often reached here
                _, x, y, z, _ = self.pose
                self.log.writerow([f"{time.time():.3f}", "brake", f"{x:.3f}", f"{y:.3f}", f"{z:.3f}", f"{x:.3f}",
                                   f"{y:.3f}", f"{z:.3f}", "0.000", "0.000", f"{time.monotonic():.3f}"])
            return None
        self.run(self.brake_max + 0.2, step, search_on_loss=False)
        v = self.vel
        vu = float(np.dot([v[1], v[2]], uh)) if v is not None and time.monotonic() - v[0] < 0.3 else float("nan")
        self.say(f"  reverse brake ({why}): {vu0:+.2f} -> {vu:+.2f} m/s along the dash in "
                 f"{time.monotonic() - t_b:.2f} s" + (f" (reference slowed {r['delay']:.2f} s)" if r else ""))

    def side_point(self, u, sign):
        """The waiting point 90 deg to the side of the attack direction u (left for sign +1), `side_r` from the
        string, at the tetherball height; None + why if it is not a good place."""
        n = float(np.linalg.norm(u))
        if n < 1e-3:
            return None, "no direction"
        u = u / n
        d = np.array([-u[1], u[0]]) * sign
        # as far from the string as the room allows (1.0 m down to 0.55 m): the farther, the larger the swing the
        # drone can wait through (tether_ready waits while the balloon could reach it there)
        a = self.model.anchor
        why = "too close to the walls / outside the flight zone"
        for R in ([self.side_r] if self.side_r > 0 else np.arange(1.0, 0.549, -0.05)):
            P = np.array([a[0] + R * d[0], a[1] + R * d[1], self.z_safe()])
            if not self.roomy(P[0], P[1], 0.2):
                continue
            n_mk = self.visible(P, self.face)[0]
            if n_mk < 3:
                why = f"only {n_mk} markers in view from there"
                continue
            return P, None
        return None, why

    def reach_ok(self, W):
        """Largest swing the drone can wait through at W: the balloon (radius) and the cage must not meet."""
        return float(np.linalg.norm(W[:2] - self.model.anchor[:2])) - self.balloon_r - CAGE_R - 0.05

    def tether_exit(self, u):
        """After a dash: to the side point (this way round, else the other way), else the hold point; low."""
        here = self.here()
        targets = []
        if self.tether_sides:
            for sign in (self.side_sign, -self.side_sign):
                P, why = self.side_point(u, sign)
                if P is not None:
                    targets.append((P, sign, f"90 deg {'left' if sign > 0 else 'right'}"))
                else:
                    self.say(f"  side {'left' if sign > 0 else 'right'}: {why}")
        if self.tether_lane:
            # lane: STRAIGHT to the next point (Dec 8 18:36: back to the point the dash started from, 3-5 s, then on
            # to the next one at 0.3 m/s and settle, 6-13 s: 16 s a strike for 3 s of dash and brake); the point the
            # dash started from if that way is refused
            i0, P0 = self.lane_i, self.wait_pt
            self.lane_next()
            if self.lane_i != i0:
                targets.append((self.wait_pt, self.side_sign, f"lane point P{self.lane_i + 1}"))
            targets.append((P0, self.side_sign, f"lane point P{i0 + 1}"))
        else:
            targets.append((self.wait_pt if not self.tether_sides else np.array([self.standby[0], self.standby[1],
                                                                                  self.z_safe()]), self.side_sign,
                            "hold point"))
        for P, sign, name in targets:
            v, a = (self.tether_back_v, self.tether_back_a) if name == "hold point" or name.startswith("lane") else (0.5, 0.5)
            traj = Quintic(here, P, v, a, t_min=self.vz_time(here, P), **self.qkw())
            problem = check(traj, self.zone, clearance, self.z_lim) or self.extra_check(traj)
            if problem:
                self.say(f"  out to the {name}: {problem}")
                continue
            self.say(f"  out to the {name}: ({P[0]:+.2f}, {P[1]:+.2f}, {P[2]:.2f}) m")
            self.side_sign = sign
            if self.tether_lane and P is not self.wait_pt:   # the next point refused: back where the dash started
                self.lane_i = int(name[len("lane point P"):]) - 1
                self.hold_z = P[2]
                self.publish_lane(P[2], self.lane_i)
            self.wait_pt = P
            self.track(traj, self.face, "out", settle=0.5, tol=0.12)
            return
        if self.tether_sides:
            self.wait_pt = np.array([self.standby[0], self.standby[1], self.z_safe()])
        self.say("  no way out found: hovering here (the hold continues towards point A)")

    # ---------------------------------------------------------------- chase (thrown balloon)
    def chase_ready(self):
        """A thrown balloon: seen moving faster than `chase_speed`, the drone at its hold point."""
        now = time.monotonic()
        if now - self._ready_t < 0.1:
            return self._ready
        self._ready_t, self._ready = now, False
        if self.pose_age() > 0.3 or np.linalg.norm(self.here() - self.standby) > 0.25:
            return False
        st = fit_motion(self.raw, now, window=0.5)
        if st is None:
            self.wait_reason("chase: no balloon seen by the external camera")
            return False
        if np.linalg.norm(st[1]) < self.chase_speed:
            self.wait_reason("chase: the balloon does not move, throw it")
            return False
        self._ready = True
        return True

    def chase_target(self):
        """(aim, balloon) or None: the balloon now (fitted to its last detections) + chase_lead s of its velocity,
        height brought into the flight band, pulled back towards the hold point until it is in the free space."""
        st = fit_motion(self.raw, time.monotonic(), window=0.5)
        if st is None:
            return None
        p, v = st
        q = p + v * self.chase_lead
        q[2] = min(max(q[2], self.z_lim[0]), self.z_lim[1])
        for k in range(11):
            r = q + (self.standby - q) * k / 10
            if self.roomy(r[0], r[1], 0.0):
                return r, p
        return None

    def chase_attack(self):
        """Chase the thrown balloon (velocity towards it, re-aimed at 20 Hz), then back to the hold point."""
        t0 = time.monotonic()
        contact = CAGE_R + self.balloon_r
        res = {"closest": 9.0, "why": "time out", "B": self.here()}
        self.say("CHASE: the balloon was thrown, going for it")

        def step():
            if time.monotonic() - t0 > self.chase_time:
                return False
            if self.pose_age() > 0.6:
                self.lost_step()
                return None
            tg = self.chase_target()
            if tg is None:
                res["why"] = "balloon lost"
                return False
            q, b = tg
            _, x, y, z, yaw = self.pose
            here = np.array([x, y, z])
            d_b = float(np.linalg.norm(b - here))
            if d_b < res["closest"]:
                res["closest"], res["B"] = d_b, b
            if d_b < contact:
                res["why"] = "contact"
                return False
            if b[2] < self.z_lim[0] - 0.4:
                res["why"] = f"balloon at {b[2]:.2f} m, below the flight band"
                return False
            e = q - here
            dh = math.hypot(e[0], e[1])
            sp = min(self.v_max, 1.2 * dh)                     # slows down in the last ~0.6 m
            vx, vy = (e[0] / dh * sp, e[1] / dh * sp) if dh > 0.02 else (0.0, 0.0)
            c, s = math.cos(yaw), math.sin(yaw)
            bf, bl = (c * vx + s * vy) / self.K_body[0], (-s * vx + c * vy) / self.K_body[1]   # model inversion
            n = math.hypot(bf, bl)
            if n > self.u_max:
                bf, bl = bf * self.u_max / n, bl * self.u_max / n
            uz = max(-0.4, min(0.4, self.kp_z * e[2]))
            wz = max(-0.8, min(0.8, self.kp_yaw * wrap(self.face - yaw)))
            self.send(bf, bl, uz, wz)
            self.log.writerow([f"{time.time():.3f}", "chase", *(f"{v:.3f}" for v in q), f"{x:.3f}", f"{y:.3f}",
                               f"{z:.3f}", f"{vx:.3f}", f"{vy:.3f}", f"{time.monotonic():.3f}"])
            return None
        self.run(self.chase_time + 1.0, step, search_on_loss=False)
        self.send()
        hit = res["closest"] < contact + 0.03
        self.hunts.append({"t_react": 0.0, "t_dash": time.monotonic() - t0, "closest": res["closest"], "blind": 0.0,
                           "moved": None, "rms": float("nan"), "hit": hit, "B": res["B"]})
        hits = sum(h["hit"] for h in self.hunts)
        self.say(f"  {'HIT' if hit else 'MISSED'} ({hits} hits / {len(self.hunts)}): chase ended ({res['why']}) after "
                 f"{time.monotonic() - t0:.1f} s, closest {res['closest'] * 100:.0f} cm from the balloon centre "
                 f"(contact below ~{contact * 100:.0f} cm); back to the hold point")
        self.track(Quintic(self.here(), self.standby, 0.4, 0.5, **self.qkw()), self.face, "back", settle=0.5, tol=0.12)
        return True

    # ---------------------------------------------------------------- mission
    def main(self):
        self.prepare()
        if not self.zone:
            raise Abort("no flight zone (config/flight_zone_band.yaml): the hunt needs the free space")
        if self.standby is None:
            raise Abort("takeoff pad unknown (config/home.yaml, tools/set_home.py): no hold point")
        if self.lane_tour:
            self.face_wall()
            self.tour()
            self.return_home()
            self.say("Done: landing.")
            return
        if self.tether and self.tether_learn():
            # the balloon seen from the pad: turn there, then straight to point A (Dec 7: forward to the usual hold
            # point first, turn, then back towards the balloon: it looked like it did not know where to go)
            self.face_wall()
        else:
            self.forward_to_hold()
            self.face_wall()
        while self.wait_for_red():
            if self.attack():   # an attack refused at the last moment: hold on
                hits = sum(h["hit"] for h in self.hunts)
                if self.tether and self.tether_hits and hits >= self.tether_hits:
                    self.say(f"{hits} hits: that was the last one (tether_hits).")
                    break
                if not self.repeat:
                    break
        self.summary()
        self.return_home()
        self.say("Done: landing.")

    def tour(self):
        """lane_tour: fly the lane P1 -> P4 -> P1 (tour_laps times), hold tour_hold s at each point, and report the
        markers really seen there and on the way (/aruco/ids), facing the corner all along."""
        z = self.standby[2]
        self.publish_lane(z)
        n = len(self.lane)
        seq = ([*range(n), *range(n - 2, 0, -1)] * max(1, self.tour_laps)) + [0]
        self.say(f"LANE TOUR: {n} points, {self.tour_laps} laps at {z:.2f} m, {self.tour_hold:.0f} s at each point, "
                 f"{self.tour_v:.1f} m/s, heading {math.degrees(self.face):.0f} deg (no balloon)")
        stats = {i: [] for i in range(n)}
        rows = ["point,x,y,seen_min,seen_median,seen_max,way_min,ids"]
        prev = None
        for i in seq:
            P = np.array([self.lane[i][0], self.lane[i][1], z])
            self.publish_lane(z, i)
            way, hold, ids = [], [], set()

            def rec(buf):
                seen = self.ids_now()
                if seen is not None:
                    buf.append(len(seen))
                    ids.update(seen)
                return False
            here = self.here()
            self.track(Quintic(here, P, self.tour_v, 0.4, **self.qkw()), self.face, f"lane-P{i + 1}", settle=3.0,
                       tol=0.06, stop=lambda: rec(way))   # (sim: ended at 8 cm still gliding, held 10-20 cm off)
            if self.refused:
                self.say(f"  P{i + 1}: refused ({self.refused}), next point")
                continue
            self.track(Quintic(P, P, **self.qkw()), self.face, "lane-hold", settle=self.tour_hold, tol=0.0,
                       stop=lambda: rec(hold))
            model = self.visible(P, self.face)[0]
            if hold:
                q = (min(hold), float(np.median(hold)), max(hold))
                txt = f"markers seen {q[0]}-{q[2]} (median {q[1]:.0f}; model ~{model})"
            else:
                q = None
                txt = f"no marker detections received (/aruco/ids); model ~{model}"
            on_way = f", on the way from P{prev + 1}: at least {min(way)}" if way and prev is not None else ""
            e = math.hypot(self.here()[0] - P[0], self.here()[1] - P[1])
            self.say(f"  P{i + 1} ({P[0]:+.2f}, {P[1]:+.2f}): {txt}{on_way}, {e * 100:.0f} cm from the point "
                     f"[{' '.join(sorted(ids, key=lambda v: int(v) if v.isdigit() else 999))}]")
            stats[i] += hold
            rows.append(f"P{i + 1},{P[0]:.2f},{P[1]:.2f},{q[0] if q else ''},{q[1] if q else ''},{q[2] if q else ''},"
                        f"{min(way) if way else ''},{' '.join(sorted(ids))}")
            (self.out / "lane_tour.csv").write_text("\n".join(rows) + "\n")   # at each point: a stop keeps it
            prev = i
        lines = []
        for i in range(n):
            h = stats[i]
            lines.append(f"P{i + 1}: " + (f"{min(h)}-{max(h)} markers (median {float(np.median(h)):.0f})" if h
                                         else "no detections"))
        self.say("LANE TOUR done: " + ", ".join(lines) + " (lane_tour.csv)")

    def summary(self):
        if not self.hunts:
            return
        lines = ["hit,closest_cm,react_s,dash_s,blind_s,moved_cm,rms_cm,x,y,z"]
        for h in self.hunts:
            mv = "" if h["moved"] is None else f"{h['moved'] * 100:.0f}"
            lines.append(f"{int(h['hit'])},{h['closest'] * 100:.0f},{h['t_react']:.2f},{h['t_dash']:.2f},"
                         f"{h['blind']:.2f},{mv},{h['rms'] * 100:.0f},{h['B'][0]:.2f},{h['B'][1]:.2f},{h['B'][2]:.2f}")
        (self.out / "hunts.csv").write_text("\n".join(lines) + "\n")
        self.say("Hunts:\n  " + "\n  ".join(lines))


def main():
    run(Hunt)


if __name__ == "__main__":
    main()
