"""The Tello's identified response: the ONE place where the model lives (EKF, driver safety chain, missions, fake drone).

WITH THE PROTECTIVE CAGE (the drone always flies with it): the cage adds weight and drag, so the drone is slower for
the same command (K 0.66-0.83 instead of ~1.15 without it) and drains its battery faster. Flying without the cage
needs a new identification + validation flight (tello_step_test, then schedule:=valid).

Per axis, from the velocity command u we send to the velocity v the drone reaches (its own flight controller
included):  tau dv/dt = K u(t - L) - v,  L = L_U (command side) + L_V (video side, command -> marker pose).

Identification flight step_20261113_180041 (tello_step_test v2, 6 doublets per horizontal axis), validated on a
separate flight (stepval_20261113_181035): fit 81 % forward / 67 % left / 87 % yaw, against 48 / 54 / 30 % for the
previous model (K 1.15, tau 0.55, L 0.50, identified Nov 11 with a marker map 6 % too large and 2 doublets).
  forward x: K 0.66, L + tau 0.73 s      left y: K 0.83, L + tau 0.85 s      yaw: K 1.00, L 0.20 s, tau ~0
L and tau trade off (only their sum is well determined), so one tau for both horizontal axes and L_U chosen to keep
the measured L + tau. The vertical axis could not be identified yet (the Tello ignored the small up/down doublets):
the previous values are kept for it.

RE-IDENTIFIED Dec 7 on the hunt flights themselves (Dec 4, 5 and 7: dashes, returns, holds; scratchpad ident2.py):
camera positions across the video gaps, 3 s windows, K linear, drift fitted per window. Trained on 4 flights
(189 windows), tested on 3 others (85 windows): position error 1.85 cm vs 2.87 cm for the Nov 13 model. The drone
is much slower to settle than the short doublets showed: tau 0.85 s (not 0.25) with a larger K (1.40 / 1.33). It
accelerates more gently, then keeps going: Dec 7 it slid ~1 m past its targets, the filter (tau 0.25: "it stops
at once") rejected the true poses in a video gap. tau 0.70-1.2 fit about as well (K grows with tau): the middle.
Drift (zero command): median 0.12 m/s, 10 % of the windows above 0.3 m/s (ekf_core d_max 0.25).
Nov 13 values: K_X 0.66, K_Y 0.83, TAU_XY 0.25 (L_U, L_V unchanged).
"""
K_X = 1.40        # forward: real speed / commanded speed (steady state)
K_Y = 1.33        # left
TAU_XY = 0.85     # s, horizontal time constant
L_V = 0.20        # s, image taken -> marker pose (video + detection)
L_U = 0.35        # s, command -> motion (L_U + L_V = 0.55 s: the delay fitted Dec 7)
# vertical, Dec 7 (13:54 and 14:52 flights, climbs against rc_sent): no motion for |u| < Z_DEAD, then
# vz = K_Z (|u| - Z_DEAD) sign(u)  (+0.12 m/s at u 0.32, -0.15 m/s at -0.34). Was K_Z 0.9 without dead zone: with
# the larger vertical commands of the hunt the EKF height then swung +-0.4 m around the true one (simulation)
K_Z, TAU_Z = 0.5, 0.45
Z_DEAD = 0.12
K_W = 1.0         # yaw rate
K_MEAN = (K_X + K_Y) / 2
MASS = 0.09209    # kg: the drone as it flies (weighed Dec 5: 92.09 g); the balloon impact model uses it
