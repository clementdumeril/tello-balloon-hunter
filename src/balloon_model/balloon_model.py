
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

"""READ THIS FIRST: This script simulates a tethered balloon as a nonlinear spherical pendulum with aerodynamic drag. It can run in two modes:
1. Offline simulation with a synthetic drone impact example, producing plots and optionally a GIF or MP4 animation.
2. Live ROS simulation that subscribes to /ekf/pose and /ekf/velocity topics to detect real-time drone-balloon collisions.

terminal command for running version 1: 
src/balloon_model/balloon_model.py --multi-hit 3 --equilibrium --seed 42 --video src/balloon_model/balloon_simulation.mp4 --no-plots

terminal command for running version 2:
first, launch the ekf node: ros2 launch tello_driver real.launch.py mock:=true (turn mock off if you have a real drone)
python3 src/balloon_model/balloon_model.py --ros --ros-args -p equilibrium_start:=true

terminal command for the no-contact prop-wash comparison:
python3 src/balloon_model/balloon_model.py --wash-demo --seed 5

multi-hit: number of impacts to simulate, with tangential drone repositioning between hits
equilibrium: start with the balloon hanging straight down at rest. turn off to start with the balloon tilted and swinging.
video: save a GIF or MP4 based on the filename extension (default: balloon_simulation.gif)
no-plots: skip interactive diagnostic plots. plots show the balloon's position, velocity, and string tension over time, as well as a 3D trajectory plot.
randomize: randomize the offline drone's approach direction and velocity on each run
prop wash: approximate RPM-based rotor inflow attraction and downwash using disk momentum and balloon/wake overlap area. Rotor diameter and wake spread are assumptions, not measured Tello parameters.
wash demo: save a 3D no-contact near-pass comparison with modeled wash on and off.

IMPORTANT: the ros2 simulation has not been tested + it might have some bugs
"""

# ============================================================
# 1. PHYSICAL PARAMETERS
# ============================================================

g = 9.81                 # Gravity (m/s^2)
rho = 1.225              # Air density (kg/m^3)
mu = 1.81e-5             # Dynamic viscosity of air (Pa*s)

m = 0.010               # Total moving mass (kg)
L = 1.5                  # String length (m)

R = 0.15                 # Balloon radius (m)
A = np.pi * R**2         # Cross-sectional area (m^2)

Cd = 0.47                # Approximate sphere drag coefficient
HOVER_RPM = 20000.0      # User-provided average Tello hover RPM
MAX_RPM = 28000.0        # User-provided approximate maximum RPM
ROTOR_COUNT = 4
ROTOR_DIAMETER = 0.0762  # Assumed 3-inch propeller diameter; verify for the specific drone
WAKE_SPREAD_ANGLE_DEG = 12.0  # Simplified wake half-angle; calibrate experimentally
WASH_ACCEL_FILTER_TAU = 0.25

# ============================================================
# 2. SIMULATION PARAMETERS
# ============================================================

dt = 0.001               # Integration timestep (s)
T = 15.0                 # Total simulation time (s)

time = np.arange(0, T + dt, dt)
n = len(time)

# ============================================================
# 3. DRONE THRUST AND PROPELLER WAKE
# ============================================================

def estimate_motor_rpm(acceleration, drone_mass, hover_rpm=HOVER_RPM, max_rpm=MAX_RPM):
    """Estimate mean RPM from acceleration, calibrating hover thrust to drone weight.

    Assumes thrust is proportional to RPM squared and translational drag is negligible.
    """
    acceleration = np.asarray(acceleration, dtype=float)
    if acceleration.shape != (3,) or not np.all(np.isfinite(acceleration)):
        raise ValueError("acceleration must be a finite three-vector")
    if drone_mass <= 0 or hover_rpm <= 0 or max_rpm < hover_rpm:
        raise ValueError("drone_mass and hover_rpm must be positive; max_rpm must be >= hover_rpm")

    thrust_vector = drone_mass * (acceleration + np.array([0.0, 0.0, g]))
    thrust_magnitude = np.linalg.norm(thrust_vector)
    hover_thrust = drone_mass * g
    max_thrust = hover_thrust * (max_rpm / hover_rpm) ** 2
    thrust_magnitude = float(np.clip(thrust_magnitude, 0.0, max_thrust))
    rpm = hover_rpm * np.sqrt(thrust_magnitude / hover_thrust)
    direction_length = np.linalg.norm(thrust_vector)
    thrust_direction = (
        thrust_vector / direction_length if direction_length > 1e-12
        else np.array([0.0, 0.0, 1.0])
    )
    return float(min(rpm, max_rpm)), thrust_direction


def update_drone_acceleration(previous_acceleration, previous_velocity, velocity, elapsed):
    """Low-pass acceleration estimated from successive drone velocity samples."""
    if elapsed <= 0:
        raise ValueError("elapsed must be positive")
    measured = (np.asarray(velocity) - np.asarray(previous_velocity)) / elapsed
    magnitude = np.linalg.norm(measured)
    if magnitude > 2.0 * g:
        measured *= (2.0 * g) / magnitude
    blend = 1 - np.exp(-elapsed / WASH_ACCEL_FILTER_TAU)
    return previous_acceleration + blend * (measured - previous_acceleration)


def circle_overlap_area(radius_a, radius_b, center_distance):
    """Calculate shared area of the balloon's projected disk and the wake footprint."""
    if radius_a <= 0 or radius_b <= 0:
        return 0.0
    if center_distance >= radius_a + radius_b:
        return 0.0
    if center_distance <= abs(radius_a - radius_b):
        return float(np.pi * min(radius_a, radius_b) ** 2)

    angle_a = np.arccos(np.clip(
        (center_distance**2 + radius_a**2 - radius_b**2)
        / (2 * center_distance * radius_a), -1.0, 1.0
    ))
    angle_b = np.arccos(np.clip(
        (center_distance**2 + radius_b**2 - radius_a**2)
        / (2 * center_distance * radius_b), -1.0, 1.0
    ))
    triangle_area = 0.5 * np.sqrt(
        (-center_distance + radius_a + radius_b)
        * (center_distance + radius_a - radius_b)
        * (center_distance - radius_a + radius_b)
        * (center_distance + radius_a + radius_b)
    )
    return float(radius_a**2 * angle_a + radius_b**2 * angle_b - 2 * triangle_area)


def prop_wash_force(
    balloon_position,
    drone_position,
    rotor_rpm,
    drone_mass,
    thrust_direction=None,
    rotor_diameter=ROTOR_DIAMETER,
    wake_spread_angle_deg=WAKE_SPREAD_ANGLE_DEG,
    hover_rpm=HOVER_RPM,
    max_rpm=MAX_RPM,
):
    """Approximate rotor inflow attraction and downwash drag from RPM and affected area."""
    if rotor_diameter <= 0 or not 0 <= wake_spread_angle_deg < 45:
        raise ValueError("rotor_diameter must be positive and wake spread angle must be in [0, 45)")
    if drone_mass <= 0 or hover_rpm <= 0 or max_rpm < hover_rpm:
        raise ValueError("invalid mass or RPM calibration")
    if not 0 <= rotor_rpm <= max_rpm:
        raise ValueError("rotor_rpm must be between zero and max_rpm")
    if drone_position is None or rotor_rpm == 0:
        return np.zeros(3), 0.0, 0.0

    if thrust_direction is None:
        thrust_direction = np.array([0.0, 0.0, 1.0])
    else:
        thrust_direction = np.asarray(thrust_direction, dtype=float)
        if thrust_direction.shape != (3,):
            raise ValueError("thrust_direction must contain three coordinates")
        direction_length = np.linalg.norm(thrust_direction)
        if direction_length <= 1e-12:
            raise ValueError("thrust_direction must be non-zero")
        thrust_direction = thrust_direction / direction_length

    thrust = drone_mass * g * (rotor_rpm / hover_rpm) ** 2
    disk_area = ROTOR_COUNT * np.pi * (rotor_diameter / 2) ** 2
    far_wake_area = disk_area / 2
    far_wake_radius = np.sqrt(far_wake_area / np.pi)

    drone_to_balloon = (
        np.asarray(balloon_position, dtype=float) - np.asarray(drone_position, dtype=float)
    )
    axial_position = float(np.dot(drone_to_balloon, thrust_direction))
    force = np.zeros(3)
    affected_area = 0.0
    estimated_air_speed = 0.0
    distance_to_drone = float(np.linalg.norm(drone_to_balloon))
    if distance_to_drone <= 1e-12:
        return force, affected_area, estimated_air_speed

    # Approximate upstream rotor inflow as attraction toward the drone, decaying with distance.
    balloon_to_drone = -drone_to_balloon / distance_to_drone
    surface_gap = max(0.0, distance_to_drone - R)
    disk_radius = np.sqrt(disk_area / np.pi)
    induced_velocity = np.sqrt(thrust / (2 * rho * disk_area))
    inflow_speed = induced_velocity * disk_radius / (disk_radius + surface_gap)
    suction_radius = disk_radius + surface_gap * np.tan(np.deg2rad(wake_spread_angle_deg))
    # In the radial-inflow approximation, the wake footprint is centered on the balloon's projected disk.
    suction_area = circle_overlap_area(R, suction_radius, 0.0)
    force += balloon_to_drone * (0.5 * rho * inflow_speed**2 * Cd * suction_area)
    affected_area = max(affected_area, suction_area)
    estimated_air_speed = inflow_speed

    # Downstream wake is modeled separately; its footprint expands with the assumed wake angle.
    if axial_position < 0:
        downstream_distance = -axial_position
        radial_offset = drone_to_balloon - axial_position * thrust_direction
        center_offset = float(np.linalg.norm(radial_offset))
        wake_radius = far_wake_radius + downstream_distance * np.tan(
            np.deg2rad(wake_spread_angle_deg)
        )
        wake_area = circle_overlap_area(R, wake_radius, center_offset)
        if wake_area > 0:
            wake_speed = np.sqrt(thrust / (rho * np.pi * wake_radius**2))
            force -= thrust_direction * (0.5 * rho * wake_speed**2 * Cd * wake_area)
            affected_area = max(affected_area, wake_area)
            estimated_air_speed = max(estimated_air_speed, float(wake_speed))

    return force, affected_area, estimated_air_speed


# ============================================================
# 4. INITIAL CONDITIONS
# ============================================================

def initial_state(theta, phi, theta_dot=0, phi_dot=0):

    """
    Convert spherical pendulum coordinates into Cartesian
    position and velocity.

    theta: angle from downward vertical (rad)
    phi: horizontal direction (rad)
    """

    # Position
    r = L * np.array([
        np.sin(theta)*np.cos(phi),
        np.sin(theta)*np.sin(phi),
        -np.cos(theta)
    ])

    # Velocity
    v = L * np.array([
        theta_dot*np.cos(theta)*np.cos(phi)
        - phi_dot*np.sin(theta)*np.sin(phi),

        theta_dot*np.cos(theta)*np.sin(phi)
        + phi_dot*np.sin(theta)*np.cos(phi),

        theta_dot*np.sin(theta)
    ])

    return np.concatenate((r, v))


# ============================================================
# 5. STRING CONSTRAINT PROJECTION
# ============================================================

def enforce_constraint(state):

    """
    Correct numerical integration errors so that:

        norm(r) = L
        dot(r,v) = 0

    """

    r = state[:3].copy()
    v = state[3:].copy()

    # Normalize position
    r = L * r / np.linalg.norm(r)

    # Remove radial velocity
    v = v - (np.dot(r, v) / L**2)*r

    return np.concatenate((r, v))


# ============================================================
# 6. BALLOON DYNAMICS
# ============================================================

def balloon_dynamics(
    t,
    state,
    drone_position=None,
    rotor_rpm=HOVER_RPM,
    drone_mass=0.066,
    thrust_direction=None,
    rotor_diameter=ROTOR_DIAMETER,
    wake_spread_angle_deg=WAKE_SPREAD_ANGLE_DEG,
    hover_rpm=HOVER_RPM,
    max_rpm=MAX_RPM,
):

    """
    Full nonlinear 3D spherical pendulum.

    Includes:
        - Gravity
        - String constraint
        - Quadratic aerodynamic drag and approximate RPM-based prop-wash force

    """

    r = state[:3]
    v = state[3:]
    del t

    # Gravity
    F_gravity = m * np.array([0, 0, -g])

    speed = np.linalg.norm(v)

    # Aerodynamic drag
    F_drag = (
        -0.5 * rho * Cd * A
        * speed * v
    )

    F_wash, _, _ = prop_wash_force(
        r, drone_position, rotor_rpm, drone_mass, thrust_direction,
        rotor_diameter, wake_spread_angle_deg, hover_rpm, max_rpm,
    )
    F = F_gravity + F_drag + F_wash

    # Tangent plane projection matrix
    P = np.eye(3) - np.outer(r, r)/L**2

    # Acceleration
    a = (
        P @ F / m
        - (np.dot(v, v)/L**2)*r
    )

    return np.concatenate((v, a))


# ============================================================
# 7. STRING TENSION
# ============================================================

def string_tension(
    state,
    t=0,
    drone_position=None,
    rotor_rpm=HOVER_RPM,
    drone_mass=0.066,
    thrust_direction=None,
    rotor_diameter=ROTOR_DIAMETER,
    wake_spread_angle_deg=WAKE_SPREAD_ANGLE_DEG,
    hover_rpm=HOVER_RPM,
    max_rpm=MAX_RPM,
):

    """
    Calculate string tension.

    T <= 0 means the taut-string assumption is invalid.
    """

    r = state[:3]
    v = state[3:]
    del t

    F_gravity = m*np.array([0, 0, -g])
    F_drag = (
        -0.5*rho*Cd*A
        * np.linalg.norm(v)*v
    )
    F_wash, _, _ = prop_wash_force(
        r, drone_position, rotor_rpm, drone_mass, thrust_direction,
        rotor_diameter, wake_spread_angle_deg, hover_rpm, max_rpm,
    )
    F = F_gravity + F_drag + F_wash

    tension = (
        np.dot(r, F) + m*np.dot(v, v)
    ) / L

    return tension


# ============================================================
# 8. RK4 NUMERICAL INTEGRATION
# ============================================================

def rk4_step(
    t,
    state,
    dt,
    drone_position=None,
    rotor_rpm=HOVER_RPM,
    drone_mass=0.066,
    thrust_direction=None,
    rotor_diameter=ROTOR_DIAMETER,
    wake_spread_angle_deg=WAKE_SPREAD_ANGLE_DEG,
    hover_rpm=HOVER_RPM,
    max_rpm=MAX_RPM,
):

    k1 = balloon_dynamics(
        t, state, drone_position, rotor_rpm, drone_mass, thrust_direction,
        rotor_diameter, wake_spread_angle_deg, hover_rpm, max_rpm
    )

    k2 = balloon_dynamics(
        t + dt/2,
        state + dt*k1/2,
        drone_position,
        rotor_rpm,
        drone_mass,
        thrust_direction,
        rotor_diameter,
        wake_spread_angle_deg,
        hover_rpm,
        max_rpm,
    )

    k3 = balloon_dynamics(
        t + dt/2,
        state + dt*k2/2,
        drone_position,
        rotor_rpm,
        drone_mass,
        thrust_direction,
        rotor_diameter,
        wake_spread_angle_deg,
        hover_rpm,
        max_rpm,
    )

    k4 = balloon_dynamics(
        t + dt,
        state + dt*k3,
        drone_position,
        rotor_rpm,
        drone_mass,
        thrust_direction,
        rotor_diameter,
        wake_spread_angle_deg,
        hover_rpm,
        max_rpm,
    )

    new_state = state + (dt/6)*(k1 + 2*k2 + 2*k3 + k4)

    return enforce_constraint(new_state)


# ============================================================
# 9. DRONE COLLISION MODEL
# ============================================================

def balloon_collision(state, drone_velocity, contact_normal,
                     drone_mass, restitution=0.5):
    """Apply a collision impulse.

    drone_velocity: drone velocity in the same world frame as the balloon (m/s)
    contact_normal: unit vector from drone center toward balloon center
    drone_mass: effective drone mass during impact (kg)
    restitution: 0 = no bounce, 1 = perfectly elastic
    """
    r = state[:3].copy()
    v_balloon = state[3:].copy()
    v_drone = np.asarray(drone_velocity, dtype=float).copy()

    n = np.asarray(contact_normal, dtype=float)
    normal_length = np.linalg.norm(n)
    # Validate collision inputs so invalid geometry or physical parameters fail explicitly.
    if normal_length <= 1e-12:
        raise ValueError("contact_normal must be non-zero")
    if drone_mass <= 0:
        raise ValueError("drone_mass must be positive")
    if not 0.0 <= restitution <= 1.0:
        raise ValueError("restitution must be between 0 and 1")
    n /= normal_length

    # Project onto the balloon's allowed swing directions (perpendicular to string).
    tangent = np.eye(3) - np.outer(r, r) / L**2

    # Negative means the two objects are approaching along the contact normal.
    approach_speed = np.dot(v_balloon - v_drone, n)
    if approach_speed >= 0:
        return state.copy(), v_drone  # already separating

    # Account for the balloon's string constraint in the effective mass.
    inverse_effective_mass = 1 / drone_mass + np.dot(n, tangent @ n) / m
    impulse_size = -(1 + restitution) * approach_speed / inverse_effective_mass
    impulse = impulse_size * n

    v_balloon += (tangent @ impulse) / m
    v_drone -= impulse / drone_mass

    new_state = np.concatenate((r, v_balloon))
    return enforce_constraint(new_state), v_drone


def plot_results(
    times,
    states,
    impact_times=None,
    drone_positions=None,
    rotor_rpms=None,
    thrust_directions=None,
    affected_areas=None,
    drone_mass=0.066,
    rotor_diameter=ROTOR_DIAMETER,
    wake_spread_angle_deg=WAKE_SPREAD_ANGLE_DEG,
):
    """Plot and summarize a simulation; shared by offline and ROS-driven runs."""
    # This helper replaces top-level plotting so importing the dynamics from another node has no side effects.
    x, y, z = states[:3]
    vx, vy, vz = states[3:]
    speed = np.sqrt(vx**2 + vy**2 + vz**2)
    string_length = np.sqrt(x**2 + y**2 + z**2)
    rotor_rpms = np.full(len(times), HOVER_RPM) if rotor_rpms is None else rotor_rpms
    thrust_directions = (
        np.tile([0.0, 0.0, 1.0], (len(times), 1))
        if thrust_directions is None else thrust_directions
    )
    # Include the same RPM-driven wake force in tension diagnostics as in the integration.
    tension = np.array([
        string_tension(
            states[:, k],
            times[k],
            None if drone_positions is None else drone_positions[k],
            rotor_rpms[k],
            drone_mass,
            thrust_directions[k],
            rotor_diameter,
            wake_spread_angle_deg,
        )
        for k in range(len(times))
    ])
    impact_times = [] if impact_times is None else np.atleast_1d(impact_times)

    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(x, y, z, label="Balloon trajectory")
    ax.scatter(0, 0, 0, color="red", s=60, label="Ceiling attachment")
    ax.scatter(x[0], y[0], z[0], color="green", s=50, label="Initial position")
    for index, impact_time in enumerate(impact_times):
        state_index = np.argmin(np.abs(times - impact_time))
        ax.scatter(x[state_index], y[state_index], z[state_index], color="orange", s=70,
                   label="Drone impact" if index == 0 else None)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.set_title("Nonlinear Balloon Pendulum")
    ax.legend()
    ax.set_box_aspect([1, 1, 1])
    plt.tight_layout()
    plt.show()

    plt.figure(figsize=(10, 5))
    plt.plot(times, x, label="X")
    plt.plot(times, y, label="Y")
    plt.plot(times, z, label="Z")
    for index, impact_time in enumerate(impact_times):
        plt.axvline(
            impact_time,
            color="red",
            linestyle="--",
            label="Impact" if index == 0 else None,
        )
    plt.xlabel("Time (s)")
    plt.ylabel("Position (m)")
    plt.title("Balloon Position vs Time")
    plt.legend()
    plt.grid()
    plt.show()

    plt.figure(figsize=(10, 5))
    plt.plot(times, vx, label="Vx")
    plt.plot(times, vy, label="Vy")
    plt.plot(times, vz, label="Vz")
    plt.xlabel("Time (s)")
    plt.ylabel("Velocity (m/s)")
    plt.title("Balloon Velocity vs Time")
    plt.legend()
    plt.grid()
    plt.show()

    print("Initial string length:", string_length[0])
    print("Maximum string length error:", np.max(np.abs(string_length - L)))
    print("Maximum balloon speed:", np.max(speed))
    print("Minimum string tension:", np.min(tension))
    print("Initial Reynolds number:", rho * speed[0] * 2 * R / mu)
    if affected_areas is not None:
        print("Maximum estimated prop-wash affected area:", np.max(affected_areas), "m^2")
        print("Maximum estimated rotor speed:", np.max(rotor_rpms), "RPM")
    if np.min(tension) <= 0:
        print("WARNING: String may become slack.")
    else:
        print("String remains taut according to the model.")


def save_animation(times, states, drone_positions, impact_times, output_path, fps=15):
    """Save a GIF or MP4 animation of the balloon swing and synthetic drone approach."""
    # Keep the frame count bounded while retaining smooth motion.
    frame_count = min(len(times), int((times[-1] - times[0]) * fps) + 1)
    frame_indices = np.linspace(0, len(times) - 1, frame_count, dtype=int)
    impact_times = np.atleast_1d(impact_times)
    frame_impacts = {
        int(np.argmin(np.abs(times[frame_indices] - impact_time))): impact_number
        for impact_number, impact_time in enumerate(impact_times, start=1)
    }
    figure = plt.figure(figsize=(8, 7))
    axis = figure.add_subplot(111, projection="3d")
    balloon_line, = axis.plot([], [], [], color="tab:blue", linewidth=1.5, alpha=0.7, label="Balloon trail")
    tether_line, = axis.plot([], [], [], color="black", linewidth=1.5, label="String")
    balloon_dot, = axis.plot([], [], [], "o", color="tab:blue", markersize=12, label="Balloon")
    drone_dot, = axis.plot([], [], [], "o", color="tab:orange", markersize=10, label="Drone")
    anchor_dot, = axis.plot([0], [0], [0], "o", color="black", markersize=6, label="Tether anchor")
    status = axis.text2D(0.03, 0.95, "", transform=axis.transAxes)

    # Derive plot bounds from both trajectories so the approaching drone remains in frame.
    combined = np.vstack((states[:3].T, drone_positions))
    limits_min = combined.min(axis=0) - 0.2
    limits_max = combined.max(axis=0) + 0.2
    for setter, lo, hi in zip((axis.set_xlim, axis.set_ylim, axis.set_zlim), limits_min, limits_max):
        setter(float(lo), float(hi))
    axis.set_box_aspect(np.maximum(limits_max - limits_min, 0.1))
    axis.set_xlabel("Map X (m)")
    axis.set_ylabel("Map Y (m)")
    axis.set_zlabel("Map Z (m)")
    axis.set_title("Balloon pendulum collision simulation")
    axis.legend(loc="upper right")

    def update(frame):
        # Update the tether, balloon path, and drone marker for the selected simulation time.
        index = frame_indices[frame]
        balloon_line.set_data(states[0, :index + 1], states[1, :index + 1])
        balloon_line.set_3d_properties(states[2, :index + 1])
        tether_line.set_data([0, states[0, index]], [0, states[1, index]])
        tether_line.set_3d_properties([0, states[2, index]])
        balloon_dot.set_data([states[0, index]], [states[1, index]])
        balloon_dot.set_3d_properties([states[2, index]])
        drone_dot.set_data([drone_positions[index, 0]], [drone_positions[index, 1]])
        drone_dot.set_3d_properties([drone_positions[index, 2]])
        impacts_so_far = np.count_nonzero(times[index] >= impact_times)
        impact_status = f"  |  HIT {frame_impacts[frame]}" if frame in frame_impacts else ""
        status.set_text(f"t = {times[index]:.2f} s  |  impacts: {impacts_so_far}/{len(impact_times)}{impact_status}")
        return balloon_line, tether_line, balloon_dot, drone_dot, status

    animation = FuncAnimation(figure, update, frames=len(frame_indices), interval=1000 / fps, blit=False)
    suffix = Path(output_path).suffix.lower()
    if suffix == ".gif":
        writer = PillowWriter(fps=fps)
    elif suffix == ".mp4":
        writer = FFMpegWriter(fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p"])
    else:
        raise ValueError("animation output must have a .gif or .mp4 extension")
    animation.save(output_path, writer=writer)
    plt.close(figure)


def scripted_multi_hit_drone_offset(elapsed, interval, start_normal, end_normal, contact_distance):
    """Return a scripted drone offset/velocity for a tangential reposition and follow-up strike."""
    # The synthetic drone backs away, arcs tangentially around the balloon, then closes radially.
    departure_duration = 0.25
    approach_duration = 0.5
    orbit_duration = interval - departure_duration - approach_duration
    if orbit_duration <= 0:
        raise ValueError("multi-hit interval must exceed 0.75 seconds")

    start_angle = np.arctan2(start_normal[1], start_normal[0])
    end_angle = np.arctan2(end_normal[1], end_normal[0])
    angle_delta = (end_angle - start_angle + np.pi) % (2 * np.pi) - np.pi
    clearance_distance = 1.6 * contact_distance

    if elapsed < departure_duration:
        distance = contact_distance + (clearance_distance - contact_distance) * elapsed / departure_duration
        distance_rate = (clearance_distance - contact_distance) / departure_duration
        angle, angle_rate = start_angle, 0.0
    elif elapsed < interval - approach_duration:
        progress = (elapsed - departure_duration) / orbit_duration
        eased_progress = progress**2 * (3 - 2 * progress)
        progress_rate = 6 * progress * (1 - progress) / orbit_duration
        distance, distance_rate = clearance_distance, 0.0
        angle = start_angle + angle_delta * eased_progress
        angle_rate = angle_delta * progress_rate
    else:
        progress = min((elapsed - (interval - approach_duration)) / approach_duration, 1.0)
        distance = clearance_distance + (contact_distance - clearance_distance) * progress
        distance_rate = (contact_distance - clearance_distance) / approach_duration
        angle, angle_rate = end_angle, 0.0

    normal = np.array([np.cos(angle), np.sin(angle), 0.0])
    tangent = np.array([-np.sin(angle), np.cos(angle), 0.0])
    offset = -distance * normal
    offset_velocity = -distance_rate * normal - distance * angle_rate * tangent
    return offset, offset_velocity


def offline_drone_offset(
    simulation_time,
    completed_impacts,
    impact_times,
    contact_normals,
    initial_relative_velocity,
    impact_interval,
    contact_distance,
):
    """Return scripted drone position and velocity relative to the current balloon state."""
    if completed_impacts == 0:
        # Model the initial approach as a constant relative velocity ending at first contact.
        time_to_contact = impact_times[0] - simulation_time
        offset = -contact_distance * contact_normals[0] - initial_relative_velocity * time_to_contact
        return offset, initial_relative_velocity
    if completed_impacts < len(impact_times):
        # Reuse the tangential orbit path between later impacts.
        previous_impact = completed_impacts - 1
        next_impact = completed_impacts
        return scripted_multi_hit_drone_offset(
            simulation_time - impact_times[previous_impact],
            impact_interval,
            contact_normals[previous_impact],
            contact_normals[next_impact],
            contact_distance,
        )

    # After the final impact, move the synthetic drone away so its wash also decays with distance.
    escape_speed = 0.5
    elapsed = simulation_time - impact_times[-1]
    return (
        -(contact_distance + escape_speed * elapsed) * contact_normals[-1],
        -escape_speed * contact_normals[-1],
    )


def run_offline_simulation(
    video_path=None,
    show_plots=True,
    multi_hit=1,
    equilibrium=False,
    randomize=False,
    random_seed=None,
    hover_rpm=HOVER_RPM,
    max_rpm=MAX_RPM,
    rotor_diameter=ROTOR_DIAMETER,
    wake_spread_angle_deg=WAKE_SPREAD_ANGLE_DEG,
):
    """Run the original standalone simulation with a clearly synthetic impact example."""
    # Keep the no-ROS workflow, but run it only when requested as a script rather than during module import.
    if multi_hit < 1:
        raise ValueError("multi_hit must be at least 1")
    if hover_rpm <= 0 or max_rpm < hover_rpm or rotor_diameter <= 0:
        raise ValueError("RPM values and rotor diameter must be positive; max_rpm must be >= hover_rpm")
    if not 0 <= wake_spread_angle_deg < 45:
        raise ValueError("wake_spread_angle_deg must be in [0, 45)")
    impact_interval = 2.5
    impact_times = 5.0 + impact_interval * np.arange(multi_hit)
    if impact_times[-1] > T:
        raise ValueError(f"multi_hit supports at most {int((T - 5.0) / impact_interval) + 1} impacts")

    # Equilibrium starts directly below the anchor with no motion; the default keeps the original tilted start.
    state = initial_state(0.0, 0.0) if equilibrium else initial_state(np.deg2rad(50), np.deg2rad(30))
    states = np.zeros((6, n))
    states[:, 0] = state
    drone_radius = 0.10
    # A missing seed draws fresh directions and approach velocities; a supplied seed makes them reproducible.
    rng = np.random.default_rng(random_seed) if randomize or random_seed is not None else None
    initial_angle = rng.uniform(-np.pi, np.pi) if rng is not None else np.pi / 2
    contact_normals = [
        np.array([np.cos(initial_angle + index * np.pi / 2),
                  np.sin(initial_angle + index * np.pi / 2), 0.0])
        for index in range(multi_hit)
    ]
    initial_relative_velocity = None
    if rng is None:
        initial_relative_velocity = np.array([0.0, 0.5, 0.0])
    else:
        # Vary forward and sideways impact speed; add it to balloon velocity at contact below.
        initial_speed = rng.uniform(0.35, 0.8)
        lateral_speed = rng.uniform(-0.3, 0.3)
        initial_tangent = np.array([-contact_normals[0][1], contact_normals[0][0], 0.0])
        initial_relative_velocity = initial_speed * contact_normals[0] + lateral_speed * initial_tangent
        for index in range(1, multi_hit):
            angle = rng.uniform(-np.pi, np.pi)
            contact_normals[index] = np.array([np.cos(angle), np.sin(angle), 0.0])
    drone_positions = np.zeros((n, 3))
    rotor_rpms = np.full(n, hover_rpm)
    thrust_directions = np.tile([0.0, 0.0, 1.0], (n, 1))
    affected_areas = np.zeros(n)
    completed_impacts = 0

    # The offline example uses a fabricated approach path and velocity, not live drone telemetry.
    drone_mass = 0.066
    restitution = 0.5
    previous_drone_velocity = None
    estimated_acceleration = np.zeros(3)
    for k in range(n - 1):
        # Couple balloon drag to the synthetic drone's current position at every integration step.
        drone_offset, relative_drone_velocity = offline_drone_offset(
            time[k],
            completed_impacts,
            impact_times,
            contact_normals,
            initial_relative_velocity,
            impact_interval,
            R + drone_radius,
        )
        drone_positions[k] = state[:3] + drone_offset
        current_drone_velocity = state[3:] + relative_drone_velocity
        if previous_drone_velocity is not None:
            estimated_acceleration = update_drone_acceleration(
                estimated_acceleration, previous_drone_velocity, current_drone_velocity, dt
            )
        previous_drone_velocity = current_drone_velocity.copy()
        rotor_rpms[k], thrust_directions[k] = estimate_motor_rpm(
            estimated_acceleration, drone_mass, hover_rpm, max_rpm
        )
        _, affected_areas[k], _ = prop_wash_force(
            state[:3], drone_positions[k], rotor_rpms[k], drone_mass,
            thrust_directions[k], rotor_diameter, wake_spread_angle_deg,
            hover_rpm, max_rpm,
        )
        state = rk4_step(
            time[k],
            state,
            dt,
            drone_position=drone_positions[k],
            rotor_rpm=rotor_rpms[k],
            drone_mass=drone_mass,
            thrust_direction=thrust_directions[k],
            rotor_diameter=rotor_diameter,
            wake_spread_angle_deg=wake_spread_angle_deg,
            hover_rpm=hover_rpm,
            max_rpm=max_rpm,
        )
        if completed_impacts == 0 and time[k] < impact_times[0] <= time[k + 1]:
            # Place the synthetic drone at contact and compute its post-impact velocity from relative motion.
            drone_velocity = state[3:] + relative_drone_velocity
            contact_position = state[:3] - (R + drone_radius) * contact_normals[0]
            state, drone_velocity = balloon_collision(
                state, drone_velocity, contact_normals[0], drone_mass, restitution
            )
            completed_impacts = 1
            drone_positions[k + 1] = contact_position
        elif completed_impacts < multi_hit:
            previous_impact = completed_impacts - 1
            next_impact = completed_impacts
            offset, offset_velocity = offline_drone_offset(
                time[k + 1],
                completed_impacts,
                impact_times,
                contact_normals,
                initial_relative_velocity,
                impact_interval,
                R + drone_radius,
            )
            drone_velocity = state[3:] + offset_velocity
            if time[k] < impact_times[next_impact] <= time[k + 1]:
                state, drone_velocity = balloon_collision(
                    state, drone_velocity, contact_normals[next_impact], drone_mass, restitution
                )
                completed_impacts += 1
                drone_positions[k + 1] = state[:3] - (R + drone_radius) * contact_normals[next_impact]
            else:
                drone_positions[k + 1] = state[:3] + offset
        else:
            offset, _ = offline_drone_offset(
                time[k + 1],
                completed_impacts,
                impact_times,
                contact_normals,
                initial_relative_velocity,
                impact_interval,
                R + drone_radius,
            )
            drone_positions[k + 1] = state[:3] + offset
        states[:, k + 1] = state

    rotor_rpms[-1] = rotor_rpms[-2]
    thrust_directions[-1] = thrust_directions[-2]
    affected_areas[-1] = affected_areas[-2]
    if video_path:
        # Export the requested animation before optionally opening the usual diagnostic plots.
        save_animation(time, states, drone_positions, impact_times, video_path)
        print(f"Saved simulation animation: {video_path}")
    if show_plots:
        plot_results(
            time,
            states,
            impact_times,
            drone_positions,
            rotor_rpms,
            thrust_directions,
            affected_areas,
            drone_mass,
            rotor_diameter,
            wake_spread_angle_deg,
        )


def run_wash_near_pass(output_path, seed=5, close_distance=0.7, hover_rpm=HOVER_RPM):
    """Animate a scripted side pass that pauses near the balloon without making contact."""
    duration = 9.0
    step = dt
    simulation_times = np.arange(0.0, duration + step, step)
    if close_distance <= R + 0.10:
        raise ValueError("close_distance must exceed balloon radius plus drone radius")

    direction_angle = np.random.default_rng(seed).uniform(-np.pi, np.pi)
    radial_direction = np.array([np.cos(direction_angle), np.sin(direction_angle), 0.0])
    start_distance = 1.2
    approach_start = 0.5
    approach_duration = 2.0
    hold_duration = 4.0
    retreat_duration = 2.0

    def drone_position_at(simulation_time):
        if simulation_time < approach_start:
            distance = start_distance
        elif simulation_time < approach_start + approach_duration:
            progress = (simulation_time - approach_start) / approach_duration
            eased_progress = progress**2 * (3 - 2 * progress)
            distance = start_distance + (close_distance - start_distance) * eased_progress
        elif simulation_time < approach_start + approach_duration + hold_duration:
            distance = close_distance
        elif simulation_time < approach_start + approach_duration + hold_duration + retreat_duration:
            progress = (
                simulation_time - approach_start - approach_duration - hold_duration
            ) / retreat_duration
            eased_progress = progress**2 * (3 - 2 * progress)
            distance = close_distance + (start_distance - close_distance) * eased_progress
        else:
            distance = start_distance
        return np.array([*(radial_direction * distance)[:2], -L])

    drone_positions = np.array([drone_position_at(t) for t in simulation_times])
    states_with_wash = np.zeros((6, len(simulation_times)))
    states_without_wash = np.zeros_like(states_with_wash)
    states_with_wash[:, 0] = initial_state(0.0, 0.0)
    states_without_wash[:, 0] = states_with_wash[:, 0]
    thrust_direction = np.array([0.0, 0.0, 1.0])

    for index in range(len(simulation_times) - 1):
        states_with_wash[:, index + 1] = rk4_step(
            simulation_times[index],
            states_with_wash[:, index],
            step,
            drone_position=drone_positions[index],
            rotor_rpm=hover_rpm,
            thrust_direction=thrust_direction,
        )
        states_without_wash[:, index + 1] = rk4_step(
            simulation_times[index],
            states_without_wash[:, index],
            step,
        )

    separation = np.linalg.norm(states_with_wash[:3] - states_without_wash[:3], axis=0)
    max_index = int(np.argmax(separation))
    minimum_drone_clearance = float(np.min(
        np.linalg.norm(states_with_wash[:3].T - drone_positions, axis=1)
    ))
    if minimum_drone_clearance <= R + 0.10:
        raise ValueError(
            "near-pass trajectory intersects the balloon; increase close_distance "
            "to keep the wash demonstration collision-free"
        )
    frame_indices = np.linspace(
        0, len(simulation_times) - 1, min(len(simulation_times), 181), dtype=int
    )
    combined = np.vstack((
        states_with_wash[:3].T,
        states_without_wash[:3].T,
        drone_positions,
        np.zeros((1, 3)),
    ))
    limits_min = combined.min(axis=0) - 0.15
    limits_max = combined.max(axis=0) + 0.15

    figure = plt.figure(figsize=(14, 7))
    axes = [
        figure.add_subplot(1, 2, index + 1, projection="3d")
        for index in range(2)
    ]
    artists = []
    for axis, states, color, title in zip(
        axes,
        (states_without_wash, states_with_wash),
        ("tab:blue", "tab:red"),
        ("No prop wash", f"RPM-based wash ({hover_rpm:.0f} RPM)"),
    ):
        axis.plot(
            states[0], states[1], states[2],
            color=color, alpha=0.3, linewidth=1.5, label="Balloon path",
        )
        axis.plot(
            drone_positions[:, 0], drone_positions[:, 1], drone_positions[:, 2],
            color="tab:orange", linestyle="--", alpha=0.6, label="Drone path",
        )
        balloon_trail, = axis.plot([], [], [], color=color, linewidth=2, label="Balloon trail")
        tether, = axis.plot([], [], [], color="black", linewidth=1.5, label="Tether")
        balloon, = axis.plot([], [], [], "o", color=color, markersize=9, label="Balloon")
        drone, = axis.plot([], [], [], "o", color="tab:orange", markersize=8, label="Drone")
        axis.plot([0], [0], [0], "ko", markersize=5, label="Anchor")
        for setter, lower, upper in zip(
            (axis.set_xlim, axis.set_ylim, axis.set_zlim), limits_min, limits_max
        ):
            setter(float(lower), float(upper))
        axis.set_box_aspect(np.maximum(limits_max - limits_min, 0.1))
        axis.view_init(elev=22, azim=-55)
        axis.set_xlabel("Map X (m)")
        axis.set_ylabel("Map Y (m)")
        axis.set_zlabel("Map Z (m)")
        axis.set_title(title)
        axis.legend(loc="upper right", fontsize=8)
        status = axis.text2D(0.03, 0.94, "", transform=axis.transAxes)
        artists.append((balloon_trail, tether, balloon, drone, status))

    separation_line, = axes[1].plot([], [], [], color="magenta", linewidth=2, label="Same-time difference")
    axes[1].legend(loc="upper right", fontsize=8)
    figure.suptitle(
        f"Seed {seed}: drone approaches, pauses, and retreats | "
        f"max balloon separation {separation[max_index]:.2f} m "
        f"at {simulation_times[max_index]:.2f} s"
    )

    def update(frame):
        index = frame_indices[frame]
        for states, (trail, tether, balloon, drone, status) in zip(
            (states_without_wash, states_with_wash), artists
        ):
            trail.set_data(states[0, :index + 1], states[1, :index + 1])
            trail.set_3d_properties(states[2, :index + 1])
            tether.set_data([0, states[0, index]], [0, states[1, index]])
            tether.set_3d_properties([0, states[2, index]])
            balloon.set_data([states[0, index]], [states[1, index]])
            balloon.set_3d_properties([states[2, index]])
            drone.set_data([drone_positions[index, 0]], [drone_positions[index, 1]])
            drone.set_3d_properties([drone_positions[index, 2]])
            status.set_text(
                f"t = {simulation_times[index]:.2f} s | "
                f"offset = {separation[index]:.3f} m"
            )
        separation_line.set_data(
            [states_without_wash[0, index], states_with_wash[0, index]],
            [states_without_wash[1, index], states_with_wash[1, index]],
        )
        separation_line.set_3d_properties([
            states_without_wash[2, index], states_with_wash[2, index]
        ])
        return [artist for group in artists for artist in group] + [separation_line]

    animation = FuncAnimation(
        figure, update, frames=len(frame_indices), interval=1000 / 12, blit=False
    )
    animation.save(output_path, writer=PillowWriter(fps=12))
    plt.close(figure)
    print(
        f"Saved 3D near-pass animation: {output_path} | seed={seed} | "
        f"maximum balloon displacement difference={separation[max_index]:.3f}m "
        f"at {simulation_times[max_index]:.2f}s | "
        f"minimum drone-to-balloon clearance={minimum_drone_clearance:.3f}m"
    )


def run_ros_simulation():
    """Run a timer-driven balloon simulation using live EKF drone pose and velocity topics."""
    # ROS imports are lazy so the existing offline simulation still runs without ROS installed.
    import time as wall_time

    import rclpy
    import rclpy.executors
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
    from rclpy.node import Node

    class LiveBalloonSimulation(Node):
        def __init__(self):
            super().__init__("balloon_collision_sim")
            # ROS parameters let the tether anchor and approximate collision properties be set for each room/drone.
            self.integration_dt = float(self.declare_parameter("integration_dt", dt).value)
            self.duration = float(self.declare_parameter("duration", T).value)
            self.anchor = np.asarray(self.declare_parameter("balloon_anchor", [0.0, 0.0, 0.0]).value, dtype=float)
            self.drone_radius = float(self.declare_parameter("drone_radius", 0.10).value)
            self.drone_mass = float(self.declare_parameter("drone_effective_mass", 0.08).value)
            self.restitution = float(self.declare_parameter("restitution", 0.5).value)
            self.hover_rpm = float(self.declare_parameter("hover_rpm", HOVER_RPM).value)
            self.max_rpm = float(self.declare_parameter("max_rpm", MAX_RPM).value)
            self.rotor_diameter = float(self.declare_parameter("rotor_diameter", ROTOR_DIAMETER).value)
            self.wake_spread_angle_deg = float(
                self.declare_parameter("wake_spread_angle_deg", WAKE_SPREAD_ANGLE_DEG).value
            )
            if self.integration_dt <= 0 or self.duration <= 0 or self.drone_radius < 0:
                raise ValueError("integration_dt/duration must be positive and drone_radius non-negative")
            if self.anchor.shape != (3,):
                raise ValueError("balloon_anchor must have three map-frame coordinates")
            if self.drone_mass <= 0 or not 0.0 <= self.restitution <= 1.0:
                raise ValueError("drone_effective_mass must be positive and restitution must be in [0, 1]")
            if self.hover_rpm <= 0 or self.max_rpm < self.hover_rpm or self.rotor_diameter <= 0:
                raise ValueError("invalid RPM calibration or rotor diameter")
            if not 0 <= self.wake_spread_angle_deg < 45:
                raise ValueError("wake_spread_angle_deg must be in [0, 45)")

            # Cache the latest map-frame EKF state; pose is needed for contact geometry, velocity for impact impulse.
            self.drone_position = None
            self.drone_velocity = None
            self.drone_acceleration = np.zeros(3)
            self.previous_velocity_time = None
            self.max_affected_area = 0.0
            self.max_estimated_rpm = 0.0
            self.pose_received = self.velocity_received = 0.0
            self.create_subscription(PoseWithCovarianceStamped, "/ekf/pose", self.on_pose, 10)
            self.create_subscription(TwistStamped, "/ekf/velocity", self.on_velocity, 10)
            self.balloon_pose_pub = self.create_publisher(PoseStamped, "/balloon_sim/pose", 10)

            # Run several small RK4 steps per timer callback while leaving the executor time to receive EKF updates.
            self.wall_period = max(0.01, min(0.05, self.integration_dt * 10))
            equilibrium_start = bool(self.declare_parameter("equilibrium_start", False).value)
            self.state = (
                initial_state(0.0, 0.0)
                if equilibrium_start
                else initial_state(np.deg2rad(50), np.deg2rad(30))
            )
            self.sim_time = 0.0
            self.started = False
            self.collided = False
            self.finished = False
            self.history_t = [0.0]
            self.history_state = [self.state.copy()]
            self.timer = self.create_timer(self.wall_period, self.step_simulation)
            self.get_logger().info("Waiting for fresh /ekf/pose and /ekf/velocity in the map frame")

        def on_pose(self, msg):
            # Ignore poses in unexpected frames because collision coordinates must match the balloon's map frame.
            if msg.header.frame_id != "map":
                self.get_logger().warning(f"Ignoring /ekf/pose in frame {msg.header.frame_id!r}, expected 'map'")
                return
            p = msg.pose.pose.position
            self.drone_position = np.array([p.x, p.y, p.z], dtype=float)
            self.pose_received = wall_time.monotonic()

        def on_velocity(self, msg):
            # The EKF publishes /ekf/velocity in map-frame m/s; reject other frames rather than mixing coordinates.
            if msg.header.frame_id != "map":
                self.get_logger().warning(
                    f"Ignoring /ekf/velocity in frame {msg.header.frame_id!r}, expected 'map'"
                )
                return
            v = msg.twist.linear
            now = wall_time.monotonic()
            velocity = np.array([v.x, v.y, v.z], dtype=float)
            if self.drone_velocity is not None and self.previous_velocity_time is not None:
                elapsed = now - self.previous_velocity_time
                if elapsed > 0:
                    self.drone_acceleration = update_drone_acceleration(
                        self.drone_acceleration, self.drone_velocity, velocity, elapsed
                    )
            self.drone_velocity = velocity
            self.previous_velocity_time = now
            self.velocity_received = now

        def inputs_fresh(self):
            # Require both synchronized sources to be recent before starting or detecting contact.
            now = wall_time.monotonic()
            return (self.drone_position is not None and self.drone_velocity is not None
                    and now - self.pose_received < 0.5 and now - self.velocity_received < 0.5)

        def maybe_collide(self):
            # Detect sphere contact from map-frame EKF position and balloon position relative to its map anchor.
            if self.collided or not self.inputs_fresh():
                return
            balloon_position = self.anchor + self.state[:3]
            separation = balloon_position - self.drone_position
            distance = np.linalg.norm(separation)
            contact_distance = R + self.drone_radius
            if distance > contact_distance or distance <= 1e-12:
                return
            normal = separation / distance
            relative_normal_speed = np.dot(self.state[3:] - self.drone_velocity, normal)
            if relative_normal_speed >= 0:
                return

            # Compute impulse from relative drone velocity at contact; the returned drone velocity is diagnostic only.
            self.state, drone_velocity_after = balloon_collision(
                self.state, self.drone_velocity, normal, self.drone_mass, self.restitution
            )
            self.collided = True
            self.impact_time = self.sim_time
            self.get_logger().info(
                f"Simulated impact at t={self.sim_time:.3f}s: relative normal speed "
                f"{relative_normal_speed:.3f}m/s, idealized drone post-impact velocity "
                f"{drone_velocity_after.tolist()}m/s"
            )

        def publish_balloon_pose(self):
            # Publish the simulated balloon center in map so RViz/other tools can visualize the swing.
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            p = self.anchor + self.state[:3]
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, p)
            msg.pose.orientation.w = 1.0
            self.balloon_pose_pub.publish(msg)

        def step_simulation(self):
            # Start simulated time only after both live EKF streams arrive; otherwise the balloon would swing before launch.
            if not self.started:
                if self.inputs_fresh():
                    self.started = True
                    self.get_logger().info("Live EKF state received; starting balloon simulation")
                else:
                    self.publish_balloon_pose()
                    return

            # Advance the pendulum with fixed small steps and test each step for a live drone-balloon contact.
            target_time = min(self.duration, self.sim_time + self.wall_period)
            while self.sim_time < target_time:
                step_dt = min(self.integration_dt, target_time - self.sim_time)
                rotor_rpm, thrust_direction = estimate_motor_rpm(
                    self.drone_acceleration, self.drone_mass, self.hover_rpm, self.max_rpm
                )
                drone_position = (
                    None if not self.inputs_fresh()
                    else self.drone_position - self.anchor
                )
                _, affected_area, _ = prop_wash_force(
                    self.state[:3], drone_position, rotor_rpm, self.drone_mass,
                    thrust_direction, self.rotor_diameter, self.wake_spread_angle_deg,
                    self.hover_rpm, self.max_rpm,
                )
                self.max_affected_area = max(self.max_affected_area, affected_area)
                self.max_estimated_rpm = max(self.max_estimated_rpm, rotor_rpm)
                self.state = rk4_step(
                    self.sim_time, self.state, step_dt,
                    drone_position=drone_position,
                    rotor_rpm=rotor_rpm,
                    drone_mass=self.drone_mass,
                    thrust_direction=thrust_direction,
                    rotor_diameter=self.rotor_diameter,
                    wake_spread_angle_deg=self.wake_spread_angle_deg,
                    hover_rpm=self.hover_rpm,
                    max_rpm=self.max_rpm,
                )
                self.sim_time += step_dt
                self.maybe_collide()
                self.history_t.append(self.sim_time)
                self.history_state.append(self.state.copy())
            self.publish_balloon_pose()

            # Stop integrating at the requested duration, but keep publishing the last simulated pose.
            if self.sim_time >= self.duration and not self.finished:
                self.finished = True
                self.get_logger().info(
                    f"Simulation complete; collision {'occurred' if self.collided else 'not detected'}, "
                    f"max estimated RPM {self.max_estimated_rpm:.0f}, max wake overlap "
                    f"{self.max_affected_area:.4f}m^2"
                )

    # Initialize and spin the optional ROS wrapper; strip this script-only flag before passing ROS arguments through.
    rclpy.init(args=[arg for arg in sys.argv[1:] if arg != "--ros"])
    node = LiveBalloonSimulation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    # Accept an optional animation path for offline playback while keeping ROS arguments out of this parser.
    if "--ros" in sys.argv[1:]:
        run_ros_simulation()
    else:
        import argparse

        parser = argparse.ArgumentParser(
            description="Simulate a tethered balloon, optionally exporting a GIF or MP4 animation."
        )
        default_video_path = Path(__file__).resolve().parent / "balloon_simulation.gif"
        default_wash_demo_path = Path(__file__).resolve().parent / "balloon_near_pass_3d.gif"
        parser.add_argument(
            "--video",
            nargs="?",
            const=str(default_video_path),
            help=f"save an animation as GIF or MP4 based on the extension (default: {default_video_path})",
        )
        parser.add_argument(
            "--wash-demo",
            action="store_true",
            help="run a no-contact drone near-pass and save a side-by-side 3D wash comparison",
        )
        parser.add_argument(
            "--wash-demo-output",
            default=str(default_wash_demo_path),
            help=f"output path for --wash-demo (default: {default_wash_demo_path})",
        )
        parser.add_argument(
            "--wash-close-distance",
            type=float,
            default=0.7,
            help="drone-to-balloon center distance at closest approach, in meters",
        )
        parser.add_argument("--no-plots", action="store_true", help="skip interactive diagnostic plots")
        parser.add_argument(
            "--multi-hit",
            type=int,
            default=1,
            metavar="N",
            help="simulate N total impacts, with tangential drone repositioning between hits (default: 1)",
        )
        parser.add_argument(
            "--equilibrium",
            action="store_true",
            help="start with the balloon hanging straight down at rest",
        )
        parser.add_argument(
            "--randomize",
            action="store_true",
            help="randomize the offline drone's approach direction and velocity on each run",
        )
        parser.add_argument(
            "--seed",
            type=int,
            help="seed the offline random path for reproducible results (also enables randomization)",
        )
        parser.add_argument(
            "--rotor-diameter",
            type=float,
            default=ROTOR_DIAMETER,
            help=f"assumed propeller diameter in meters (default: {ROTOR_DIAMETER:g})",
        )
        parser.add_argument(
            "--hover-rpm",
            type=float,
            default=HOVER_RPM,
            help=f"assumed RPM at hover (default: {HOVER_RPM:g})",
        )
        parser.add_argument(
            "--max-rpm",
            type=float,
            default=MAX_RPM,
            help=f"maximum assumed RPM (default: {MAX_RPM:g})",
        )
        parser.add_argument(
            "--wake-spread-angle",
            type=float,
            default=WAKE_SPREAD_ANGLE_DEG,
            help=f"assumed wake half-angle in degrees (default: {WAKE_SPREAD_ANGLE_DEG:g})",
        )
        arguments = parser.parse_args()
        if arguments.wash_demo:
            run_wash_near_pass(
                arguments.wash_demo_output,
                seed=5 if arguments.seed is None else arguments.seed,
                close_distance=arguments.wash_close_distance,
                hover_rpm=arguments.hover_rpm,
            )
            sys.exit(0)
        if arguments.multi_hit < 1:
            parser.error("--multi-hit must be at least 1")
        maximum_impacts = int((T - 5.0) / 2.5) + 1
        if arguments.multi_hit > maximum_impacts:
            parser.error(f"--multi-hit supports at most {maximum_impacts} impacts in a {T:g}s run")
        run_offline_simulation(
            video_path=arguments.video,
            show_plots=not arguments.no_plots,
            multi_hit=arguments.multi_hit,
            equilibrium=arguments.equilibrium,
            randomize=arguments.randomize or arguments.seed is not None,
            random_seed=arguments.seed,
            hover_rpm=arguments.hover_rpm,
            max_rpm=arguments.max_rpm,
            rotor_diameter=arguments.rotor_diameter,
            wake_spread_angle_deg=arguments.wake_spread_angle,
        )
