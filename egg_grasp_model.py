import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
from scipy.optimize import brentq

# 1-DOF curved finger parameters (meters)
L1, L2, L3 = 0.045, 0.028, 0.020
BETA2 = np.deg2rad(25)
BETA3 = np.deg2rad(30)

def finger_fk(theta, base_pos, side="left"):
    """Forward kinematics for left and right 1-DOF fingers."""
    s = -1.0 if side == "left" else 1.0
    base_angle = np.pi / 2.0

    a1 = base_angle + s * theta
    a2 = a1 + s * BETA2
    a3 = a2 + s * BETA3

    p0 = np.asarray(base_pos, dtype=float)
    p1 = p0 + np.array([L1 * np.cos(a1), L1 * np.sin(a1)])
    p2 = p1 + np.array([L2 * np.cos(a2), L2 * np.sin(a2)])
    p3 = p2 + np.array([L3 * np.cos(a3), L3 * np.sin(a3)])
    return np.array([p0, p1, p2, p3])

def finger_jacobian(theta, base_pos, side="left"):
    """Translational Jacobian dp3/dtheta for inward flexion."""
    joints = finger_fk(theta, base_pos, side)
    r = joints[-1] - joints[0]
    s = -1.0 if side == "left" else 1.0
    return s * np.array([-r[1], r[0]])

def egg_level_set_and_normal(pt, egg_center, semi_b, semi_a, tilt_rad):
    """
    Evaluates implicit ellipse function g(pt) = (u/b)^2 + (v/a)^2 - 1
    in the egg's rotated local frame (u = equatorial axis, v = polar axis),
    returning (g_val, inward_unit_normal, local_coords_uv).
    """
    rel = np.asarray(pt) - np.asarray(egg_center)
    c, s = np.cos(tilt_rad), np.sin(tilt_rad)
    # Rotate into egg's local frame (u along width b, v along height a)
    u = c * rel[0] + s * rel[1]
    v = -s * rel[0] + c * rel[1]

    g_val = (u / semi_b) * 2 + (v / semi_a) * 2 - 1.0

    # Outward gradient in local frame: [2u/b^2, 2v/a^2], rotated back to world frame
    grad_local = np.array([2.0 * u / (semi_b * 2), 2.0 * v / (semi_a * 2)])
    grad_world = np.array([c * grad_local[0] - s * grad_local[1],
                           s * grad_local[0] + c * grad_local[1]])
    inward_normal = -grad_world / np.linalg.norm(grad_world)
    return g_val, inward_normal, np.array([u, v])

def directional_fracture_force(uv_local, semi_b, semi_a, f_equator=30.0, f_pole=50.0):
    """
    Computes local shell breaking force (N) based on contact latitude from equator (0 deg)
    to pole (90 deg). Poles withstand higher arch compression (~50 N vs ~30 N at equator).
    """
    u, v = uv_local
    # Parametric latitude psi on the ellipse: u = b*cos(psi), v = a*sin(psi)
    sin_psi = np.clip(abs(v) / semi_a, 0.0, 1.0)
    return f_equator + (f_pole - f_equator) * (sin_psi ** 2)

def find_elliptical_contact(egg_center, semi_b, semi_a, tilt_rad, base_pos, side="left"):
    """Finds first contact angle theta_c where fingertip crosses ellipse boundary g(p) = 0."""
    def gap(th):
        tip = finger_fk(th, base_pos, side)[-1]
        g_val, _, _ = egg_level_set_and_normal(tip, egg_center, semi_b, semi_a, tilt_rad)
        return g_val

    thetas = np.linspace(-np.deg2rad(45), np.deg2rad(90), 600)
    gaps = np.array([gap(th) for th in thetas])

    for i in range(len(gaps) - 1):
        if gaps[i] >= 0 and gaps[i + 1] <= 0:
            th_c = brentq(gap, thetas[i], thetas[i + 1])
            joints = finger_fk(th_c, base_pos, side)
            tip = joints[-1]
            _, n_in, uv = egg_level_set_and_normal(tip, egg_center, semi_b, semi_a, tilt_rad)
            return th_c, joints, tip, n_in, uv
    raise ValueError(f"Elliptical egg is out of reach for the {side} 1-DOF finger.")

def analyze_elliptical_pinch(
    egg_center,
    semi_b=0.0215,       # 4.3 cm equatorial diameter
    semi_a=0.0285,       # 5.7 cm polar length
    tilt_deg=0.0,        # 0 deg = upright vertical egg; 90 deg = horizontal sideways egg
    motor_torque=0.95,   # N·m per motor
    mu=0.35,
    egg_mass=0.060,
    f_equator=30.0,
    f_pole=50.0,
):
    base_L = np.array([-0.055, 0.0])
    base_R = np.array([0.055, 0.0])
    tilt_rad = np.deg2rad(tilt_deg)

    th_L, joints_L, p_L, n_L, uv_L = find_elliptical_contact(egg_center, semi_b, semi_a, tilt_rad, base_L, "left")
    th_R, joints_R, p_R, n_R, uv_R = find_elliptical_contact(egg_center, semi_b, semi_a, tilt_rad, base_R, "right")

    # Local shell fracture force at each contact point
    f_crack_L = directional_fracture_force(uv_L, semi_b, semi_a, f_equator, f_pole)
    f_crack_R = directional_fracture_force(uv_R, semi_b, semi_a, f_equator, f_pole)

    # Opposing grasp chord & friction cone check
    u_LR = (p_R - p_L) / np.linalg.norm(p_R - p_L)
    angle_L = np.arccos(np.clip(np.dot(n_L, u_LR), -1.0, 1.0))
    angle_R = np.arccos(np.clip(np.dot(n_R, -u_LR), -1.0, 1.0))
    cone_half = np.arctan(mu)
    force_closure = (angle_L <= cone_half) and (angle_R <= cone_half)

    # Upward tangential unit vectors (+Y) for gravity support
    t_L = np.array([-n_L[1], n_L[0]])
    if t_L[1] < 0:
        t_L = -t_L
    t_R = np.array([-n_R[1], n_R[0]])
    if t_R[1] < 0:
        t_R = -t_R

    # Normal forces from motor torque via Jacobian transpose
    lever_L = np.dot(finger_jacobian(th_L, base_L, "left"), n_L)
    lever_R = np.dot(finger_jacobian(th_R, base_R, "right"), n_R)

    Fn_L = motor_torque / lever_L
    Fn_R = motor_torque / lever_R
    Fn_pinch = min(Fn_L, Fn_R)

    weight = egg_mass * 9.81
    vertical_friction = mu * Fn_pinch * (t_L[1] + t_R[1])
    holds_weight = force_closure and (vertical_friction >= weight)

    Fn_min_hold = weight / (mu * (t_L[1] + t_R[1])) if mu > 0 else np.inf
    tau_min_hold = Fn_min_hold * max(lever_L, lever_R)
    # Maximum safe torque is limited by whichever contact point reaches its local breaking force first
    tau_max_crack = min(f_crack_L * lever_L, f_crack_R * lever_R)

    return {
        "joints_L": joints_L, "joints_R": joints_R,
        "p_L": p_L, "p_R": p_R, "n_L": n_L, "n_R": n_R,
        "Fn_pinch": Fn_pinch,
        "f_crack_L": f_crack_L, "f_crack_R": f_crack_R,
        "force_closure": force_closure,
        "holds_weight": holds_weight,
        "tau_min_hold": tau_min_hold,
        "tau_max_crack": tau_max_crack,
        "tilt_deg": tilt_deg,
    }

# --- Compare Upright (Equatorial Pinch) vs. Horizontal (Polar Pinch) ---
egg_c = np.array([0.0, 0.078])
res_upright = analyze_elliptical_pinch(egg_c, tilt_deg=0.0, motor_torque=1.2)
res_polar = analyze_elliptical_pinch(egg_c, tilt_deg=90.0, motor_torque=1.2)

for label, r in [("Upright Egg (Equatorial Pinch, 0°)", res_upright),
                 ("Sideways Egg (Polar Pinch, 90°)", res_polar)]:
    print(f"=== {label} ===")
    print(f"  Local Shell Limit (L/R):  {r['f_crack_L']:.1f} N / {r['f_crack_R']:.1f} N")
    print(f"  Pinch Normal Force (Fn):  {r['Fn_pinch']:.2f} N")
    print(f"  Force Closure Valid:      {r['force_closure']}")
    print(f"  Safe Motor Torque Window: {r['tau_min_hold']:.3f} N·m  to  {r['tau_max_crack']:.2f} N·m\n")

# --- Side-by-Side Visualization ---
fig, axes = plt.subplots(1, 2, figsize=(12, 6))
configs = [("Upright Egg (0° Tilt — Equator Contact)", res_upright),
           ("Horizontal Egg (90° Tilt — Pole Contact)", res_polar)]

for ax, (title, res) in zip(axes, configs):
    ellipse = Ellipse(
        xy=egg_c * 100,
        width=2 * 2.15,   # 2 * semi_b (cm)
        height=2 * 2.85,  # 2 * semi_a (cm)
        angle=res["tilt_deg"],
        facecolor="#f7d08a", edgecolor="#c9933b", lw=2, label="Elliptical Egg"
    )
    ax.add_patch(ellipse)
    ax.plot([-5.5, 5.5], [0, 0], "-", lw=8, color="#444444", label="Palm Base")

    for side, j_key in [("Left Finger", "joints_L"), ("Right Finger", "joints_R")]:
        j_cm = res[j_key] * 100
        ax.plot(j_cm[:, 0], j_cm[:, 1], "o-", lw=5, markersize=7, label=side)

    pL_cm, pR_cm = res["p_L"] * 100, res["p_R"] * 100
    ax.plot([pL_cm[0], pR_cm[0]], [pL_cm[1], pR_cm[1]], ":", color="#2ca02c", lw=1.8, label="Grasp Chord")

    scale = 0.08
    ax.quiver(*pL_cm, *(res["n_L"] * res["Fn_pinch"] * scale), angles="xy", scale_units="xy", scale=1, color="#d9534f", width=0.012)
    ax.quiver(*pR_cm, *(res["n_R"] * res["Fn_pinch"] * scale), angles="xy", scale_units="xy", scale=1, color="#d9534f", width=0.012,
              label=f"Fn = {res['Fn_pinch']:.1f} N (Limit: {res['f_crack_L']:.0f} N)")

    ax.set_xlim(-8.5, 8.5)
    ax.set_ylim(-1, 12)
    ax.set_aspect("equal")
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.set_title(f"{title}\nSafe Torque: {res['tau_min_hold']:.2f}–{res['tau_max_crack']:.2f} N·m")
    ax.set_xlabel("X (cm)")
    ax.set_ylabel("Y (cm)")
    ax.legend(loc="lower right", fontsize=8.5)

plt.tight_layout()
plt.show()
