from params import QuadParams
from mixer import mixer_omega_sq, omega_sq_to_speeds
from controller import compute_torques_from_errors, rotational_accelerations

p = QuadParams()

# Example roll/pitch/yaw errors at one loop step
tau_roll, tau_pitch, tau_yaw = compute_torques_from_errors(
    roll_err=0.05, roll_int=0.0, roll_deriv=0.0,
    pitch_err=-0.02, pitch_int=0.0, pitch_deriv=0.0,
    yaw_err=0.0, yaw_int=0.0, yaw_deriv=0.0,
    roll_gains=(4.0, 0.2, 0.5),
    pitch_gains=(4.0, 0.2, 0.5),
    yaw_gains=(2.0, 0.1, 0.2),
    p=p,
)

w_sq = mixer_omega_sq(p.T_hover, tau_roll, tau_pitch, tau_yaw, p)
w1, w2, w3, w4 = omega_sq_to_speeds(w_sq)
roll_acc, pitch_acc, yaw_acc = rotational_accelerations(tau_roll, tau_pitch, tau_yaw, p)

print(f"Torques (N*m): roll={tau_roll:.4f}, pitch={tau_pitch:.4f}, yaw={tau_yaw:.4f}")
print(f"Rotor speeds (rad/s): {w1:.1f}, {w2:.1f}, {w3:.1f}, {w4:.1f}")
print(f"Angular accels (rad/s^2): roll={roll_acc:.2f}, pitch={pitch_acc:.2f}, yaw={yaw_acc:.2f}")