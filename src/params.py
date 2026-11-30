"""
params.py
---------
Hardware constants and derived physical properties for the DJI F450 quadcopter.
"""

from dataclasses import dataclass, field
import math


@dataclass
class QuadParams:
    """
    Stores fixed drone properties and automatically computes derived values
    once the object is created.
    """

    # --- Fundamental / Datasheet Values (do not change during flight) ---
    m: float = 1.15                  # Total mass (kg)[cite: 1]
    g: float = 9.81                  # Gravity acceleration (m/s^2)[cite: 1]
    wheelbase: float = 0.450         # Diagonal distance motor-to-motor (m)[cite: 1]
    num_rotors: int = 4              # Four rotors in X-configuration[cite: 1]

    Ixx: float = 0.01275             # Roll moment of inertia (kg*m^2)[cite: 1]
    Iyy: float = 0.01275             # Pitch moment of inertia (kg*m^2)[cite: 1]
    Izz: float = 0.02423             # Yaw moment of inertia (kg*m^2)[cite: 1]

    kv_rpm_per_v: float = 960.0      # Motor speed constant (RPM per Volt)[cite: 1]
    voltage_nom: float = 14.8        # 4S LiPo nominal voltage (V)[cite: 1]
    load_speed_ratio: float = 0.75   # Loaded speed factor under prop drag (75%)[cite: 1]
    max_thrust_per_rotor_g: float = 710.0  # Max thrust per motor (grams)[cite: 1]

    km_to_kf_ratio: float = 0.015    # Estimated yaw-drag to thrust ratio[cite: 1]
    max_safe_tilt_deg: float = 35.0  # Safe pitch/roll limit in degrees[cite: 1]
    omega_min: float = 150.0         # Minimum idle rotor speed (rad/s)[cite: 1]

    # --- Derived Values (filled in automatically by __post_init__) ---
    L: float = field(init=False)              # Arm length from center to motor (m)[cite: 1]
    d: float = field(init=False)              # Effective roll/pitch lever arm (m)[cite: 1]
    T_max: float = field(init=False)          # Max thrust per rotor (N)[cite: 1]
    T_total_max: float = field(init=False)    # Max combined thrust of 4 rotors (N)[cite: 1]
    omega_max: float = field(init=False)      # Max loaded rotor speed (rad/s)[cite: 1]
    omega_max_sq: float = field(init=False)   # Max rotor speed squared ((rad/s)^2)[cite: 1]
    omega_min_sq: float = field(init=False)   # Min rotor speed squared ((rad/s)^2)[cite: 1]
    kf: float = field(init=False)             # Thrust coefficient (N*s^2/rad^2)[cite: 1]
    km: float = field(init=False)             # Yaw torque coefficient (N*m*s^2/rad^2)[cite: 1]
    T_hover: float = field(init=False)        # Total thrust to hover (N)[cite: 1]
    F_hover: float = field(init=False)        # Thrust per rotor at hover (N)[cite: 1]
    omega_hover: float = field(init=False)    # Rotor speed at hover (rad/s)[cite: 1]
    omega_hover_sq: float = field(init=False) # Rotor speed squared at hover ((rad/s)^2)[cite: 1]
    twr: float = field(init=False)            # Thrust-to-weight ratio[cite: 1]
    max_safe_tilt_rad: float = field(init=False)     # Safe tilt in radians
    max_physical_tilt_rad: float = field(init=False) # Theoretical max tilt in radians[cite: 1]

    def __post_init__(self) -> None:
        # Runs right after __init__ sets the fundamental fields above.
        self.L = self.wheelbase / 2.0
        self.d = self.L / math.sqrt(2.0)  # L * sin(45 deg)[cite: 1]

        self.T_max = (self.max_thrust_per_rotor_g / 1000.0) * self.g
        self.T_total_max = self.num_rotors * self.T_max

        loaded_rpm = self.kv_rpm_per_v * self.voltage_nom * self.load_speed_ratio
        self.omega_max = loaded_rpm * (2.0 * math.pi / 60.0)

        self.omega_max_sq = self.omega_max ** 2
        self.omega_min_sq = self.omega_min ** 2

        self.kf = self.T_max / self.omega_max_sq
        self.km = self.km_to_kf_ratio * self.kf

        self.T_hover = self.m * self.g
        self.F_hover = self.T_hover / self.num_rotors
        self.omega_hover_sq = self.F_hover / self.kf
        self.omega_hover = math.sqrt(self.omega_hover_sq)

        self.twr = self.T_total_max / self.T_hover
        self.max_safe_tilt_rad = math.radians(self.max_safe_tilt_deg)
        self.max_physical_tilt_rad = math.acos(1.0 / self.twr)