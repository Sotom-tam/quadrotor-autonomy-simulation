## 1. Vehicle Overview & Modeling Assumptions

This simulation models a **DJI Flame Wheel F450** quadcopter in an **X-configuration** powered by the **DJI E305 propulsion system** on a 4S LiPo battery.

### Hardware & Physical Parameters
* **Frame & Layout:** DJI Flame Wheel F450 in **X-configuration** (nose points between the two front arms at a 45° offset).
  * **Wheelbase (diagonal):** $450\text{ mm}$
  * **Arm length ($L$):** $0.225\text{ m}$ (center of mass to each motor)
  * **Effective pitch/roll lever arm (d) :** $L \sin(45^\circ) \approx 0.159\text{ m}$
* **Total Mass ($m$):** $1.15\text{ kg}$ (ready-to-fly weight including battery and electronics)
* **Motors:** $4 \times$ DJI 2312E ($960\text{ KV}$) brushless motors
* **Propellers:** $4 \times$ DJI 9450 ($9.4 \times 5.0\text{ in}$ / $0.239\text{ m}$ diameter)
* **Battery:** 4S LiPo ($14.8\text{ V}$ nominal)
  * **Theoretical no-load max speed:** $960\text{ KV} \times 14.8\text{ V} \approx 14,200\text{ RPM}$ ($\approx 1,487\text{ rad/s}$)
  * **Estimated loaded max speed:** $\approx 11,000\text{ RPM}$ ($\approx 1,152\text{ rad/s}$) under propeller drag


| Symbol | Meaning | Value | Units | Code name | Status / source |
|---|---|---|---|---|---|
| $m$ | total mass | 1.15 | kg | `m` | Paper-measured (UMONS, F450 + 2312E build) |
| $g$ | gravity | 9.81 | m/s² | `g` | Constant |
| $L$ | motor distance from centre | 0.225 | m | `L` | Datasheet (450 mm diagonal / 2) |
| $d$ | lever arm, $L/\sqrt{2}$ | 0.159 | m | `d` | Derived; matches paper's 0.16 m |
| $I_{xx}, I_{yy}$ | roll/pitch inertia | 0.01275 | kg·m² | `Ixx`, `Iyy` | Paper-calculated (idealised shapes) |
| $I_{zz}$ | yaw inertia | 0.02423 | kg·m² | `Izz` | Paper-calculated (idealised shapes)|
| $T_{max}$ | max thrust per rotor | 6.97 | N | `T_max` | Datasheet, 710 g @ 14.8 V |
| $\omega_{max}$ | max rotor speed | 1116 | rad/s | `ω_max` | ESTIMATED (75% of KV × 14.8 V) |
| $k_f$ | thrust coefficient | 5.6e-6 | N·s²/rad² | `kf` | DERIVED from $T_{max}/\omega_{max}^2$ |
| $k_m$ | torque coefficient | TBD | N·m·s²/rad² | `km` | Not sourced yet |
### Notes on $k_f$
- Estimated from $T_{max}/\omega_{max}^2$ with an assumed $\omega_{max}$ (75% of KV × 14.8 V). Plausible range: 5.6e-6 to 1.0e-5 N·s²/rad².
- Paper value (8.2e-5) rejected: implies hover at ~1,770 rpm, ~8× too little thrust for a 9.4 in propeller. Cause unknown.
- To be replaced by a measured value if a thrust-stand dataset for the 2312E/9450 is found.

## 2. Rotational dynamics

Angular acceleration equals torque divided by inertia (Newton's second law for rotation):

$$\ddot{\phi} = \frac{\tau_\phi}{I_{xx}}$$

## Symbol table

| Symbol | Meaning | Units | Code name | Defined in |
|---|---|---|---|---|
| m | mass | kg | `m` | `params.py` |
| $I_{xx}$ | roll inertia | kg·m² | `Ixx` | `params.py` |
| d | motor lever arm, L/√2 | m | `d` | `params.py` |
| $\tau_\phi$ | roll torque | N·m | `τ_roll` | `mixer.py → torques()` |