# DJI F450 Quadcopter Physics, Limits & Control Reference

## 1. Vehicle Overview & Modeling Assumptions

This simulation models a **DJI Flame Wheel F450** quadcopter in an **X-configuration** powered by the **DJI E305 propulsion system** on a 4S LiPo battery.

### Hardware & Physical Parameters
* **Frame & Layout:** DJI Flame Wheel F450 in **X-configuration** (nose points between the two front arms at a 45° offset).
  * **Wheelbase (diagonal):** $450\text{ mm}$
  * **Arm length ($L$):** $0.225\text{ m}$ (center of mass to each motor)
  * **Effective pitch/roll lever arm ($d$):** $L \sin(45^\circ) \approx 0.159\text{ m}$
* **Total Mass ($m$):** $1.15\text{ kg}$ (ready-to-fly weight including battery and electronics)
* **Motors:** $4 \times$ DJI 2312E ($960\text{ KV}$) brushless motors
* **Propellers:** $4 \times$ DJI 9450 ($9.4 \times 5.0\text{ in}$ / $0.239\text{ m}$ diameter)
* **Battery:** 4S LiPo ($14.8\text{ V}$ nominal)
  * **Theoretical no-load max speed:** $960\text{ KV} \times 14.8\text{ V} \approx 14,208\text{ RPM}$ ($\approx 1,488\text{ rad/s}$)
  * **Estimated loaded max speed (75% rule):** $\approx 10,656\text{ RPM}$ ($\approx 1,116\text{ rad/s}$) under propeller drag

### Parameter Table

| Symbol | Meaning | Value | Units | Code name | Status / source |
| :--- | :--- | :--- | :--- | :--- | :--- |
| $m$ | Total mass | `1.15` | kg | `m` | Paper-measured (UMONS, F450 + 2312E build) |
| $g$ | Gravity | `9.81` | m/s² | `g` | Constant |
| $L$ | Motor distance from center | `0.225` | m | `L` | Datasheet ($450\text{ mm}$ diagonal / 2) |
| $d$ | Lever arm, $L/\sqrt{2}$ | `0.159` | m | `d` | Derived; matches paper's $0.16\text{ m}$ |
| $I_{xx}, I_{yy}$ | Roll/pitch inertia | `0.01275` | kg·m² | `Ixx`, `Iyy` | Paper-calculated (idealized shapes) |
| $I_{zz}$ | Yaw inertia | `0.02423` | kg·m² | `Izz` | Paper-calculated (idealized shapes) |
| $T_{\max}$ | Max thrust per rotor | `6.97` | N | `T_max` | Datasheet, $710\text{ g}$ @ $14.8\text{ V}$ |
| $\omega_{\max}$ | Max rotor speed (loaded) | `1116` | rad/s | `ω_max` | ESTIMATED (75% of $\text{KV} \times 14.8\text{ V}$) |
| $k_f$ | Thrust coefficient | `5.6e-6` | N·s²/rad² | `kf` | DERIVED from $T_{\max}/\omega_{\max}^2$ |
| $k_m$ | Torque coefficient | `TBD` | N·m·s²/rad² | `km` | Not sourced yet (typically $\approx 0.015 \times k_f$) |

### Notes on $k_f$
* Estimated from $T_{\max}/\omega_{\max}^2$ with an assumed $\omega_{\max}$ (75% of $\text{KV} \times 14.8\text{ V}$). Plausible range: $5.6 \times 10^{-6}$ to $1.0 \times 10^{-5}\text{ N}\cdot\text{s}^2/\text{rad}^2$.
* Paper value ($8.2 \times 10^{-5}$) rejected: implies hover at $\sim 1,770\text{ RPM}$, $\sim 8\times$ too little thrust for a 9.4 in propeller.
* To be replaced by a measured value if a thrust-stand dataset for the 2312E/9450 is found.

---

## 2. Step-by-Step Calculations for Derived Parameters

Here is the exact math showing how every derived number in the table above was calculated from the datasheet specs:

1. **Arm Length ($L$):**
   $$L = \frac{\text{Wheelbase}}{2} = \frac{0.450\text{ m}}{2} = 0.225\text{ m}$$

2. **Effective Roll/Pitch Lever Arm ($d$):**
   Because the motors sit at $45^\circ$ angles in an X-frame, only the perpendicular distance to the roll/pitch axis creates torque:
   $$d = L \sin(45^\circ) = \frac{0.225}{\sqrt{2}} \approx 0.1591\text{ m}$$

3. **Maximum Rotor Speed with Propeller ($\omega_{\max}$):**
   * **No-load RPM:** $960\text{ KV} \times 14.8\text{ V} = 14,208\text{ RPM}$
   * **Loaded RPM (75% due to air drag):** $14,208 \times 0.75 = 10,656\text{ RPM}$
   * **Convert RPM to rad/s:**
     $$\omega_{\max} = 10,656 \times \frac{2\pi}{60} \approx 1,115.9\text{ rad/s} \quad (\approx 1,116\text{ rad/s})$$

4. **Maximum Thrust per Rotor ($T_{\max}$):**
   Datasheet lists $710\text{ g}$ ($0.710\text{ kg}$) of thrust per motor at $14.8\text{ V}$:
   $$T_{\max} = 0.710\text{ kg} \times 9.81\text{ m/s}^2 = 6.965\text{ N} \quad (\approx 6.97\text{ N})$$
   * **All 4 rotors combined:** $T_{\text{total},\max} = 4 \times 6.965\text{ N} = 27.86\text{ N}$

5. **Thrust Coefficient ($k_f$):**
   Since single-rotor thrust follows $F = k_f \omega^2$, we divide max thrust by max speed squared:
   $$k_f = \frac{T_{\max}}{\omega_{\max}^2} = \frac{6.965}{(1115.9)^2} = \frac{6.965}{1,245,233} \approx 5.59 \times 10^{-6}\text{ N}\cdot\text{s}^2/\text{rad}^2$$

---

## 3. Drone Physical Limits & Operating Range

Knowing the hardware specs tells us the exact boundaries of what this F450 can and cannot do in the air.

### A. Hover Baseline (Carrying Full Weight)
To float still at a constant height, total upward lift must equal gravity ($m \cdot g$):
* **Total thrust needed to hover:**
  $$T_{\text{hover}} = m \cdot g = 1.15\text{ kg} \times 9.81\text{ m/s}^2 = 11.28\text{ N}$$
* **Thrust needed per rotor:**
  $$F_{\text{hover}} = \frac{11.28\text{ N}}{4} = 2.82\text{ N per rotor}$$
* **Motor speed needed to hover:**
  $$\omega_{\text{hover}} = \sqrt{\frac{F_{\text{hover}}}{k_f}} = \sqrt{\frac{2.82}{5.59 \times 10^{-6}}} \approx 710\text{ rad/s} \quad (\approx 6,781\text{ RPM})$$
* **Hover throttle percentage:**
  * **Thrust/Power usage:** $\frac{2.82\text{ N}}{6.97\text{ N}} = \mathbf{40.5\%}$ of max thrust capacity.
  * **RPM usage:** $\frac{6,781\text{ RPM}}{10,656\text{ RPM}} = \mathbf{63.6\%}$ of max RPM (because thrust grows with the *square* of RPM, 63.6% speed gives 40.5% thrust).

### B. Rotor Speed Range & Headroom (When One Rotor Affects the Others)
Each rotor runs inside a strict speed window: **$0\text{ rad/s}$ (off) to $1,116\text{ rad/s}$ (100% max)**.

Because the mixer works in **squared speed ($\omega^2$)** units:
* **Max ceiling ($\omega_{\max}^2$):** $1115.9^2$ = $1,245,233\text{ (rad/s)}^2$
* **Hover baseline ($\omega_{\text{hover}}^2$):** $701^2$ = $504,226\text{ (rad/s)}^2$
* **Room to speed UP (upward headroom):** $1,245,233 - 504,226 = \mathbf{+740,993\text{ (rad/s)}^2}$
* **Room to slow DOWN (downward headroom):** $504,226 - 0 = \mathbf{-504,226\text{ (rad/s)}^2}$

**When does one rotor have too much speed and affect the others?**
Whenever a maneuver (like fighting a big wind gust while climbing) pushes a rotor command **above $1,116\text{ rad/s}$** or **below $0\text{ rad/s}$**:
* For example, if you are climbing near full throttle ($\omega_{\text{base}} = 1,050\text{ rad/s}$) and the drone tries to pitch forward by adding $+100\text{ rad/s}$ to the back motors and subtracting $-100\text{ rad/s}$ from the front motors:
  * **Back motors** ask for $1,150\text{ rad/s}$, but hit the physical wall at **$1,116\text{ rad/s}$** (clipped!).
  * **Front motors** drop to **$950\text{ rad/s}$** as requested.
* **The side effect:** Because the back motors could not speed up enough while the front motors slowed down, **total upward thrust drops** (the drone sinks) and **pitch torque becomes weaker than requested**. In extreme wind, if one motor stays pegged at 100%, the drone loses balance control and flips.

### C. Maximum Tilt Angles (Pitch, Roll, and Yaw)
* **Maximum Pitch & Roll Angle (without losing height):**
  First, calculate the **Thrust-to-Weight Ratio (TWR)**:
  $$\text{TWR} = \frac{T_{\text{total},\max}}{T_{\text{hover}}} = \frac{27.86\text{ N}}{11.28\text{ N}} = 2.47$$
  At maximum tilt $\theta_{\max}$, all 4 motors run at 100% power just to keep the vertical slice of thrust equal to weight ($T_{\text{total},\max} \cos\theta_{\max} = mg$):
  $$\theta_{\max} = \arccos\left(\frac{1}{\text{TWR}}\right) = \arccos\left(\frac{1}{2.47}\right) \approx \mathbf{66.1^\circ}$$
  * *Practical software limit:* At $66.1^\circ$, zero motor headroom remains for wind gusts. Commercial flight controllers cap pitch/roll at **$30^\circ\text{ to }35^\circ$** (using $\sim 47\%$ throttle to hold altitude, leaving over half the motor power free for stabilization).
* **Maximum Forward Acceleration (at $35^\circ$ safe cap vs. $66.1^\circ$ physical limit):**
  * At $35^\circ$ safe cap: $a_{\max} = g \tan(35^\circ) = 9.81 \times 0.700 \approx \mathbf{6.87\text{ m/s}^2}$
  * At $66.1^\circ$ absolute limit: $a_{\max} = g \tan(66.1^\circ) \approx \mathbf{22.15\text{ m/s}^2}$
* **We can Yaw infinitely $360^\circ$**
  Unlike pitch and roll, yaw spins the drone flatly around its vertical axis without tilting thrust away from gravity. We can spin $360^\circ$ continuously in either direction as long as the CW and CCW rotor speed difference stays within the motor speed limits.

---

## 4. Fallback Logic: Handling Strong Wind & Motor Saturation

When wind gusts push the drone harder than the motors can handle, at least one motor command $\omega_i$ will try to exceed $\omega_{\max}$ ($1,116\text{ rad/s}$) or drop below $\omega_{\min}$ (an idle floor like $150\text{ rad/s}$ so props never stop mid-air).

Add this **3-tier fallback block** right after the Mixer and before sending speeds to the motors:

### Step 1: Desaturation (Prioritize Balance Over Height)
Keeping the drone upright (Roll/Pitch) is much more important than holding exact altitude—a drone that drops 1 meter can recover, while a drone that flips crashes.
1. Check if any motor speed squared $\omega_i^2$ exceeds $\omega_{\max}^2$ by an overflow amount $\Delta_{\text{over}} = \max(\omega_i^2) - \omega_{\max}^2$.
2. If $\Delta_{\text{over}} > 0$, **subtract $\Delta_{\text{over}}$ equally from all 4 motors**:
   $$\omega_{i,\text{new}}^2 = \omega_i^2 - \Delta_{\text{over}}$$
   * *Why this works:* Subtracting the same value from all 4 motors lowers altitude thrust slightly, **but keeps the exact left-right and front-back differences intact** so the drone stays level and refuses to flip.
3. Next, clamp every motor safely inside $[\omega_{\min}^2, \omega_{\max}^2]$ and pause the PID Integral ($I$) sum (**anti-windup**) so the controller doesn't build up massive stored error while saturated.

### Step 2: Angle & Climb Rate Throttling (Wind Too Strong to Move Forward)
If motor saturation happens for more than **0.5 seconds** (meaning the drone is fighting a heavy headwind):
1. **Shrink the max tilt cap** (e.g., drop $\theta_{\max}$ from $35^\circ$ down to $20^\circ$) and slow down climb speed so the drone stops trying to fight the wind aggressively and saves motor power for stability.

### Step 3: Emergency Failsafe (Sustained Loss of Authority)
If the drone still cannot hold its target angle within $\pm 15^\circ$ for more than **2 seconds** (wind exceeds physical capability of the F450):
1. **Switch from Position Hold to Attitude/Angle Mode:** Stop trying to hold GPS coordinates (let the drone drift safely with the wind instead of tilting dangerously into it).
2. **Initiate Controlled Descent:** Slowly reduce $T$ so the drone descends smoothly at $\sim 1.0\text{ m/s}$ to land rather than fighting until battery depletion or motor burnout.

---

## 5. Dynamics & Control Loop Equations

### A. Plant Dynamics (How Forces Move the Drone)
* **Vertical acceleration:**
  $$\ddot{z} = \frac{T \cos(\phi)\cos(\theta)}{m} - g$$
* **Horizontal accelerations (small-angle approximation):**
  $$\ddot{x} \approx g \cdot \theta, \qquad \ddot{y} \approx -g \cdot \phi$$
* **Rotational accelerations (Newton's second law for rotation):**
  $$\ddot{\phi} = \frac{\tau_\phi}{I_{xx}}, \qquad \ddot{\theta} = \frac{\tau_\theta}{I_{yy}}, \qquad \ddot{\psi} = \frac{\tau_\psi}{I_{zz}}$$

### B. Guidance Formulas (Desired Acceleration $\rightarrow$ Target Angle)
To move forward at desired acceleration $\ddot{x}_{\text{des}}$ or sideways at $\ddot{y}_{\text{des}}$ while holding altitude:
$$\theta_{\text{target}} = \arctan\left(\frac{\ddot{x}_{\text{des}}}{g}\right), \qquad \phi_{\text{target}} = \arctan\left(\frac{-\ddot{y}_{\text{des}}}{g}\right)$$
*(Clamp $\theta_{\text{target}}$ and $\phi_{\text{target}}$ to the safe tilt limit, e.g., $\pm 35^\circ$.)*

### C. Control Loop Formulas (Running Every $\Delta t$ Seconds)

1. **Compute Errors (Altitude Distance & Attitude Angles):**
   $$e_z = z_{\text{target}} - z, \qquad e_\phi = \phi_{\text{target}} - \phi, \qquad e_\theta = \theta_{\text{target}} - \theta, \qquad e_\psi = \psi_{\text{target}} - \psi$$

2. **PID Controllers (Discrete Loop Step $n$):**
   * **Altitude Thrust ($T$):**
     $$\Delta F_z = K_{p,z} e_{z,n} + K_{i,z} \sum_{k=0}^n e_{z,k}\Delta t + K_{d,z} \frac{e_{z,n} - e_{z,n-1}}{\Delta t}$$
     $$T = \frac{m g + \Delta F_z}{\cos(\phi)\cos(\theta)}$$
   * **Body Torques ($\tau_\phi, \tau_\theta, \tau_\psi$):**
     $$\tau_\phi = I_{xx} \left( K_{p,\phi} e_{\phi,n} + K_{i,\phi} \sum_{k=0}^n e_{\phi,k}\Delta t + K_{d,\phi} \frac{e_{\phi,n} - e_{\phi,n-1}}{\Delta t} \right)$$
     *(Same PID equation for pitch torque $\tau_\theta$ using $I_{yy}$, and yaw torque $\tau_\psi$ using $I_{zz}$.)*

3. **Motor Mixer (Thrust & Torques $\rightarrow$ 4 Rotor Speeds):**
   Convert physical commands into squared-speed terms:
   $$u_T = \frac{T}{4k_f}, \qquad u_\phi = \frac{\tau_\phi}{4dk_f}, \qquad u_\theta = \frac{\tau_\theta}{4dk_f}, \qquad u_\psi = \frac{\tau_\psi}{4k_m}$$
   Combine for each corner of the X-frame and take the square root:
   $$\begin{aligned} \omega_1 &= \sqrt{u_T + u_\phi - u_\theta - u_\psi} && \text{(Front-Left, CW)} \\ \omega_2 &= \sqrt{u_T - u_\phi - u_\theta + u_\psi} && \text{(Front-Right, CCW)} \\ \omega_3 &= \sqrt{u_T - u_\phi + u_\theta - u_\psi} && \text{(Back-Right, CW)} \\ \omega_4 &= \sqrt{u_T + u_\phi + u_\theta + u_\psi} && \text{(Back-Left, CCW)} \end{aligned}$$
   *(Pass $\omega_1 \dots \omega_4$ through the Section 4 Fallback/Desaturation block before sending to the ESCs.)*

---

## 6. Code Symbol Table

| Symbol | Meaning | Units | Code name | Defined in |
| :--- | :--- | :--- | :--- | :--- |
| $m$ | Total mass | kg | `m` | `params.py` |
| $g$ | Gravitational acceleration | m/s² | `g` | `params.py` |
| $L$ | Motor arm length | m | `L` | `params.py` |
| $d$ | Effective lever arm ($L/\sqrt{2}$) | m | `d` | `params.py` |
| $I_{xx}, I_{yy}, I_{zz}$ | Moments of inertia | kg·m² | `Ixx`, `Iyy`, `Izz` | `params.py` |
| $k_f$ | Rotor thrust coefficient | N·s²/rad² | `kf` | `params.py` |
| $k_m$ | Rotor yaw drag coefficient | N·m·s²/rad² | `km` | `params.py` |
| $\omega_{\max}$ | Max loaded rotor speed | rad/s | `ω_max` | `params.py` |
| $T$ | Total vertical thrust | N | `T` | `controller.py` |
| $\tau_\phi, \tau_\theta, \tau_\psi$ | Roll, pitch, yaw torques | N·m | `τ_roll`, `τ_pitch`, `τ_yaw` | `mixer.py → torques()` |
| $\omega_1 \dots \omega_4$ | Individual rotor speeds | rad/s | `omegas` | `mixer.py → allocate()` |
