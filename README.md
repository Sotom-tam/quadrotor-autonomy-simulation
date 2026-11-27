# quadrotor-autonomy-simulation
A physics-based quadrotor simulation exploring cascaded PID control, stable hovering, disturbance rejection, obstacle avoidance, and autonomous path following.
 simulated quadrotor that **plans a route around obstacles, then flies it accurately, even in wind.**

**Pipeline:**
Map and obstacles -> A* planner -> path smoothing -> guidance law -> position controller (outer loop) -> attitude controller (inner loop) -> quadrotor dynamics

**Order of work (decided):**
1. **Part 1 (starting now): quadrotor stabilisation and hover control.**
2. Part 2 (later): path planning and path following.

Part 2 summary (not started):
- Plan in 2D at a fixed altitude with A* on a grid map with obstacles. Stretch: compare with RRT*.
- Smooth the path (shortcutting plus a spline), because a quadrotor can't track sharp corners.
- Follow it with carrot-chasing or pure-pursuit guidance, and test 2-3 lookahead distances (smoothness vs corner-cutting trade-off).
- Wind-gust stress test.
- Possible Skydrop framing: a cargo drone flying a corridor, with a payload mass change or wind as the disturbance.

## 4. Part 1 aim: hover (the current focus)

**Aim:** Design and tune a cascaded PID controller that makes a simulated quadrotor take off, reach a target altitude, hold a level hover at a chosen point, and recover from disturbances (a tilt kick and a wind gust).

**Why this first:** every later task (path following) is built on a controller that can reliably hold attitude and position. If hover is weak, path following will be weak.

**Proposed success targets (adjustable, to confirm):**
- Altitude: settles to within 2% of the target in under about 3 s, overshoot under about 5%.
- Level hold: tilt recovers from a 5 degree disturbance in about 1 s.
- Position hold: steady-state error close to zero under constant wind (this is what the I term is for).
- Motor commands stay within realistic limits (no impossible thrust).

## 5. Concepts I've learned (and corrections made)

**Quadrotor basics**
- 4 rotors: two clockwise, two counter-clockwise, with same-direction rotors on diagonals. Their reaction torques cancel, so there's no net yaw.
- Ascend/descend: change all four together. Roll and pitch: speed up one side and slow the other. Yaw: speed up one diagonal pair and slow the other.
- A quadrotor can't move sideways without tilting first. To go forward, pitch forward.

**State and inputs**
- The state has 12 numbers: position (x, y, z), tilt angles (roll, pitch, yaw), and their rates (vx, vy, vz and the three angular rates).
- The inputs are the 4 rotor speeds (equivalently total thrust plus 3 torques, converted by a "mixer").
- The planning is in 2D, but the vehicle model is full 6-DOF.
