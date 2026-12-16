# Muscleup: a Unitree G1 humanoid doing a muscleup in RViz

**ME 133a Final Project** · Samuel Xie & Karen Zhou · December 2026

A Unitree G1 humanoid hangs from a bar and does a full **muscleup** in a 13 s loop: hang, pull up, press to straight arm support, and lower back down. No joint angle is ever planned by hand. We plan only the **pelvis path** and **where the hands hold the bar**. A **whole body, prioritized velocity IK** works out the other 23 DOFs every 10 ms, keeps both hands on the bar and keeps every joint inside its limits.

You can push the motion **past what the robot can reach** with live sliders: hang too low, press too high, split the bar into two uneven bars, or swing side to side. The hands stay on the bar, the torso stops cleanly at the edge of reach, and the normal motion comes back as soon as the target is reachable again.

<p align="center">
  <img src="docs/media/muscleup_sliders.jpg" width="900" alt="G1 pressing up toward straight arm support in RViz, with the muscleup slider window open">
  <br>
  <em>The default muscleup pressing up toward straight arm support. Slider window at its start values: hang −0.78 m, support +0.19 m, bar offset 0.</em>
</p>

---

## Demos

<table>
  <tr>
    <td align="center" width="50%">
      <img src="docs/media/uneven_bars.jpg" alt="G1 holding two uneven bars, one hand high and one low">
      <br><b>Uneven bars</b><br>
      <sub>The bar offset slider splits the bar in two. At the hang, the arm on the higher bar runs out of reach first. The torso moves toward the high bar without being told to.</sub>
    </td>
    <td align="center" width="50%">
      <img src="docs/media/typewriter.jpg" alt="G1 at the top of a pullup, torso swung toward one hand">
      <br><b>Typewriter</b><br>
      <sub>Pull up, then swing side to side along the bar. The forearm twists to keep the palm along the bar until wrist roll hits its ±1.97 rad limit (from amplitude A ≈ 0.20 m). After that the torso stops short sideways.</sub>
    </td>
  </tr>
</table>

### What it handles

- **Floating base.** Nothing holds the pelvis. The hands are the only fixed points, and the pelvis pose is solved together with the arms.
- **Grip with free roll.** Each hand fixes 5 of its 6 coordinates. Roll about the bar is left free, so the wrists turn over the top of the bar with no scripted roll, and the fixed finger angles stay wrapped.
- **Straight arm singularity.** With the hang too low or the support too high, the hands stay on, the torso stops at the edge of reach, nothing chatters, and the motion recovers fully.
- **Joint limits as hard constraints** with zero overshoot. An elbow lock keeps a straight arm from getting stuck or bending backwards.
- **Every slider at its extreme at once.** The hands stay on, the joints stay smooth, only the elbows sit at a limit, and a reset brings back the normal muscleup.
- **Live, rate limited sliders** with their rates fed forward. Every loop looks the same as the one before.

---

## How it works

### Plan the body, not the joints

Each motion is a list of waypoints for the pelvis position (relative to the bar), the pelvis pitch β and the grip offsets. Every field is a cubic spline through its waypoints. Waypoints inside a motion get a nonzero velocity, so the body passes through PULL and DIP without stopping. We choose the pelvis path so the center of mass stays about over the bar, because hands that can roll on a bar can't hold up an off center body.

| Waypoint | x (m) | z (m) | pitch β (rad) | Pose |
|---|---|---|---|---|
| HANG | −0.03 | −0.78 | 0 | hanging, arms nearly straight |
| PULL | −0.11 | −0.45 | −0.20 | top of the pullup, leaning back to clear the bar |
| DIP | −0.10 | −0.15 | 0 | chest passing the bar |
| SUPPORT | −0.09 | +0.19 | +0.30 | straight arm support, leaning forward |

**Loop timing:** HANG (0–1.5 s) → PULL (3.5) → DIP (5.0) → SUPPORT (6.5–8.5) → DIP (10.0) → PULL (11.5) → HANG (13.0). The pelvis peaks at 0.30 m/s in the press.

### Task priority

The solver has 23 unknowns: pelvis twist (6), waist (3) and two 7-DOF arms. The legs and fingers don't move the hands or the pelvis, so they are published at fixed angles.

| Priority | Task | Rows | Why |
|---|---|---|---|
| **1 (primary)** | **Grip**: grip point + palm axis along the bar, both hands | 10 | the robot falls if a hand comes off |
| | **Joint at a limit**: added only when a joint would go past it | 0–17 | hard limits, zero overshoot |
| **2 (task t)** | **Torso**: pelvis pose follows the plan | 6 | a few cm off the path is still a muscleup |
| | **Waist straight** | 3 | without it, waist pitch drifts to its limit |
| **3 (null space)** | **Joint goal**: elbows tucked, forearms not unwound | — | picks the 2 leftover DOF per arm (elbow swivel and roll about the bar) |

The grip error for one hand fixes the grip point and makes the palm axis *a* line up with the bar direction ŷ:

$$
e_\text{grip} = \begin{bmatrix} p_\text{target} - p_g \\ (a \times \hat y)_x \\ (a \times \hat y)_z \end{bmatrix}
$$

We drop the ω<sub>y</sub> row on purpose, so the grip doesn't care how far the hand has rolled around the bar. The solver picks the roll. The wrist goals pull on it and the wrist roll limits stop it.

### One 10 ms IK step

```text
1. Build J_p, ẋ_r,p (grip + limit rows) and J_t, ẋ_r,t (grip + torso + waist).
   ẋ_r = ẋ_d + λe,  λ = 20.  Cap the torso error at e_max = 0.10.
2. Joint goal:  q̇_g = λ_s K (q_goal − q)                      (zero on the pelvis)
3. Secondary:   q̇_t = J_t† ẋ_r,t + (I − J_t† J_t) q̇_g          (damped, γ_t = 0.05)
4. Speed cap:   q̇_t ← q̇_t · min(1, v_max / max speed),  v_max = 2.5
5. Primary:     q̇_c = J_p† ẋ_r,p + (I − J_p† J_p) q̇_t          (damped, γ_p = 0.02)
6. If a joint would land past a limit → add its row to the primary, go back to 3
7. Integrate the floating base and the joints, run FK, store the error for the next tick
```

Step 5 is what keeps the hands on: multiplying by J<sub>p</sub> gives J<sub>p</sub>q̇<sub>c</sub> ≈ ẋ<sub>r,p</sub>. **The grip is met every tick, and the torso takes all of the error.** The grip rows are also kept in the secondary task, so the secondary searches for torso motions the hands can follow. Without them, the torso wandered far off its path even in the normal muscleup.

### Why each piece is there

Our first version solved every row together with equal weights. When the target was out of reach, the error was split between the pelvis and the hands, and the hands visibly slid off the bar. Taking out one piece at a time showed what each one does:

| Piece | What happens without it |
|---|---|
| Damped inverse | joints chatter back and forth every tick once the arms are straight |
| Grip as primary | out of reach, the hands slide off the bar |
| Elbow bend goal | the elbow stays at its lock and the motion never goes back to normal |
| Elbow lock at 1.30 rad | the elbows go past straight and end up bent backwards |
| Torso error cap | with a large error, the waist folds over to its limit |
| Speed cap | joints spin very fast when the hang is far past reach |
| Slider rate limit | a slider jump throws the hands off the bar for a moment |

None of the caps does anything during the normal muscleup. They only act when a target is out of reach.

---

## Running it

### Requirements

- ROS 2 with `rclpy`, `rviz2`, `robot_state_publisher`, `tf2_ros`, `urdf_parser_py`
- Python 3 with `numpy` and `tkinter` (for the slider window)
- The ME 133a course `utils` package (`TransformHelpers`, `TrajectoryUtils`) in the same workspace
- `g1_description` for the G1 meshes. The URDF is Unitree's unmodified `g1_29dof` with hands, at [urdf/g1_29dof_hands.urdf](urdf/g1_29dof_hands.urdf).

### Build

```bash
cd ~/robotws/src
git clone https://github.com/karenz50/me133a_final_project_muscleup.git muscleup
cd ~/robotws
colcon build --symlink-install
source install/setup.bash
```

### Launch

```bash
# default muscleup, side view
ros2 launch muscleup final.launch.py

# typewriter demo
ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz

# start already past reach (slider start values can be set from the command line)
ros2 launch muscleup final.launch.py bottom:=-1.0 top:=0.4 offset:=0.3
```

### Sliders

A slider window opens with RViz. Slider values are rate limited to 0.3 m/s (the muscleup's own peak pelvis speed) and only rewrite waypoints. They never reach into the IK directly. Each range goes well past reach on purpose.

| Slider | Launch arg | Range (m) | Start | Effect |
|---|---|---|---|---|
| Hang height | `bottom` | −1.20 to −0.50 | −0.78 | pelvis z at the HANG waypoints |
| Support height | `top` | −0.05 to +0.60 | +0.19 | pelvis z at the SUPPORT waypoints |
| Bar offset | `offset` | ±0.40 | 0 | right bar up dz/2, left bar down dz/2 |
| Typewriter amplitude | `sideways` | 0 to 0.40 | 0 | how far the pelvis swings along y |

---

## Repository layout

```
muscleup/
├── robot.py            joints, limits, bar and grip geometry, joint goal
├── KinematicChain.py   pelvis → waist → arm → palm chains (FK + Jacobians)
├── ik.py               prioritized damped least squares solver
├── scenarios.py        waypoints, splines, slider hooks (muscleup, typewriter)
└── node.py             100 Hz ROS 2 node + tk slider window
launch/final.launch.py  RViz + robot_state_publisher + node
rviz/                   side view and front view configs
urdf/                   G1 29-DOF URDF with hands
```

---

## Limitations

This is kinematics only. We don't model forces and torques (whether the G1's shoulders could really lift it), dynamics or swinging, collisions with the bar, or finger contact.

## Report

The full write-up has the Jacobian derivation, the tuning process and the analysis: **[ME_133a_Final_Project_Report.pdf](ME_133a_Final_Project_Report.pdf)**
