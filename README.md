# Muscleup

ME 133a Final Project, Samuel Xie and Karen Zhou, December 2026

The Unitree G1 humanoid hangs from a bar in RViz and does a muscleup in a 13 s loop, including hang, pullup, press up to straight arm support, and lower back down. We plan the pelvis path and where the hands grab the bar. A whole body velocity IK keeps both hands on the bar and every joint inside its limits, and the rest of the body follows.

The inputs are sliders, which can move the hang and support heights, and split the bar into two uneven bars, on purpose past where the arms can reach. What we think makes this project interesting is that case where hands stay on the bar, torso stops at the edge of reach, and when the target comes back the normal motion resumes. A second demo, the typewriter, does a pullup and swings side to side along the bar until a wrist limit stops it.

![Default muscleup in RViz](docs/media/muscleup_sliders.jpg)

Figure 1: Default muscleup in RViz pressing up toward straight arm support, with slider window at start values hang −0.78, support +0.19, bar offset 0

| (a) uneven bars | (b) typewriter |
|---|---|
| ![Uneven bars](docs/media/uneven_bars.jpg) | ![Typewriter](docs/media/typewriter.jpg) |

Figure 2: (a) bar offset slider splits bar into two short bars, the arm on the higher bar runs out first at the hang and torso shifts toward the high bar by itself (b) torso swung toward one hand, wrist roll hits ±1.97 rad from about A = 0.20 and torso stops short sideways

## Running it

Needs ROS 2 (`rclpy`, `rviz2`, `robot_state_publisher`, `tf2_ros`, `urdf_parser_py`), `numpy`, `tkinter` for the slider window, the ME 133a `utils` package (`TransformHelpers`, `TrajectoryUtils`) and `g1_description` for the meshes. The URDF is Unitree's `g1_29dof` with hands, not edited.

```bash
cd ~/robotws/src
git clone https://github.com/karenz50/me133a_final_project_muscleup.git muscleup
cd ~/robotws
colcon build --symlink-install
source install/setup.bash

ros2 launch muscleup final.launch.py                                        # muscleup
ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz   # typewriter
ros2 launch muscleup final.launch.py bottom:=-1.0 top:=0.4 offset:=0.3      # start past reach
```

The `bottom`, `top`, `offset` and `sideways` launch args set where the sliders start.

| Slider | Launch arg | Range (m) | Start | Changes |
|---|---|---|---|---|
| Hang height | `bottom` | −1.20 to −0.50 | −0.78 | pelvis z at the HANG waypoints |
| Support height | `top` | −0.05 to +0.60 | +0.19 | pelvis z at the SUPPORT waypoints |
| Bar offset dz | `offset` | ±0.40 | 0 | right grip up dz/2, left grip down dz/2 |
| Typewriter amplitude A | `sideways` | 0 to 0.40 | 0 | pelvis y swing |

Starts −0.78 and +0.19 are edges of reach we found in RViz, and far ends are well past reach.

## How it works

Nothing holds the pelvis, so the base floats and the hands are the only fixed points, meaning the body only moves because the pelvis moves. An actual hand can roll around a bar, and in a muscleup the wrists have to roll over the top of it, so the grip can't fix the whole hand. There's no dynamics, but gravity still matters for what is believable, so we pick the pelvis path so the center of mass stays roughly over the bar, since hands that can roll on the bar can't hold an off center body.

### Trajectories

We never plan joint angles. Each motion is a list of waypoints that set pelvis position relative to the bar, pelvis pitch β and grip offsets, and each field cubic splines between waypoints.

| Waypoint | x | z | pitch β | Pose |
|---|---|---|---|---|
| HANG | −0.03 | −0.78 | 0 | hanging, arms nearly straight |
| PULL | −0.11 | −0.45 | −0.20 | top of the pullup, leaning back to clear the bar |
| DIP | −0.10 | −0.15 | 0 | chest passing the bar |
| SUPPORT | −0.09 | +0.19 | +0.30 | straight arm support, leaning forward |

The muscleup loops HANG (0 to 1.5 s), PULL (3.5), DIP (5.0), SUPPORT (6.5 to 8.5), DIP (10.0), PULL (11.5), HANG (13.0). Interior waypoints get velocity so the body goes through PULL and DIP without stopping, and the fastest the pelvis moves is 0.30 m/s in the press. Sliders don't touch the IK, they move toward the window's value by at most 0.3 m/s and rewrite waypoints, so a drag won't ask for anything faster than the normal motion.

### Tasks

The IK solves 23 unknowns, pelvis (6), waist (3) and each arm (7 + 7). Legs are published at 0 and fingers at fixed angles that wrap the bar.

| Task | Rows | Priority |
|---|---|---|
| Grip | 10 | primary |
| Joint at a limit | 0 to 17 | primary |
| Torso (pelvis pose) | 6 | task t |
| Waist straight | 3 | task t |
| Joint goal | (4 left) | null space of t |

We fix 5 of each hand's 6 coordinates, grip point (3 rows) and direction of palm axis a, which has to lie along the bar (2 rows).

$$
e_\text{grip} = \begin{bmatrix} p_\text{target} - p_g \\ (a \times \hat y)_x \\ (a \times \hat y)_z \end{bmatrix}
$$

Dropping the ω<sub>y</sub> row means the grip doesn't care how far the hand has rolled around the bar. We don't give the roll a target and instead let the solver pick, with wrist goals pulling on it and wrist roll limits stopping it. The priority is grip first, torso and waist second, joint goal last. This is because the robot falls if the hands come off the bar, while torso a few cm off its path is just a slightly different muscleup.

### One 10 ms step

1. Build J<sub>p</sub>, ẋ<sub>r,p</sub> (grip) and J<sub>t</sub>, ẋ<sub>r,t</sub> (grip, torso, waist) from FK and error of the last tick. Cap torso error at e<sub>max</sub> = 0.10
2. Joint goal: q̇<sub>g</sub> = λ<sub>s</sub>K(q<sub>goal</sub> − q), zero on the pelvis
3. Secondary: q̇<sub>t</sub> = J<sub>t</sub><sup>†</sup>ẋ<sub>r,t</sub> + (I − J<sub>t</sub><sup>†</sup>J<sub>t</sub>)q̇<sub>g</sub>
4. Speed cap: q̇<sub>t</sub> ← q̇<sub>t</sub> · min(1, v<sub>max</sub>/f(q̇<sub>t</sub>)), v<sub>max</sub> = 2.5
5. Primary: q̇<sub>c</sub> = J<sub>p</sub><sup>†</sup>ẋ<sub>r,p</sub> + (I − J<sub>p</sub><sup>†</sup>J<sub>p</sub>)q̇<sub>t</sub>
6. If a joint would land past a limit, add its row to primary and go back to 3
7. Integrate pelvis and joints, run FK and store error for next tick

Every task uses ẋ<sub>r</sub> = ẋ<sub>d</sub> + λe with λ = 20, and both inverses are damped, γ<sub>t</sub> = 0.05 and γ<sub>p</sub> = 0.02. When torso target is out of reach, the damped least squares in step 3 trades the rows off and hands would drift. Step 5 puts them back, so the grip is met every tick and the torso takes all of the error. We keep grip rows in task t too, so the secondary looks for a torso motion the hands can follow. When we tried it without them, the torso wandered far off its path even in the normal muscleup.

The G1 elbow is 0 when bent 90° and 1.45 rad when straight, but the URDF allows 2.09, which bends the arm backwards. At exactly 1.45 the elbow column stops changing the reach and an arm stopped there can get stuck, so we lowered the limit to 1.30 rad, which still looks straight.

### What happened without each piece

Our first version put every row in one damped least squares solve with equal weights. Out of reach, error got split between pelvis and hands and the hands visibly slid off the bar. They stay on with grip as the primary task.

| Piece | What Happened Without It |
|---|---|
| Damped inverse | joints chatter back and forth every tick once arms are straight |
| Elbow bend goal | elbow stays at lock and motion never goes back to normal |
| Elbow lock at 1.30 | elbows go past straight and end up bent backwards |
| Torso error cap | with a large error waist folds over to its limit |
| Speed cap | joints spin very fast when hang is far past reach |
| Slider rate limit | slider jump throws hands off the bar for a moment |

The caps don't do anything in the normal muscleup, they only act out of reach. Because of the error cap, a hang far past reach looks the same as one just past it.

## Code

ROS 2 package is `muscleup/`: `robot.py` (joints, limits, bar/grip geometry, joint goal), `KinematicChain.py`, `ik.py` (solver), `scenarios.py` (waypoints, slider hooks), `node.py` (100 Hz node, slider window). `launch/final.launch.py` starts RViz, `robot_state_publisher` and the node.

We don't model forces and torques (whether the G1's shoulders could actually lift it), dynamics and swinging, collisions with the bar, and finger contact.

Full report with the Jacobian derivation, tuning and analysis: [ME_133a_Final_Project_Report.pdf](ME_133a_Final_Project_Report.pdf)
