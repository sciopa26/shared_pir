# KUKA leg rehabilitation robot

Course project for Physically Interactive Robots (SDU).

**Goal:** design and test a simulated controller for a KUKA arm in an application we chose ourselves, leg rehabilitation.

A simulated 7-joint KUKA iiwa holds a lying patient's shin in a soft cuff and moves the leg through hip and knee flexion/extension. The robot uses Cartesian impedance control, so it behaves like a spring and damper around the planned path. It is a simulation only and does not show that the robot is safe for a patient.

## Which model we use

We use **`kuka_leg_impedance.slx`** (23 December), in `impedance_leg_handover/`. Its [own README](impedance_leg_handover/README.md) explains the blocks and settings.

| Item | Content |
|---|---|
| `impedance_leg_handover/` | **Current model**, its scripts, robot geometry and first results |
| `passive_analysis/` | Passive patient: saved runs, scripts, figures and [notes](passive_analysis/NOTES.md) |
| `nullspace_analysis/` | Null-space verification: first study on the demo model, repeat on the current model, and [notes](nullspace_analysis/NOTES.md) |
| `rehab_full_C.zip` | Older model, `rehab_robot.slx`. Not used for current results |
| `kuka_impedance_demo.zip` | Earlier step: the lecturer's controllers adapted to the KUKA, without a physical leg |
| `demo/` | The lecturer's UR5 exercise |

## Requirements

- MATLAB R2024b or newer with Simulink
- Simscape, Simscape Multibody and Robotics System Toolbox
- A C compiler: the add-on **MATLAB Support for MinGW-w64 C/C++ Compiler** works. Without one, the build stops with "No supported compiler detected".

## Run the model

1. Make `impedance_leg_handover` MATLAB's current folder.
2. Run:
   ```matlab
   load_arm_kuka
   plot_leg_force(out)
   ```
3. Expect a largest position error of 26.6 mm and a peak force near 80 N.

## How it works

1. **Movement:** the leg is held flat for 8 s, bent for 10 s (hip 0° to 75°, knee 5° to 120°), then straightened for 10 s on a minimum-jerk path.
2. **Impedance control:** the robot uses only its own joint angles and speeds, never a signal from the leg.
3. **Null space:** the KUKA has 7 joints but the tool needs only 6 degrees of freedom. The spare one pulls the arm towards a preferred posture.
4. **Protection:** the spring force is capped at 100 N. If the leg is blocked, the robot stops and goes back the way it came.

| Default gains | Stiffness K | Damping D |
|---|---|---|
| Position | 3000 N/m | 400 N·s/m |
| Orientation | 250 | 400 |
| Null space | 1000 | 65 |

## Results so far: passive patient

| | Largest position error | Largest force on the leg |
|---|---|---|
| Default (K = 3000) | 26.6 mm | 80 N |
| K = 2000 | 39.9 mm | 80 N |
| K = 5000 | 16.0 mm | 80 N |
| Knee blocked at 60° | 54.3 mm | 133 N |

A stiffer robot follows the path better but does not push harder, because the leg's weight sets the force. Details and figures are in the [notes](passive_analysis/NOTES.md).

## Results so far: null space

| Null-space stiffness / damping | Movement completed | Largest position error | Joint 3 swing |
|---|---|---|---|
| 1000 / 65 (default) | yes | 26.6 mm | 19° |
| 100 / 50 | yes | 26.5 mm | 99° |
| 0 / 65 | no | 53.2 mm | 287° |
| 0 / 0 | no | 40.7 mm | 246° |

Without null-space stiffness the arm drifts into a joint limit and cannot finish the movement. Details are in the [notes](nullspace_analysis/NOTES.md).

## Still to do

- [ ] Parameter justification and literature: leg masses, stiffness, K/D gains
- [x] Null-space verification: null-space stiffness 0 against the current value
- [x] Passive patient: simulation and analysis
- [ ] Active patient: add it to this model, simulate and compare with passive
- [ ] Report

## Known limits

- Leg stiffness and damping, the spasm and the cuff stiffness are assumed values, not taken from a source.
- The 80 N peak is above the weight of the arm's rated 7 kg payload (about 69 N).
- Parts of the models, the analysis scripts and this README were made with an AI assistant (Claude). Check the course rules on declaring AI use.
