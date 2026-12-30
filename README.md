# KUKA leg rehabilitation robot

Course project for Physically Interactive Robots (SDU).

**Goal:** design and test a simulated controller for a KUKA arm in an application we chose ourselves, leg rehabilitation.

A simulated 7-joint KUKA iiwa holds a lying patient's shin in a soft cuff and moves the leg through hip and knee flexion/extension. The robot uses Cartesian impedance control, so it behaves like a spring and damper around the planned path. It is a simulation only and does not show that the robot is safe for a patient.

## Folder map

```text
shared_pir/
|-- README.md                    this file
|-- PROJECT_REQUIREMENTS.txt     course requirements and project status
|-- passive_patient/             PASSIVE LEG MODEL (report sections 3, 5, 6)
|   |-- kuka_leg_impedance.slx   the model
|   |-- load_arm_kuka.m          loads the robot, runs the model, plots the path
|   |-- code/                    text copies of the controller and path code
|   |-- results/                 first test results, image of the whole model
|   `-- kuka_impedance_demo.zip  earlier model: the arm alone (section 4)
|-- passive_analysis/            passive leg: runs, scripts, figures (section 6)
|-- nullspace_analysis/          null-space tests (section 3.3)
|-- active_patient/              ACTIVE LEG MODEL (section 7)
|   |-- kuka_leg_active.slx      the model
|   |-- run_active_tests.m       runs the 8 tests
|   |-- analyse_active.m         makes the table and graphs
|   `-- results/                 saved tests, table and graphs
`-- videos/                      recordings of the two models
```

We started from the lecturer's Simulink demo for the 6-joint UR5. It is course material, so it is not included here, and nothing in this repository needs it.

There are two models with the same controller:

- **Passive leg:** `kuka_leg_impedance.slx`. The patient is relaxed. See its [README](passive_patient/README.md).
- **Active leg:** `kuka_leg_active.slx`. The same model with the patient's muscles added. See its [README](active_patient/README.md).

The analysis folders have their own notes: [passive leg](passive_analysis/NOTES.md) and [null space](nullspace_analysis/NOTES.md).

## Requirements

- MATLAB R2024b or newer with Simulink
- Simscape, Simscape Multibody and Robotics System Toolbox
- A C compiler: the add-on **MATLAB Support for MinGW-w64 C/C++ Compiler** works. Without one, the build stops with "No supported compiler detected".

## Run the models

**Passive leg**

1. Make `passive_patient` MATLAB's current folder.
2. Run:
   ```matlab
   load_arm_kuka
   plot_leg_force(out)
   ```
3. Expect a largest position error of 26.6 mm and a peak force near 80 N.

**Active leg**

1. Make `active_patient` MATLAB's current folder.
2. Run:
   ```matlab
   run_active_tests
   analyse_active
   ```
   Saved tests are skipped, so with the files in this repository only the table and graphs are made again.

## How it works

1. **Movement:** the leg is held flat for 8 s, bent for 10 s (hip 0° to 75°, knee 5° to 120°), then straightened for 10 s on a minimum-jerk path.
2. **Impedance control:** the robot uses only its own joint angles and speeds, never a signal from the leg.
3. **Null space:** the KUKA has 7 joints but the tool needs only 6 degrees of freedom. The spare one pulls the arm towards a preferred posture.
4. **Protection:** the spring force is capped at 100 N. If the leg is blocked, the robot stops and goes back the way it came.

The whole Simulink model is shown in [this image](passive_patient/results/whole_controller.png).

| Default gains | Stiffness K | Damping D |
|---|---|---|
| Position | 3000 N/m | 400 N·s/m |
| Orientation | 250 | 400 |
| Null space | 1000 | 65 |

## Results: passive patient

| | Largest position error | Largest force on the leg |
|---|---|---|
| Default (K = 3000) | 26.6 mm | 80 N |
| K = 2000 | 39.9 mm | 80 N |
| K = 5000 | 16.0 mm | 80 N |
| Knee blocked at 60° | 54.3 mm | 133 N |

A stiffer robot follows the path better but does not push harder, because the leg's weight sets the force. Details and figures are in the [notes](passive_analysis/NOTES.md).

## Results: null space

| Null-space stiffness / damping | Movement completed | Largest position error | Joint 3 swing |
|---|---|---|---|
| 1000 / 65 (default) | yes | 26.6 mm | 19° |
| 100 / 50 | yes | 26.5 mm | 99° |
| 0 / 65 | no | 53.2 mm | 287° |
| 0 / 0 | no | 40.7 mm | 246° |

Without null-space stiffness the arm drifts into a joint limit and cannot finish the movement. Details are in the [notes](nullspace_analysis/NOTES.md).

## Results: active patient

| Patient's effort | Largest position error | Mean force on the leg |
|---|---|---|
| 0% (relaxed) | 26.6 mm | 55.0 N |
| 25% | 20.5 mm | 44.3 N |
| 50% | 16.0 mm | 33.5 N |
| 75% | 13.6 mm | 22.8 N |
| -25% (pushes the leg down) | 32.7 mm | 65.6 N |

The effort is the part of the leg's weight that the patient's muscles carry. The more the patient helps, the less force the robot needs, with the same controller. At -50% the path turns back, as it does for a blocked knee. All the tests are in the [README of the active leg](active_patient/README.md).

## Videos

Each video shows the whole 30 s simulation at real speed. The leg starts to move at 8 s.

| Video | What it shows |
|---|---|
| [passive_exercise.mp4](videos/passive_exercise.mp4) | Relaxed patient: the robot bends the leg and straightens it again |
| [blocked_knee.mp4](videos/blocked_knee.mp4) | The knee cannot bend past 60°: the robot stops and brings the leg back to flat |
| [active_strong_patient.mp4](videos/active_strong_patient.mp4) | The patient carries 75% of the leg's weight. The movement looks like the relaxed one, but the robot uses less force |

## Known limits

- Leg stiffness and damping, the spasm and the cuff stiffness are assumed values, not taken from a source.
- The 80 N peak is above the weight of the arm's rated 7 kg payload (about 69 N).
- Parts of the models, the analysis scripts and this README were made with an AI assistant (Claude). The full declaration is in the report's appendix.
