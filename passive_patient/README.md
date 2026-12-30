# Passive leg

This folder contains the passive leg part of the project: the Simulink model of the KUKA arm with the final impedance controller and a relaxed leg.

The 7-joint KUKA holds a patient's shin in a soft cuff and moves the leg from flat to bent and back (hip 0 to 75 deg, knee 5 to 120 deg). The leg is **relaxed**: the patient does not help. The version where the patient's muscles work is in [active_patient](../active_patient/README.md).

Parts of the code, the tests and this guide were made with an AI assistant (Claude).

## 1. Run it

You need MATLAB **R2024b** or newer. The add-ons and the compiler are listed in the [main README](../README.md).

1. Make this folder MATLAB's current folder.
2. Run:
   ```matlab
   load_arm_kuka
   plot_leg_force(out)
   ```
3. Expect `Largest position error: 26.6 mm`, a peak force near 80 N and a mean near 55 N. A run takes a few minutes, and the first one is slower because it compiles.

`pos0`, `eul0_XYZ` and `cond_J0` in the printout are from an old check and can be ignored.

## 2. No signal from the leg

**Nothing from the leg goes to the controller.** The leg pushes on the arm through the cuff, as in real life. The controller uses only the arm's own joint angles and speeds. `leg_log` is for plotting only.

## 3. Changes from the earlier arm-only model

The earlier model is in `kuka_impedance_demo.zip`. We used it for the tests on the arm alone (Section 4 of the report).

| Topic | Arm-only model | This model |
|---|---|---|
| Model | several controllers in one file | impedance controller only |
| Leg | none; the load was a typed-in force (-40 N step) | physical thigh, shank and foot (75 kg adult) with joint stiffness and damping |
| Contact | none | soft cuff on top of the shin, 28 cm below the knee |
| Hand | fixed orientation | tilts with the shin |
| Path | bent, flat, bent, at x = 0.4 m | **flat, bent, flat**, at x = 0.55 m |
| Start posture and `q0` | old values | new, so the joints stay about 30 deg or more from their limits |
| Position stiffness K | 2000 N/m | 3000 N/m |
| Null space Kn / Dn | 100 / 50 | 1000 / 65 (joint 3 swings 19 deg instead of 99, both measured on this model) |
| Force limit | none | spring force capped at 100 N, turning at 25 N*m |
| Blocked leg | not handled | the path stops and goes back the way it came |
| Muscle spasm | none | 10 N*m for 0.5 s at t = 20 s |

Damping (400) and rotation stiffness (250) are unchanged.

## 4. Where things are in `kuka_leg_impedance.slx`

The whole model is shown in [whole_controller.png](results/whole_controller.png).

| Block | What it does | Code |
|---|---|---|
| `Path position` | hand target; turns back if blocked | `code/path_position.txt` |
| `Path velocity` | speed and acceleration of the same path | `code/path_velocity.txt` |
| `Impedance controller` | spring, damper, force cap, null space | `code/impedance_controller.txt` |
| `Path Guard` + `Trip memory` | remembers when the hand was blocked | `code/path_guard.txt` |
| `K stiffness`, `D damping`, `q0 posture`, `Kn null space`, `Dn null space` | the numbers to tune | |
| `Robot and leg` | arm, leg, cuff, bed, spasm | |

The files in `code/` are copies of the code inside the blocks. Editing them does not change the model. If you change the path timing or angles, change them in **both** path blocks.

## 5. Results

| Run | Largest error | Peak force on the leg |
|---|---|---|
| K = 2000 | 39.9 mm | 79.8 N |
| K = 3000 (used) | 26.6 mm | 79.6 N |
| K = 5000 | 16.0 mm | 79.9 N |
| Knee blocked at 60 deg, cap only | 398 mm | 150 N |
| Knee blocked at 60 deg, cap + turn back | 54 mm | 133 N |

The full analysis, with the figures, is in [passive_analysis](../passive_analysis/NOTES.md). `results/` holds the first test runs. `active_leg_test.png` is an early trial of the active leg; the final active results are in `active_patient/`.

To repeat the blocked knee: in `Robot and leg/KneeJoint`, turn on **Specify Lower Limit** with bound `-60` deg, stiffness `52.36` N\*m/deg, damping `1.745` N\*m/(deg/s), transition width `0.5` deg. Turn it off afterwards.

## 6. Limits

- Joint stiffness, damping, spasm and cuff stiffness are assumed values, not measured on a patient.
- The 80 N peak is above the weight of the arm's rated 7 kg payload (about 69 N).
- The force cap limits the spring only. Damping adds to it, so a blocked knee still peaks at 133 N.
- After the path turns back, it waits at the end point until you restart the run.
- A leg blocked while being **lowered** has not been tested.
- This is a simulation. It does not show that the robot is safe for a patient.
