# KUKA leg rehab: impedance controller, ready for the active leg

The 7-joint KUKA holds a patient's shin in a soft cuff and moves the leg from flat to bent and back (hip 0 to 75 deg, knee 5 to 120 deg). The leg is **relaxed** in this version. **Your part is the active leg:** the patient helps with their own muscles and the robot only assists.

Prepared 2026-12-23. Parts of the code, the tests and this guide were made with an AI assistant (Claude), so check the course's rules on AI use, and make sure everyone can explain each block in the oral exam.

## 1. Run it

You need MATLAB **R2024b** or newer with Simulink, Simscape, Simscape Multibody and Robotics System Toolbox, plus a C compiler.

1. Unzip, and make this folder MATLAB's current folder.
2. Run:
   ```matlab
   load_arm_kuka
   plot_leg_force(out)
   ```
3. Expect `Largest position error: 26.6 mm`, a peak force near 80 N and a mean near 55 N. A run takes a few minutes, and the first one is slower because it compiles.

`pos0`, `eul0_XYZ` and `cond_J0` in the printout are from an old check. Ignore them.

## 2. One rule we kept

**Nothing from the leg goes to the controller.** The leg pushes on the arm through the cuff, as in real life. The controller uses only the arm's own joint angles and speeds. `leg_log` is for plotting only.

## 3. What changed since the 10 December zip (`kuka_impedance_demo`)

| Topic | Before | Now |
|---|---|---|
| Model | several controllers in one file | impedance controller only |
| Leg | none; the load was a typed-in force (-40 N step) | physical thigh, shank and foot (75 kg adult) with joint stiffness and damping |
| Contact | none | soft cuff on top of the shin, 28 cm below the knee |
| Hand | fixed orientation | tilts with the shin |
| Path | bent, flat, bent, at x = 0.4 m | **flat, bent, flat**, at x = 0.55 m |
| Start posture and `q0` | old values | new, so the joints stay about 30 deg or more from their limits |
| Position stiffness K | 2000 N/m | 3000 N/m |
| Null space Kn / Dn | 100 / 50 | 1000 / 65 (joint 3 swing fell from 97 to 19 deg) |
| Force limit | none | spring force capped at 100 N, turning at 25 N*m |
| Blocked leg | not handled | the path stops and goes back the way it came |
| Muscle spasm | none | 10 N*m for 0.5 s at t = 20 s |

Damping (400) and rotation stiffness (250) are unchanged.

## 4. Where things are in `kuka_leg_impedance.slx`

| Block | What it does | Code |
|---|---|---|
| `Path position` | hand target; turns back if blocked | `code/path_position.txt` |
| `Path velocity` | speed and acceleration of the same path | `code/path_velocity.txt` |
| `Impedance controller` | spring, damper, force cap, null space | `code/impedance_controller.txt` |
| `Path Guard` + `Trip memory` | remembers when the hand was blocked | `code/path_guard.txt` |
| `K stiffness`, `D damping`, `q0 posture`, `Kn null space`, `Dn null space` | the numbers to tune | |
| `Robot and leg` | arm, leg, cuff, bed, spasm | |

If you change the path timing or angles, change them in **both** path blocks.

## 5. Results so far

| Run | Largest error | Peak force on the leg |
|---|---|---|
| K = 2000 | 39.9 mm | about 80 N * |
| K = 3000 | 26.6 mm | 80 N |
| K = 5000 | 16.0 mm | about 80 N * |
| Knee blocked at 60 deg, cap only | 398 mm | 150 N |
| Knee blocked at 60 deg, cap + turn back | 54 mm | 133 N |

\* worked out as K x error. The other forces were read from the cuff in simulation. The saved runs are in `results/`.

To repeat the blocked knee: in `Robot and leg/KneeJoint`, turn on **Specify Lower Limit** with bound `-60` deg, stiffness `52.36` N\*m/deg, damping `1.745` N\*m/(deg/s), transition width `0.5` deg. Turn it off afterwards.

## 6. Your part: the active leg

**The idea.** Right now the leg is dead weight. Make the patient's own muscles do part of the work, so the robot only assists.

- The effort belongs to the **leg**, inside `Robot and leg`. The controller stays as it is, and the rule in section 2 still holds.
- An impedance controller acts like a spring. Think about what happens to the position error, and so to the robot's force, when the patient carries part of the leg.
- Make the amount of effort adjustable, so you can compare a relaxed patient with a helping one.

**How you know it works.** With more effort, the robot's force and the position error should both fall, while the leg still follows the same path. A quick trial on a copy showed this (`results/active_leg_test.png`): the mean robot force fell from 55 N (relaxed) to 33 N at half effort. `plot_leg_force(run1, run2)` compares two runs.

**Questions to explore**

- Should the robot be softer when the patient is active?
- What happens when the patient gets tired?
- What happens when the patient pushes the wrong way?

## 7. Limits to state in the report

- Joint stiffness, damping, spasm, cuff stiffness and the effort model are assumed values, not measured or from a paper.
- The 80 N peak is above the arm's rated 7 kg (about 69 N).
- The force cap limits the spring only. Damping adds to it, so a blocked knee still peaks at 133 N.
- After the path turns back, it waits at the end point until you restart the run.
- A leg blocked while being **lowered** has not been tested.
- This is a simulation. It does not show that the robot is safe for a patient.
