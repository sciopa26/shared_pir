# Active leg

This folder contains the active leg part of the project: the Simulink model, the code to run the tests, and the code to make the table and graphs.

In the passive model (`kuka_leg_impedance.slx`, in `passive_patient/`) the patient is relaxed, so the robot carries the leg. Here, the patient's own muscles carry part of the leg's weight, and we compare different levels of effort.

The model `kuka_leg_active.slx` is a copy of the passive model with the patient's muscles added. The original has not been changed. With the effort at 0, it gives the same results as the original (26.6 mm largest error, 55.0 N mean force, 80 N peak force).

Keep in mind I used Claude to develop all of this and part of the code. Claude was also used to update this README.

## 1. Changes to the model

Inside **Robot and leg**:

- **Patient muscles** (new block): models the patient's muscles. Its inputs are the hip angle, the knee angle, the effort and the time. Its outputs are the hip torque and the knee torque.
- **Patient effort** (new block): the constant that sets how much the patient helps. It has two numbers: the effort at the start and at the end of the movement. For example, `[0.5 0.5]` means that the patient carries 50% of the leg's weight all the time.
- **Hip:** HipJoint had no torque input, so one has been added and connected to the hip torque through HipTorquePS.
- **Knee:** KneeJoint already had a torque input, used by the KneeSpasm block. An Add block now sums the spasm and the patient's knee torque. KneeSpasm itself has not changed.
- **effort_log** (new recorder): saves the patient's torques.

In the main diagram:

- **tau_log** (new recorder): saves the torques of the robot's 7 joints.

The controller has not been changed, including its null-space part. It receives no information from the leg or from the patient. The recorders are only used for the analysis.

## 2. Files

| File or folder | What it is |
|---|---|
| `kuka_leg_active.slx` | The model with the active leg, saved for MATLAB R2024b |
| `patient_effort.txt` | Copy of the code inside the Patient muscles block. Editing this file does NOT change the model |
| `run_active_tests.m` | Runs the 8 tests and saves them |
| `analyse_active.m` | Makes the table and graphs from the saved tests |
| `plot_leg_force.m` | Same as in `passive_patient/`. Not used here, but it compares two or more runs |
| `KUKA_2024.slx`, `Geometry/` | Same as in `passive_patient/`. Needed to load and draw the robot |
| `results/` | Saved tests, table and graphs |

Inside `results/`:

| File | What it shows |
|---|---|
| `active_*.mat` | The data of each test, saved by `run_active_tests.m` |
| `active_metrics.csv` | Table with all results |
| `active_main.png` | Relaxed, weak and strong: the main comparison |
| `active_extra.png` | Half, tired, half_soft and wrong_way |
| `active_soft.png` | Normal robot (K = 3000) against softer robot (K = 2000), both with 50% effort |
| `active_soft_passive.png` | The same two tests, with the relaxed patient added |
| `active_tired.png` | Constant 50% effort against the tired patient |
| `active_wrong_ways.png` | Relaxed patient against the two wrong way tests |
| `active_comparison.png` | All tests together, except wrong_way_50 |

Each graph shows the force of the robot on the leg (top) and the position error of the robot's hand (bottom).

## 3. The 8 tests

| Test | Patient's effort | K (N/m) |
|---|---|---|
| relaxed | 0%, the robot does everything | 3000 |
| weak | 25% | 3000 |
| half | 50% | 3000 |
| strong | 75% | 3000 |
| tired | Starts at 75% and falls gradually to 25% | 3000 |
| half_soft | 50%, with a softer robot | 2000 |
| wrong_way | -25%: the patient pushes the leg down | 3000 |
| wrong_way_50 | -50%: the patient pushes the leg down harder | 3000 |

The percentage is the part of the leg's weight that the patient's muscles carry. A negative effort acts like extra leg weight: it works against the robot while the leg goes up, and with the movement while the leg goes down.

Everything else (damping, null space, path, spasm) is the same in all the tests.

## 4. What the code does

**`patient_effort.txt`** calculates the torque made by the patient's muscles.

- Leg data: masses and distances, with the same values as the leg blocks of the model.
- Leg position: the tilt of the thigh and of the shank, from the hip and knee angles.
- Torque to hold the leg: how much torque the hip and the knee need to hold the leg against gravity (weight x horizontal distance).
- Effort level: goes gradually from the first number of Patient effort to the second one. This is what makes the tired test possible.
- Ramp: the muscles switch on gradually in 2 seconds, from t = 8 s, to avoid a jerk.
- Result: torque = level x ramp x torque to hold the leg.

**`run_active_tests.m`** runs all the tests, one after another.

- It loads the robot from `KUKA_2024.slx`.
- `cases` is the list of tests, with the name, the effort and K of each one. To add a test, add a row here, and add its name to `names` in `analyse_active.m`.
- For each test, it sets the effort and K, runs the simulation and saves it in `results/active_<name>.mat`. These changes are temporary, so the model file is not modified.
- If a test is already saved, it is skipped.

**`analyse_active.m`** reads the saved tests and calculates the results. It does not run any simulation. For each test, it calculates:

- Position error: distance between the real and the planned position of the hand.
- Angle error: difference between the real and the planned orientation of the hand.
- Force on the leg: from the stretch and the speed of the cuff (spring + damper).
- Joint torques: how hard the robot's motors work.
- Work: the total torque that the leg needs, minus the patient's torque, gives the robot's part. With this we know how much of the lifting is done by each one. It is an estimate, because the leg's inertia is not included.

RMS errors and mean forces are taken over the whole movement (8 to 28 s), and the work only while the leg goes up (8 to 18 s).

## 5. How to run

The model needs MATLAB R2024b or newer. The add-ons and the compiler are listed in the main README.

First, make `active_patient` MATLAB's current folder.

To run the tests and make the graphs:

```matlab
run_active_tests
analyse_active
```

If the tests are already saved, only `analyse_active` is needed.

To watch the simulation:

1. Load the robot:
   ```matlab
   Ts = 0.001;
   KUKA_Arm = importrobot('KUKA_2024.slx');
   KUKA_Arm.DataFormat = 'column';
   ```
2. Open `kuka_leg_active.slx`.
3. In Robot and leg, choose the effort in Patient effort. `[0 0]` is the relaxed patient.
4. Press the green Run button. The leg starts moving at t = 8 s.

MATLAB may say that the model was exported from R2026b, and give a warning about `PartitionMethod`. Neither changes the results.

## 6. Results

| Test | Largest error (mm) | RMS error (mm) | RMS angle error (deg) | Mean force (N) | Peak force (N) | Peak force without the spasm (N) | Patient's share of the lifting work |
|---|---|---|---|---|---|---|---|
| relaxed | 26.6 | 19.4 | 0.96 | 55.0 | 79.6 | 79.6 | 0% |
| weak | 20.5 | 15.4 | 0.75 | 44.3 | 61.9 | 61.3 | 20% |
| half | 16.0 | 11.5 | 0.56 | 33.5 | 54.1 | 47.1 | 39% |
| strong | 13.6 | 7.8 | 0.41 | 22.8 | 46.7 | 37.1 | 59% |
| tired | 17.4 | 11.6 | 0.55 | 33.3 | 55.8 | 52.4 | 50% |
| half_soft | 22.4 | 17.1 | 0.60 | 32.9 | 53.9 | 44.7 | 39% |
| wrong_way | 32.7 | 23.3 | 1.17 | 65.6 | 98.2 | 98.2 | -20% |
| wrong_way_50 | 40.3 | see below | see below | see below | 111.2 | 111.2 | see below |

All the tests include the muscle spasm at 20 s. In weak, half, strong, tired and half_soft, the peak force happens during the spasm. The column without the spasm leaves out the time from 20 to 21 s.

- **More help:** when the patient helps more, the robot's force and the error both fall. From relaxed to strong, the mean force falls by 59% and the RMS position error by 60%.
- **Softer robot:** almost the same force as half, but a larger error. Its largest error is still below that of the relaxed patient.
- **Tired patient:** the force rises during the second half, because the robot has to carry more.
- **Wrong way, 25%:** the force on the leg gets close to 100 N, the limit of the robot's spring, but the movement is completed.
- **Wrong way, 50%:** the spring reaches its limit and the path turns back at about 10.5 s, as it does for a blocked knee. The leg is never really lifted: the hip stays at 0° and the knee bends less than 8°. The robot cannot tell a patient who pushes down from a blocked leg.

For wrong_way_50, `active_metrics.csv` also gives a mean force (37.3 N), an RMS error (13.9 mm), an RMS angle error (1.50°) and a share (-34%). Do not compare them with the other tests, because the leg lies flat for most of the time.

### Effort and share of the work

The patient's share of the lifting is NOT the same as the patient's effort:

- Effort (section 3) is the part of the leg's weight that the patient carries. We choose it.
- Share of the lifting work (last column) is the part of all the work done to lift the leg. It is a result.

Lifting the leg takes about 30.5 J in total: about 24 J for its weight, and about 6.5 J for the stiffness and damping of the hip and knee. The patient only helps with the weight, so the robot always does the rest:

| Test | Work done by the patient | Total work | Share |
|---|---|---|---|
| weak | 25% of 24 J = 6 J | 30.6 J | 20% |
| half | 50% of 24 J = 12 J | 30.7 J | 39% |
| strong | 75% of 24 J = 18 J | 30.8 J | 59% |

Two cases need an extra explanation:

- tired (50%): the share only counts the lifting (8 to 18 s), when the effort goes from 75% to 50%. The patient gets weaker later, while the leg goes down.
- wrong_way (-20%): it is negative because the patient works against the lifting, so the robot has to do extra work.

## 7. Important

- If you change the model, delete the `active_*.mat` files in `results/` before running the tests again. If not, the old results will be used.
- The leg data is in three places: the leg blocks of the model, the Patient muscles block and `analyse_active.m`. If one value changes, change it in all three and run the tests again.
- If the path timing changes, the times in Patient muscles and in `analyse_active.m` must change too.
- The effort model is a simplification. It is based on physics, but it has not been compared with real patients.
