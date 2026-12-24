# Passive patient: simulation and analysis

Working notes for the report. Model: `kuka_leg_impedance.slx`, 23 December version. Each run lasts 30 s.

## Files

| File | Content |
|---|---|
| `runs/*.mat` | Logged signals of the five runs, at 100 Hz |
| `analyse_passive.m` | Computes every number below and makes the figures. Plain MATLAB, no toolboxes |
| `run_passive_cases.m` | Repeats the runs. Needs the model folder: `run_passive_cases('C:\...\impedance_leg_handover')` |
| `compact_run.m` | Helper that keeps the saved runs small |

## Set-up

- **Passive** means the patient does not help. The leg still has weight and some joint stiffness and damping.
- Leg: thigh 7.5 kg, shank 3.49 kg, foot 1.09 kg (75 kg adult). Total weight 118.5 N.
- Movement: hold flat for 8 s, bend for 10 s (hip 0° to 75°, knee 5° to 120°), straighten for 10 s, hold for 2 s.
- Controller: position stiffness 3000 N/m, spring force capped at 100 N. It never sees any signal from the leg.
- A small knee spasm (10 N·m for 0.5 s) happens at 20 s.

| Run | What changes |
|---|---|
| `default` | nothing |
| `spasm_off` | no spasm |
| `K2000`, `K5000` | position stiffness 2000 or 5000 N/m |
| `blocked` | the knee cannot bend past 60° |

## Results

| | Default | Spasm off | K = 2000 | K = 5000 | Blocked |
|---|---|---|---|---|---|
| Position error, maximum (mm) | 26.6 | 26.6 | 39.9 | 16.0 | 54.3 |
| Position error, RMS 8 to 28 s (mm) | 19.4 | 19.3 | 28.7 | 11.8 | 18.5 |
| Hip / knee angle error, maximum (deg) | 5.7 / 7.6 | 5.7 / 7.6 | 7.4 / 9.2 | 4.4 / 6.3 | not compared |
| Force on leg, maximum (N) | 79.6 | 79.6 | 79.8 | 79.9 | 132.6 |
| Force on leg, mean 8 to 28 s (N) | 55.0 | 54.7 | 53.9 | 56.2 | 44.2 |
| Force around the spasm, maximum (N) | 70.3 | 51.4 | 70.8 | 70.1 | not compared |
| Work, bending (J) | 29.9 | 29.9 | 29.6 | 30.1 | not compared |
| Work, straightening (J) | -26.8 | -26.2 | -26.7 | -26.8 | not compared |

Position errors, and the default and blocked forces, match the values in the model's own README.

| Default run, joint | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|
| Peak torque (N·m) | 34.8 | 101.4 | 20.9 | 59.3 | 14.6 | 5.9 | 0.0 |
| % of joint limit | 20 | 58 | 19 | 54 | 13 | 15 | 0 |

![Tracking](passive_tracking.png)
![Force and power](passive_force.png)
![Joint torques](passive_torques.png)
![Blocked knee](passive_blocked.png)

## What it means

1. **The error is the price of a soft robot.** The controller is a spring that does not know the leg's weight, so the leg pulls it off the path. Error is close to force divided by stiffness: 79.6 N / 3000 N/m = 26.5 mm.
2. **Stiffness changes the error, not the force.** From K = 2000 to 5000 the error falls from 39.9 to 16.0 mm, while the peak force stays at about 80 N. That force is set by the leg's weight. In normal movement a softer robot is less accurate but not gentler with a passive leg.
3. **The robot does all the work.** It puts in 29.9 J while bending. The leg stores 29.4 J of that as height and joint-spring energy. While straightening, the robot absorbs 26.8 J.
4. **Force is highest early in the bend**, about 80 N at 12 s, with the leg still fairly straight. Before 10 s the leg rests on the hip's end stop, which carries part of the weight.
5. **The spasm is absorbed.** It raises the force from about 51 to 70 N, still below the normal peak, and the leg returns to its path.
6. **A blocked knee is handled.** The controller notices from its own position error, turns back at 13.35 s and lowers the leg. Force peaks at 133 N because the 100 N cap limits the spring only, not the damping.
7. **The arm has torque to spare.** Joint 2 works hardest, at 58% of its limit.

## For the passive and active comparison

Use the default run as the passive reference, and compare RMS error, mean and peak force, bending work and peak joint torque. If the patient helps, force, error and bending work should all fall.

## Limits to state

- One leg size, one speed and one movement cycle per run.
- Leg masses, joint stiffness and damping, cuff stiffness and the spasm are assumed values and need sources.
- The joint torque limits used for the percentages come from the older `rehab_robot` model and are not checked against a datasheet.
- Work uses cuff force times tool speed. The cuff's small rotation torque is left out.
- The 80 N peak is above the weight of the arm's rated 7 kg payload (about 69 N).
- A knee blocked while straightening was not tested.
- Simulation only: no sensor noise, no real patient.
