# Null-space verification

The KUKA has 7 joints and the tool needs 6 degrees of freedom, so the arm can change its posture without moving the tool. Null-space control uses this freedom to pull the joints towards a preferred posture q0, with stiffness Kn and damping Dn.

**Question:** what happens with and without it?

## Files

| Item | Content |
|---|---|
| `demo_model/` | First study, on the earlier model without a leg: original script and figure |
| `run_nullspace_cases.m` | Repeats the comparison on the current leg model |
| `analyse_nullspace.m` | Prints the numbers below and makes the figure. Plain MATLAB |
| `runs/*.mat` | Saved runs at 100 Hz. The normal run is `../passive_analysis/runs/default.mat` |

To repeat the demo study, copy `nullspace_verification.m` into the unzipped `kuka_impedance_demo` folder (the zip is in `passive_patient/`) and run it there.

## Part 1: demo model, no leg

Kn = 100 and Dn = 50, against both set to 0. We re-ran the script and got the same curves.

| | With | Without |
|---|---|---|
| Largest tool error (mm) | 15.7 | 15.6 |
| Mean distance from q0 (rad) | 0.61 | 1.03 |

The arm stays closer to its preferred posture, and the tool error hardly changes. The error peak just after 3 s is the same in both runs.

![Demo model](demo_model/nullspace_comparison_EN.png)

## Part 2: current model, with the leg

| | On (normal) | Weak | Damping only | Off |
|---|---|---|---|---|
| Kn / Dn | 1000 / 65 | 100 / 50 | 0 / 65 | 0 / 0 |
| Movement completed | yes | yes | no, turns back at 25.2 s | no, turns back at 10.2 s |
| Largest tool error (mm) | 26.6 | 26.5 | 53.2 | 40.7 |
| Largest force on the leg (N) | 79.6 | 79.5 | 87.9 | 114.1 |
| Distance from q0, mean / max (deg) | 27 / 44 | 46 / 88 | 195 / 261 | 150 / 226 |
| Joint 3 swing from 8 s (deg) | 19 | 99 | 287 | 246 |
| Smallest margin to a joint limit (deg) | 33 | 33 | 0 | 0 |

![Leg model](nullspace_leg_model.png)

## What it means

1. **It does not disturb the tool.** Between the normal and weak gains the tool error differs by at most 0.4 mm, while joint 3 swings 19° instead of 99°.
2. **With the leg, null-space stiffness is needed.** Without it the arm rotates away from its posture while the tool is still holding position. Joint 6 reaches its limit after 0.5 s with both gains off, and after 2.9 s with damping only.
3. **Damping only slows the drift.** It does not bring the arm back, so stiffness is what holds the posture.
4. **At a joint limit the arm can no longer follow the path.** The tool error grows and the blocked-leg protection turns the path back, although the leg is not blocked.
5. **The demo model does not show this.** Without null-space control it still completes the movement. The two models differ in leg, path, start posture and gains, so we cannot say which difference is responsible.

## Limits to state

- With both gains off, the simulated torque jumps to thousands of N·m when a joint hits its limit. The model has no torque limit, so do not quote these values as real.
- The joint limits are the usual iiwa 7 values (170, 120, 170, 120, 170, 120, 175°) and were not checked against a datasheet.
- Even in the normal run the arm starts about 30° from q0, summed over the joints as a vector length.
- One movement and one leg size. Simulation only.
