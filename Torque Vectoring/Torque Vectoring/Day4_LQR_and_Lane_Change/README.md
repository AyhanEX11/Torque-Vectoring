# Day 4 — LQR controller and double lane change

## What was done
A second, more advanced controller is added: **LQR + feedforward**.

- **Feedforward** predicts the needed yaw moment from the model and applies it right away.
- **LQR** corrects the remaining error optimally. Its gains change with speed.

Both controllers are then tested in a realistic manoeuvre. A pure-pursuit **driver model** drives a sudden **double lane change** (obstacle avoidance):

- on a dry road at 80 km/h,
- on a wet road at 60 km/h.

## What it shows
Compares TV off, PI and LQR:

- **`run_step_steer`:** LQR is as accurate as PI and responds faster.
- **`run_dlc`, dry road:** peak path error drops from 1.10 m to 0.72 m (PI) and **0.59 m** (LQR), a **47 %** improvement.
- **`run_dlc`, wet road:** sideslip is reduced by 61–65 %, so the car is more stable.

These are the main results of the project.

## How to run
Set MATLAB's *Current Folder* to this folder and type:

```
run_step_steer
run_dlc
```

Results are printed in the Command Window and the figures open automatically.
