# Day 3 — PI torque vectoring controller

## What was done
The first controller works in four steps:

1. Compute how fast the car *should* turn from the steering angle (the yaw-rate reference).
2. Compare it with the actual yaw rate.
3. A **PI** controller turns the error into a yaw moment Mz.
4. The **allocator** turns Mz into wheel torques: more on the outer wheels, less on the inner wheels.

On slippery roads the reference is limited, so the car is never asked to do the impossible.

## What it shows
- **Removes understeer:** yaw-rate error drops from −24.8 % to **−0.13 %**.
- **Shows the wheel torques:** FL −239, FR +301, RL −204, RR +266 Nm.
- **Stays safe on a wet road:** the car is not pushed past its grip limit, and sideslip goes down.

## How to run
Set MATLAB's *Current Folder* to this folder and type:

```
run_day3_pi
```

Results are printed in the Command Window and the figures open automatically.
