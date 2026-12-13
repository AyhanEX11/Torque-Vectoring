# Day 1 — 2-DOF bicycle model

## What was done
The car is modelled in its simplest form: one front wheel and one rear wheel. The model has two states, sideslip angle β and yaw rate r.

A 2° step steer is applied at 72 km/h.

## What it shows
- **Shows the problem:** the car turns about **24 % less** than the driver asks for. This is *understeer*, and torque vectoring is meant to fix it.
- **Validates the model:** the simulated result matches the analytical formula exactly.
- **Sizes the actuator:** neutral steer needs about 2.7 kNm of yaw moment, which is ±278 Nm per wheel. That is well below the 800 Nm motor limit.
- **Plots** the yaw gain and the stability eigenvalues versus speed.

## How to run
Set MATLAB's *Current Folder* to this folder and type:

```
run_day1_bicycle
```

Results are printed in the Command Window and the figures open automatically.
