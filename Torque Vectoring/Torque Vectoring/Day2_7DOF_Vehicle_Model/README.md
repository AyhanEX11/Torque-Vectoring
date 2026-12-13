# Day 2 — 7-DOF vehicle model (no controller)

## What was done
A realistic model is built:

- four wheels that each spin on their own,
- one motor per wheel,
- load transfer in corners,
- Pacejka "Magic Formula" tyres, which have a grip limit.

No controller is used yet.

## What it shows
- **Validates the model:** at small steering it agrees with the Day 1 model within 0.08 %.
- **Shows the grip limit:** in a slow ramp steer the car reaches at most ~0.95 g on a dry road and ~0.40 g on a wet road (μ = 0.4).
- **Test platform:** all controllers in Day 3 and Day 4 are tested on this model.

## How to run
Set MATLAB's *Current Folder* to this folder and type:

```
run_day2_openloop
```

Results are printed in the Command Window and the figures open automatically.
