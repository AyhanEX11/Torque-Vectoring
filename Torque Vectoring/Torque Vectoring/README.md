# Torque Vectoring Control of a Four-Wheel Independently Driven EV

![MATLAB](https://img.shields.io/badge/MATLAB-R2018b%2B-orange) ![Toolboxes](https://img.shields.io/badge/toolboxes-none-brightgreen) ![License](https://img.shields.io/badge/license-MIT-blue)

Simulation study of **torque vectoring (TV)** for an electric vehicle with one motor per wheel. Course project for MCT435 Mechatronics.

TV turns the car by giving the left and right wheels different torques. This project uses it to remove understeer and to keep the car stable on slippery roads. It compares two controllers, **PI** and **gain-scheduled LQR + feedforward**, on a 7-DOF vehicle model with Pacejka tyres.

<p align="center">
  <img src="images/dlc_animation_dry.gif" alt="Double lane change animation" width="100%">
</p>

📄 **Full technical report:** [docs/Torque_Vectoring_Report.pdf](docs/Torque_Vectoring_Report.pdf)

---

## Results

### Step steer — 2°, 72 km/h, dry road

Without TV the car turns 24.8 % less than the neutral-steer target. Both controllers remove this error, and LQR+FF responds faster.

![Step steer](images/step_steer.png)

| | Yaw-rate error | Rise time | Overshoot |
|---|---|---|---|
| TV off | −24.8 % | 137 ms | 1.7 % |
| PI | −0.13 % | 231 ms | 0 % |
| LQR+FF | −0.12 % | 157 ms | 1.4 % |

### Double lane change — dry road, 80 km/h

A pure-pursuit driver model drives an ISO 3888-1-like obstacle-avoidance manoeuvre. With TV the car follows the path more closely and needs less steering.

![DLC dry](images/dlc_dry.png)

### Double lane change — wet road (μ = 0.4), 60 km/h

On a slippery road the main gain is stability: peak sideslip drops by more than 60 %.

![DLC wet](images/dlc_wet.png)

| | Peak path error, dry | RMS yaw error, dry | Peak sideslip, wet |
|---|---|---|---|
| TV off | 1.10 m | 3.58 °/s | 1.02° |
| PI | 0.72 m (−34 %) | 2.84 °/s | 0.35° (−65 %) |
| LQR+FF | **0.59 m (−47 %)** | **1.94 °/s** | 0.40° (−61 %) |

---

## Repository structure

The work was done step by step. Each folder is one stage and is **self-contained**, so it holds every file it needs to run.

| Folder | Content | Run |
|---|---|---|
| [`Day1_Bicycle_Model`](Day1_Bicycle_Model) | 2-DOF bicycle model: understeer gradient, yaw gain, required yaw moment | `run_day1_bicycle` |
| [`Day2_7DOF_Vehicle_Model`](Day2_7DOF_Vehicle_Model) | 7-DOF model with Pacejka tyres and load transfer, open loop | `run_day2_openloop` |
| [`Day3_PI_Controller`](Day3_PI_Controller) | PI yaw-rate controller and torque allocator | `run_day3_pi` |
| [`Day4_LQR_and_Lane_Change`](Day4_LQR_and_Lane_Change) | Gain-scheduled LQR + feedforward, double lane change with driver model | `run_step_steer`, `run_dlc` |
| [`docs`](docs) | Technical report (PDF) | |
| [`images`](images) | Figures used in this README | |

## How to run

1. Clone or download the repository.
2. In MATLAB (R2018b or newer), set *Current Folder* to one of the `Day*` folders.
3. Type the script name from the table above.

No toolboxes are needed. LQR gains are computed with `expm` and a Riccati iteration. The code also runs in GNU Octave.

---

## Method overview

```
 steering δ ──► yaw-rate reference ──► controller (PI or LQR+FF) ──Mz──► torque allocator ──► 4 wheel torques
                 (neutral steer,               ▲                          (axle-load split,          │
                  limited to 0.95·μg/v)        │                           friction ellipse)         ▼
                                               └──────────── r, β ◄──────────────── 7-DOF vehicle + Pacejka tyres
```

| Block | Details |
|---|---|
| Vehicle | 1800 kg, Iz = 2800 kg·m², wheelbase 2.8 m, track 1.6 m; 4 × 800 Nm in-wheel motors (20 ms lag) |
| Plant model | 7 DOF (vx, vy, r and 4 wheel speeds) + motor and load-transfer states, 13 states in total; RK4 at 0.5 ms |
| Tyres | Pacejka Magic Formula, combined slip by friction ellipse, quasi-static load transfer |
| Reference | Neutral-steer yaw rate, saturated at 0.95·μg/v, 80 ms first-order filter |
| PI | Kp = 30 000, Ki = 300 000, ±4 kNm, conditional-integration anti-windup |
| LQR + FF | States [eβ, er, ∫er], ZOH at 10 ms, Bryson weights, gains scheduled on 5–45 m/s; steady-state feedforward from the 2-DOF model |
| Allocator | ΔT = share·Mz·Rw/tw, front/rear split by axle load, each wheel limited by remaining grip |
| Driver | Pure pursuit, 0.6 s preview, 0.12 s lag, ±15° steering limit |

## License

[MIT](LICENSE)
