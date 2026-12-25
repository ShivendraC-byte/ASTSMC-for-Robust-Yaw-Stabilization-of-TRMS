# Adaptive Super-Twisting Control for TRMS Yaw Stabilization

Research and simulation files for an adaptive super-twisting sliding-mode controller (ASTSMC) applied to the yaw channel of a Twin Rotor MIMO System (TRMS).

The project studies yaw tracking with step and sinusoidal references. The controller combines a sliding-mode reaching law with adaptive gains and a super-twisting term to improve robustness while limiting chattering.

## Results at a glance

| Reference | Tracking RMSE | Other reported result |
| --- | ---: | --- |
| 0.5 rad step | 0.046144 rad (2.6438 deg) | 6.237 s settling time; no overshoot reported |
| 1 rad, 0.05 Hz sine | 0.155135 rad (8.8886 deg) | 13.81 deg peak error; control range -0.460 to 2.420 V |

These values are taken from the published paper. The figures below are the supplied MATLAB result plots.

### Step tracking

<p align="center">
  <img src="figures/step/yaw-tracking-step.png" width="760" alt="Yaw tracking for a 0.5 rad step reference">
</p>

### Sinusoidal tracking

<p align="center">
  <img src="figures/sine/yaw-tracking-sine.png" width="760" alt="Yaw tracking for a 1 rad, 0.05 Hz sinusoidal reference">
</p>

## Repository layout

```text
docs/       Paper record, model notes, and reproduction guide
figures/    Selected step and sine tracking/control plots
matlab/     MATLAB ASTSMC simulations and MATLAB/Simulink comparison scripts
results/    Reported metrics and figure index
simulink/   Simulink model
```

## Run the MATLAB simulations

1. Open MATLAB and set the current folder to `matlab/`.
2. Run `step_astsmc.m` for the 0.5 rad step case.
3. Run `sine_astsmc.m` for the 1 rad, 0.05 Hz sine case.

The scripts use a 1 ms fixed integration step and simulate 60 seconds. They define the yaw plant and controller directly, then plot tracking and control signals. See [the reproduction guide](docs/reproduction.md) for the Simulink comparison workflow and its workspace requirements.

## Controller and model

The yaw-only reduced plant uses yaw angle, yaw angular velocity, and tail motor torque as its states. In the MATLAB simulation, pitch-related terms are set to zero, as noted in the source script. This repository therefore documents the yaw-channel simulation represented by the included code; it does not claim that the supplied script is a complete coupled two-axis TRMS implementation.

For the mathematical model, sliding surface, adaptive law, and Lyapunov argument, see the [theory and stability notes](docs/theory.md). The [model notes](docs/model-notes.md) describe the scope and assumptions.

For a reference yaw trajectory $r(t)$, define $e_1=\rho-r$, $e_2=\dot\rho-\dot r$, and

$$
s=N_{h1}e_1+N_{h2}e_2+N_{h2}\tau_2,\qquad N_{h1}=9,\;N_{h2}=6.
$$

The controller uses an adaptive super-twisting term to drive $s$ toward zero. Under the matched-uncertainty assumptions, its Lyapunov analysis gives finite-time convergence when the robust gain dominates the disturbance bound; with gain projection and boundary-layer regularization, the implementation targets a small neighborhood of zero.

## Paper

**Adaptive Super Twisting Sliding Mode Control for Robust Yaw Stabilization of Twin Rotor MIMO System**  
Published version: [IEEE Xplore](https://ieeexplore.ieee.org/document/11648892). See the [publication record](docs/publication.md).

## Scope and status

The reported results are simulations described in the paper.
