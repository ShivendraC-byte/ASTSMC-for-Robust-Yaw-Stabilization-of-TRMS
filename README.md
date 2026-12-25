# Adaptive Super-Twisting Control for TRMS Yaw Stabilization

Research and simulation files for an adaptive super-twisting sliding-mode controller (ASTSMC) applied to the yaw channel of a Twin Rotor MIMO System (TRMS).

The project studies yaw tracking with step and sinusoidal references. The controller combines a sliding-mode reaching law with adaptive gains and a super-twisting term to improve robustness while limiting chattering.

## Results at a glance

| Reference | Tracking RMSE | Other reported result |
| --- | ---: | --- |
| 0.5 rad step | 0.046144 rad (2.6438 deg) | 6.237 s settling time; no overshoot reported |
| 1 rad, 0.05 Hz sine | 0.155135 rad (8.8886 deg) | 13.81 deg peak error; control range -0.460 to 2.420 V |

These values are taken from the submitted paper. The figures below are the supplied MATLAB result plots.

### Step tracking

![Yaw tracking for a 0.5 rad step reference](figures/step/yaw-tracking-step.png)

### Sinusoidal tracking

![Yaw tracking for a 1 rad, 0.05 Hz sinusoidal reference](figures/sine/yaw-tracking-sine.png)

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

The gain update, sliding surface, plant parameters, and actuator limits are defined in the scripts. See [model notes](docs/model-notes.md) for the scope and assumptions.

## Paper

**Adaptive Super Twisting Sliding Mode Control for Robust Yaw Stabilization of Twin Rotor MIMO System**  
Shivendra Chaurasia, Gaurav Kumar Rai, and Deepak Kumar  
Department of Electrical Engineering, MNNIT Allahabad, Prayagraj, India  
IEEE GCON 2026 submission.

The submitted manuscript PDF is intentionally not included here. Publication details such as the final proceedings citation and DOI can be added when available. See [publication record](docs/publication.md).

## Scope and status

The reported results are simulations described in the paper. The thesis also contains a separate chapter about real-time implementation; hardware data and a complete hardware project are not included in this repository snapshot.

No reuse license has been added. Please confirm ownership and publication permissions before making the repository public or redistributing manuscript material.
