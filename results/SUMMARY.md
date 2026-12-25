# Reported simulation results

The values below are transcribed from the [published paper](https://ieeexplore.ieee.org/document/11648892). They are not a fresh execution of the MATLAB or Simulink files.

| Scenario | Reference | RMSE | Settling / peak error | Control range |
| --- | --- | ---: | --- | --- |
| Step | 0.5 rad step at 1 s | 0.046144 rad (2.6438 deg) | 6.237 s settling; no overshoot reported | -0.592 to 4.440 V |
| Sine | 1 rad amplitude, 0.05 Hz | 0.155135 rad (8.8886 deg) | 13.81 deg peak error | -0.460 to 2.420 V |

The paper reports that the sliding reaching condition was satisfied at 98.94% of measured points for the step case. Its adaptive-gain ranges are 0.010-0.999 for the step case and 0.010-1.029 for the sine case.

## Figures

- [Step yaw tracking](../figures/step/yaw-tracking-step.png)
- [Step control input](../figures/step/control-step.png)
- [Step comparison](../figures/step/step-comparison.png)
- [Sine yaw tracking](../figures/sine/yaw-tracking-sine.png)
- [Sine control input](../figures/sine/control-sine.png)
- [Sine comparison](../figures/sine/sine-comparison.png)
