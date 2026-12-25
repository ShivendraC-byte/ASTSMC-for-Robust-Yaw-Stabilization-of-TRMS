# Model notes

## Scope

The included MATLAB ASTSMC scripts simulate the horizontal yaw channel with three states:

- yaw angle, `rho`
- yaw angular velocity, `w`
- tail-rotor motor torque, `tau2`

The yaw acceleration uses the inertia, nonlinear static characteristic, and friction terms defined in the script. The tail motor is represented by a first-order actuator model. The script comments explicitly state that pitch-related terms are omitted by taking the pitch-side motor torque as zero.

## Controller

The scripts form a sliding variable from yaw position error, yaw-rate error, and tail motor torque. An adaptive update law adjusts two gains, which enter a super-twisting control term. A saturation function is used in the reaching law, and the final control voltage is limited by `u_sat`.

## Numerical setup

- Fixed step: `Ts = 0.001` s
- Simulation horizon: 60 s
- Step reference: 0.5 rad, applied at 1 s
- Sine reference: 1 rad amplitude at 0.05 Hz
- Integration: forward Euler updates in the MATLAB scripts

The submitted paper describes a nonlinear yaw subsystem and a Lyapunov-based stability argument. For exact equation definitions and the full controller derivation, consult the paper through its authorized publication source.
