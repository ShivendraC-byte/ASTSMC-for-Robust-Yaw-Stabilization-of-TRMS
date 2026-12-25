# Reproduction guide

## MATLAB simulations

Run each script from MATLAB with the `matlab/` folder as the current folder:

```matlab
step_astsmc
sine_astsmc
```

Each script initializes its own plant parameters, controller parameters, reference, simulation clock, and state histories. The scripts produce plots and variables in the MATLAB workspace. They use no external data files.

## MATLAB and Simulink comparison scripts

`comp_step.m` and `comp_sine.m` compare a MATLAB simulation trace against a Simulink signal named `yaw`. Run the matching MATLAB simulation first, then run `simulink/Main_Model.slx` with its output configured to export `yaw` as a structure with time. The comparison scripts expect `yaw`, `t`, and `rho_hist` in the MATLAB workspace; `comp_step.m` also uses `Ts`.

The original comparison scripts assume the model output units and selected signal are correct. Review the plotted traces and printed RMSE before treating a comparison as validated. MATLAB/Simulink release compatibility has not been recorded in the supplied project files.
