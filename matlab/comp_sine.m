% Compare Simulink 'yaw' vs MATLAB 'rho_hist' using the same reference
clc; close all;

% Sanity checks
if ~exist('yaw','var')
    error('yaw not found. Run your Simulink model first and export To Workspace as "yaw" (Structure with time).');
end
if ~exist('t','var') || ~exist('rho_hist','var')
    error('MATLAB simulation results t and rho_hist not found. Run your MATLAB sine simulation first.');
end

% Force simulation time = 60 s 
simEnd = 60;    % limit comparison to 60 seconds

% Trim MATLAB time and response to 0–60 s
idxMat60 = (t <= simEnd);
t = t(idxMat60);
rho_hist = rho_hist(idxMat60);

%  Sine reference 
A_ref = 1;            % amplitude = 1 rad
f_ref = 0.05;         % frequency = 0.05 Hz  (period = 20 s)
r = A_ref * sin(2*pi*f_ref * t);

% Extract Simulink data
if isfield(yaw, 'time')
    time_sim = yaw.time(:);
    idx60 = (time_sim <= simEnd);
    time_sim = time_sim(idx60);
else
    error('yaw.time not found. Ensure To Workspace block used "Structure with time".');
end

sim_vals = yaw.signals.values(idx60, :);
[nSimRows, nCols] = size(sim_vals);
fprintf('Simulink output has %d rows x %d columns.\n', nSimRows, nCols);

if isfield(yaw.signals, 'label')
    disp('Simulink signal label(s):'); 
    disp(yaw.signals.label);
end

rho_mat_on_sim = interp1(t, rho_hist, time_sim, 'linear', 'extrap');
rmse_cols = zeros(1, nCols);
for c = 1:nCols
    rmse_cols(c) = sqrt(mean((rho_mat_on_sim(:) - sim_vals(:,c)).^2));
end
[rmse_best, bestCol] = min(rmse_cols);
fprintf('RMSEs per column: %s\n', mat2str(rmse_cols,6));
fprintf('Selected best column: %d  (RMSE = %.6f rad)\n', bestCol, rmse_best);

sim_best = sim_vals(:, bestCol);

% Units check
maxSim = max(abs(sim_best));
maxMat = max(abs(rho_hist));
if maxSim > 2*pi && maxMat < 2*pi
    warning('Simulink output appears in degrees. Converting to radians...');
    sim_best = deg2rad(sim_best);
end

% Interpolate Simulink to MATLAB time
rho_sim_on_mat = interp1(time_sim, sim_best, t, 'linear', 'extrap');

% Compute RMSE
rmse_final = sqrt(mean((rho_hist(:) - rho_sim_on_mat(:)).^2));
fprintf('\nOverall RMSE = %.6f rad (%.4f deg)\n', ...
    rmse_final, rmse_final*180/pi);

%  Full overlay plot
figure('Name','MATLAB vs Simulink - Full Overlay','Color','w', ...
       'Position',[100 100 950 400]);

plot(t, r, 'b-', 'LineWidth', 3); hold on;                   % reference (blue)
plot(t, rho_hist, 'r--', 'LineWidth', 2.5);                  % MATLAB (ASTSMC)
plot(t, rho_sim_on_mat, 'g-',  'LineWidth', 2.5);            % Simulink (SMC)

xlabel('Time (s)', 'FontWeight','bold', 'FontSize',16);
ylabel('Yaw (rad)', 'FontWeight','bold', 'FontSize',16);

legend('Reference','ASTSMC','SMC', 'Location','northeast');

title(sprintf('Sine Tracking (RMSE = %.4f rad = %.4f°)', ...
      rmse_final, rmse_final*180/pi), ...
      'FontWeight','bold', 'FontSize',18);

grid on;
set(gca, 'FontSize',16, 'FontWeight','bold', 'LineWidth',1.8);

% Zoomed-in plot
period = 1/f_ref;

tZoomStart = 10; 
tZoomEnd   = tZoomStart + 3*period;
idxZoom    = (t >= tZoomStart & t <= tZoomEnd);

figure('Name','Zoomed Comparison','Color','w', ...
       'Position',[150 150 850 300]);

plot(t(idxZoom), r(idxZoom), 'b-', 'LineWidth', 3); hold on;
plot(t(idxZoom), rho_hist(idxZoom), 'r--', 'LineWidth', 2.5);
plot(t(idxZoom), rho_sim_on_mat(idxZoom),'g-',  'LineWidth', 2.5);

xlabel('Time (s)', 'FontWeight','bold', 'FontSize',16);
ylabel('Yaw (rad)', 'FontWeight','bold', 'FontSize',16);

legend('Reference','MATLAB','Simulink','Location','northeast');

title(sprintf('Zoomed Tracking (%.1f–%.1f s) — RMSE = %.4f rad', ...
      tZoomStart, tZoomEnd, rmse_final), ...
      'FontWeight','bold', 'FontSize',18);

grid on;
set(gca, 'FontSize',16, 'FontWeight','bold', 'LineWidth',1.8);

%Summary
fprintf('\n=== Comparison Summary ===\n');
fprintf('Best Simulink column: %d\n', bestCol);
fprintf('RMSE: %.6f rad (%.4f deg)\n', rmse_final, rmse_final*180/pi);
fprintf('Reference: amplitude 1 rad, frequency 0.05 Hz (period 20 s)\n');
fprintf('Plots updated to match the reference in your image.\n');
