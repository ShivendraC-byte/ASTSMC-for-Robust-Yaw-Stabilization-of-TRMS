% Compare MATLAB script vs Simulink yaw
% Requires: yaw (from Simulink), and MATLAB-run

% quick checks
% Check whether the variable 'yaw' existst in matlab workspace or not and it
%is coming from simulink
if ~exist('yaw','var')
    error('yaw not found. Run Simulink and export yaw as yaw.');
end
% Ensures that the MATLAB simulation has already been run
if ~exist('t','var') || ~exist('rho_hist','var')
    error('MATLAB-run variables t and rho_hist not found. Run the MATLAB script first.');
end

% Update simulation time to 60 seconds
Tsim = 60;  
t = 0:Ts:Tsim;
 
% Inspect yaw briefly
disp('yaw.signals.label:'); disp(yaw.signals.label);
disp('yaw.signals.values size:'), disp(size(yaw.signals.values));

% Determine which column matches rho_hist best
% Extract simulink time and signals
sim_time = yaw.time(:);
sim_vals = yaw.signals.values;
colCount = size(sim_vals,2);

% Interpolate MATLAB run onto sim time for quick RMSE
mat_on_sim = interp1(t, rho_hist, sim_time, 'linear', 'extrap');

rmse_cols = zeros(1,colCount);
for c=1:colCount
    rmse_cols(c) = sqrt(mean((mat_on_sim - sim_vals(:,c)).^2));
end
% Finds the most suitable column
[~, bestCol] = min(rmse_cols);
fprintf('Column RMSEs on sim time: %s  -> selected column %d\n', mat2str(rmse_cols,6), bestCol);

% Interpolate chosen sim column onto MATLAB time base
sim_chosen = sim_vals(:,bestCol);
t_common = t(:);
sim_on_t = interp1(sim_time, sim_chosen, t_common, 'linear', 'extrap');
mat_on_t = rho_hist(:);

% Units check hint
% sim_on_t = deg2rad(sim_on_t);

% RMSE
rmse_all = sqrt(mean((mat_on_t - sim_on_t).^2));
fprintf('Overall RMSE = %.6e rad (%.4f deg)\n', rmse_all, rmse_all*180/pi);

% Full Plot
figure('Name','Yaw:','Color','w','Position',[100 100 900 400]);
plot(t_common, mat_on_t, 'b-', 'LineWidth', 2.5); hold on;
plot(t_common, sim_on_t, 'r--', 'LineWidth', 2.5);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Yaw (rad)','FontWeight','bold','FontSize',16);
legend('ASTSMC','Sushil Karvekar et. al','Location','northeast');

title(sprintf('Yaw tracking:(RMSE = %.4e rad = %.4f°)', rmse_all, rmse_all*180/pi), ...
      'FontWeight','bold','FontSize',16);

grid on; 
ylim([-0.6 0.8]); 
yticks(-0.6:0.2:0.8);

set(gca,'FontSize',16,'FontWeight','bold','LineWidth',1.8);

% Zoomed Plot
t0 = 0.95; 
t1 = 1.2; 
idxZoom = t_common>=t0 & t_common<=t1;

figure('Name','Yaw: Zoom around step','Color','w','Position',[150 150 800 300]);
plot(t_common(idxZoom), mat_on_t(idxZoom),'b-','LineWidth',1.6); hold on;
plot(t_common(idxZoom), sim_on_t(idxZoom),'r--','LineWidth',1.2);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Yaw (rad)','FontWeight','bold','FontSize',16);

legend('MATLAB','Simulink','Location','northeast');

grid on; 
ylim([-0.6 0.8]);

set(gca,'FontSize',16,'FontWeight','bold','LineWidth',1.8);
