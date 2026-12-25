close all; clc;

%% Plant parameters (Given)
I2 = 0.02;
a2 = 0.02; b2 = 0.09;
B1rhoh = 0.1;
k2 = 0.8;
T20 = 1; T21 = 1;

%% Controller params
N_h1 = [9 6]; N_h2 = 6; % Base paper
rho1 = 4; rho2 = 1.7; % Base paper
phi = 0.01; u_sat = 12;
beta1 = 1.0; beta2 = 1.0; 
alpha1 = 1.5; alpha2 = 1.5;
bm1 = 1; bm2 = 1;
beta_min = 0.01; % lower limit
beta_max = 10; % protect from gain blowup
u_st_max = 30; % It has to be small but not too small or nor too big. Chosen such that strong but super twisting action
Ts = 0.001;

%% Simulation settings
Tsim = 60;              % changed to 60 seconds
t = 0:Ts:Tsim; 
N = numel(t);

REF_MODE = 'step';
r_step_amp = 0.5; 
r_step_time = 1.0;

%% Initialize
%% rho - yaw angle; w - yaw angular velocity; tau2 - tail rotor motor torque
%% Starting from initial things i.e. at rest
rho = 0; w = 0; tau2 = 0;
rho_hist = zeros(1,N); %% rho_hist = [0 0 0 ..... 0]
ref_hist = zeros(1,N); %% ref_hist = [0 0 0 ..... 0]
u_hist = zeros(1,N);
s_hist = zeros(1,N);
beta1_hist = zeros(1,N); 
beta2_hist = zeros(1,N);

sat = @(x) (abs(x)>1).*sign(x) + (abs(x)<=1).*x; %% Kind of sat function used in reaching equation

%% SIMULATION LOOP
for k = 1:N
    tk = t(k);

    %% Reference signal
    if strcmpi(REF_MODE,'step') %% Compare String
        r = (tk >= r_step_time) * r_step_amp; %% In notebook
        rdot = 0; 
        rddot = 0;
    end
    ref_hist(k) = r;

    %% CONTROLLER
    % Tracking errors
    e1 = rho - r;        % yaw position error
    e2 = w - rdot;       % yaw rate error

    % Sliding surface
    % Equation number 24
    s = N_h1(1)*e1 + N_h1(2)*e2 + N_h2 * tau2;
    s_hist(k) = s;

    % Adaptive gain update (ASTSMC)
    % Equation number 32 & 33
    beta1_dot = (1/alpha1)*(abs(s) - bm1^2 * beta1);
    beta2_dot = (1/alpha2)*(abs(s) - bm2^2 * beta2);

    %% Beta_min <= Beta1 <= Beta_max (Same for beta2)
    beta1 = max(beta_min, min(beta_max, beta1 + Ts * beta1_dot)); 
    beta2 = max(beta_min, min(beta_max, beta2 + Ts * beta2_dot));

    beta1_hist(k) = beta1;
    beta2_hist(k) = beta2;

    % Super-twisting control term
    % Equation number 31
    u_st = beta1 * sqrt(abs(s) + 1e-9) * sign(s) ... %% why 1e-9? Because if anytime s=0; then system can produce chatter. This saves the system form chattering and maintain the smoothness. We write the eqn normally but it is added in programming for chattering purpose.  
         + beta2 * sign(s);

    u_st = max(-u_st_max, min(u_st_max, u_st)); %% why? -ust,max <= ust <= ust,max

    % Reaching law
    % Equation number 29
    reaching = rho1*s + rho2*sat(s/phi) + u_st;

    % Feedforward term (zero for step input)
    ff = N_h1(2) * (-rddot);

    % Control voltage computation   
    B_h2 = k2 / T21;
    u_raw = -(reaching + ff) / (N_h2 * B_h2); %% Equation number 30
    u = max(-u_sat, min(u_sat, u_raw)); %% u = satu_sat(u_raw)

    u_hist(k) = u;

    %% MAIN PLANT DYNAMICS
    % THIS IS THE TRMS YAW PLANT
  
    % 1) Kinematic equation: yaw angle
    %    d(rho)/dt = w
    % Equation number 13
    rho = rho + Ts * w; 

    % 2) Yaw mechanical dynamics
    %    d(w)/dt = (a2*tau2^2 + b2*tau2 - B1rhoh*w) / I2
    % Equation number 14
    w = w + Ts * (a2 * tau2^2 + b2 * tau2 - B1rhoh*w) / I2;  %% Other two terms are missing because of tau1 which is of pitch. and here pitch i.e. tau1 is taken to be zero.

    % 3) Motor (actuator) dynamics
    %    d(tau2)/dt = -(T20/T21)*tau2 + (k2/T21)*u
    % Equation number 15
    tau2 = tau2 + Ts * ( -(T20/T21)*tau2 + (k2/T21)*u ); 

    % Log plant output
    rho_hist(k) = rho;
end

%% Verification metrics
%% rho_hist is actual yaw angle
%% ref_hist is desired yaw angle
err_rad = rho_hist - ref_hist;
RMSE_rad = sqrt(mean(err_rad.^2)); %% for better tracking
RMSE_deg = RMSE_rad * 180/pi; %% conversion of rad to degree

final_val = mean(rho_hist(end-5000:end)); %% to compute the yaw angle at end of simulation. Last 5000 samples or last 5 sec
peak_val = max(rho_hist); %% to compute overshoot
overshoot_pct = 100*(peak_val - final_val)/(abs(final_val)+eps); %% same thing in percentage form

tol = 0.02 * abs(r_step_amp); %% tolerance band of +- 2%
idx_settle = find(abs(rho_hist - final_val) > tol, 1, 'last');
%% to check for the settling time. if response never leave sthe band then settling time is 0 otherwise the settling time that has been noted is time just after the last violation
if isempty(idx_settle)
    Ts_time = 0;
else
    Ts_time = t(min(N, idx_settle + 1));
end

%% 1️⃣ Yaw Tracking
figure('Name','Yaw Tracking','Color','w');
plot(t, ref_hist, 'b', 'LineWidth', 5.5); hold on;
plot(t, rho_hist, 'r--', 'LineWidth', 5.5);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Yaw (rad)','FontWeight','bold','FontSize',16);

legend('Reference','Yaw (ASTSMC)','Location','east');
title(sprintf('Yaw Tracking (RMSE = %.4f rad = %.4f°)', RMSE_rad, RMSE_deg), ...
      'FontWeight','bold','FontSize',16);

xlim([0 15]); %changes
ylim([-0.02 0.52]); %changes
% ylim([-0.1 0.8]);

grid off;

set(gca,'FontSize',36,'FontWeight','bold','LineWidth',3.8);
exportgraphics(gcf,'yaw_tracking.png','Resolution',300)

%% 2️⃣ Control Input
figure('Name','Control Input','Color','w');
plot(t, u_hist, 'm', 'LineWidth', 2.5);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Control Voltage u_h (V)','FontWeight','bold','FontSize',16);

legend('Control Input','Location','northeast');
title('Control Input (u_h) vs Time', ...
      'FontWeight','bold','FontSize',16);

xlim([0 15]);
ylim([-1 5]);
grid off;

set(gca,'FontSize',16,'FontWeight','bold','LineWidth',1.8);


%% 3️⃣ Sliding Surface s(t)
figure('Name','Sliding Surface','Color','w');
plot(t, s_hist, 'k', 'LineWidth', 2.5);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Sliding Surface s','FontWeight','bold','FontSize',16);

legend('s(t)','Location','northeast');
title('Sliding Surface Evolution','FontWeight','bold','FontSize',16);

ylim([-0.6 0.6]);
grid on;

set(gca,'FontSize',16,'FontWeight','bold','LineWidth',1.8);
