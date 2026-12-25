clc;

%% Plant parameters (Given)
I2 = 0.02;
a2 = 0.02; b2 = 0.09;
B1rhoh = 0.1;
k2 = 0.8;
T20 = 1; T21 = 1;

%% Controller params
N_h1 = [9 6]; N_h2 = 6; % Base Paper
rho1 = 4; rho2 = 1.7; % Base Paper
phi = 0.01; u_sat = 12;
beta1 = 1.0; beta2 = 1.0; 
alpha1 = 1.5; alpha2 = 1.5;
bm1 = 1; bm2 = 1;
beta_min = 0.01;  %% lower limit
beta_max = 10;  %% protect from gain blowup
u_st_max = 30; %% It has to be small but not too small. Chosen such that strong but super twisting action
Ts = 0.001;

%% Simulation settings
Tsim = 60;
t = 0:Ts:Tsim; 
N = numel(t);

REF_MODE = 'sine';
%% r(t) = Asin(wt)
%% r(dot)(t) = Awsin(wt)
A_ref = 1.0; % Amplitude
f_ref = 0.05; % Frequency
omega = 2*pi*f_ref; % wt

%% Initialize states
%% rho - yaw angle; w - yaw angular velocity; tau2 - tail rotor motor torque
%% Starting from initial things i.e. at rest
rho = 0; w = 0; tau2 = 0;
rho_hist = zeros(1,N); %% rho_hist = [0 0 0 ..... 0]
ref_hist = zeros(1,N); %% ref_hist = [0 0 0 ..... 0]
u_hist = zeros(1,N);
s_hist = zeros(1,N);
beta1_hist = zeros(1,N); beta2_hist = zeros(1,N);

sat = @(x) (abs(x)>1).*sign(x) + (abs(x)<=1).*x; %% Kind of sat function used in reaching equation

%% Simulation
for k = 1:N
    tk = t(k);

    if strcmpi(REF_MODE,'sine') %% Compare String and if it differs then error shows
        r     = A_ref * sin(omega * tk);
        rdot  = A_ref * omega * cos(omega * tk);
        rddot = -A_ref * omega^2 * sin(omega * tk);
    else
        r     = (tk >= 1.0) * 0.5;
        rdot  = 0;
        rddot = 0;
    end
    ref_hist(k) = r;

    e1 = rho - r; % yaw position error
    e2 = w - rdot; % yaw rate error

    % Equation number 24
    s  = N_h1(1)*e1 + N_h1(2)*e2 + N_h2*tau2;
    s_hist(k) = s;
    
    % Adaptive gain update (ASTSMC)
    % Equation number 32 & 33
    beta1_dot = (1/alpha1)*(abs(s) - bm1^2 * beta1);
    beta2_dot = (1/alpha2)*(abs(s) - bm2^2 * beta2);
    
    %% Beta_min <= Beta1 <= Beta_max (Same for beta2)
    beta1 = max(beta_min, min(beta_max, beta1 + Ts*beta1_dot));
    beta2 = max(beta_min, min(beta_max, beta2 + Ts*beta2_dot));

    beta1_hist(k) = beta1;
    beta2_hist(k) = beta2;
    
    % Super-twisting control term
    % Equation number 31
    u_st = beta1 * sqrt(abs(s)+1e-9) .* sign(s) + beta2 * sign(s); %% why 1e-9? Because if anytime s=0; then system can produce chatter. This saves the system form chattering and maintain the smoothness. We write the eqn normally but it is added in programming for chattering purpose.  
    
    u_st = max(-u_st_max, min(u_st_max, u_st)); %% why? -ust,max <= ust <= ust,max
    
    % Reaching law
    % Equation number 29
    reaching = rho1*s + rho2*sat(s/phi) + u_st;

    % Feedforward term (zero for step input)
    ff = N_h1(2)*(-rddot);

    % Control voltage computation
    B_h2 = k2 / T21;
    u_raw = -(reaching + ff) / (N_h2 * B_h2); %% Equation number 30
    u = max(-u_sat, min(u_sat, u_raw)); %% u = satu_sat(u_raw)
    
    u_hist(k) = u;
    
    rho_dot = w; % Equation 13
    w_dot   = (a2*tau2^2 + b2*tau2 - B1rhoh*w) / I2; % Equation 14 %% Other two terms are missing because of tau1 which is of pitch. and here pitch i.e. tau1 is taken to be zero.
    tau2_dot = -(T20/T21)*tau2 + (k2/T21)*u; % Equation 15

    rho = rho + Ts * rho_dot;
    w   = w + Ts * w_dot;
    tau2 = tau2 + Ts * tau2_dot;
    rho_hist(k) = rho;
end

%% Performance metrics
err_rad = rho_hist - ref_hist;
RMSE_rad = sqrt(mean(err_rad.^2)); %% for better tracking
RMSE_deg = RMSE_rad * 180/pi; %% conversion of rad to degree
peak_error_deg = max(abs(err_rad))*180/pi; %% conversion of rad to degree

u_min = min(u_hist); u_max = max(u_hist);
beta1_min = min(beta1_hist); beta1_max = max(beta1_hist);
beta2_min = min(beta2_hist); beta2_max = max(beta2_hist);

fprintf('\n Verification Summary \n');
fprintf('Reference mode: %s\n', REF_MODE);
fprintf('RMSE = %.6f rad (%.4f deg)\n', RMSE_rad, RMSE_deg);
fprintf('Peak error = %.4f deg\n', peak_error_deg);
fprintf('Control range: [%.3f, %.3f] V\n', u_min, u_max);
fprintf('Adaptive beta1 range: [%.3f, %.3f]\n', beta1_min, beta1_max);
fprintf('Adaptive beta2 range: [%.3f, %.3f]\n', beta2_min, beta2_max);

%% PLots
% 1️⃣ Reference tracking
figure('Name','Yaw Tracking (Sine Reference)','Color','w','Position',[100 100 900 400]);
plot(t, ref_hist, 'b-', 'LineWidth', 5.5); hold on;
plot(t, rho_hist, 'r--', 'LineWidth', 5.5);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Yaw (rad)','FontWeight','bold','FontSize',16);
ylim([-1.1 1.1]);

lg1 = legend('Reference','ASTSMC','Location','northeast');
set(lg1,'Box','on');

title(sprintf('Sine Tracking (RMSE = %.4f rad = %.4f°)', RMSE_rad, RMSE_deg), ...
      'FontWeight','bold','FontSize',16);
grid off;

set(gca,'FontSize',29,'FontWeight','bold','LineWidth',4.5);

% 2️⃣ Control input
figure('Name','Control Input (u_h)','Color','w','Position',[150 150 900 350]);
plot(t, u_hist, 'm', 'LineWidth', 9.5);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Control Voltage u_h (V)','FontWeight','bold','FontSize',16);

title('Control Input vs Time','FontWeight','bold','FontSize',16);
grid off;

xlim([-0.2  t(end)]);

lg2 = legend('Control Input','Location','northeast');
set(lg2,'Box','on');

set(gca,'FontSize',36,'FontWeight','bold','LineWidth',4.5);

% 3️⃣ Sliding surface
figure('Name','Sliding Surface s(t)','Color','w','Position',[200 200 900 350]);
plot(t, s_hist, 'k', 'LineWidth', 1.4);

xlabel('Time (s)','FontWeight','bold','FontSize',16);
ylabel('Sliding Surface s','FontWeight','bold','FontSize',16);

title('Sliding Surface Evolution','FontWeight','bold','FontSize',16);
grid on;

lg3 = legend('s(t)','Location','northeast');
set(lg3,'Box','on');

set(gca,'FontSize',16,'FontWeight','bold','LineWidth',1.8);
