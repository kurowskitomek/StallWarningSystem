%% EKF with nonlinear aerodynamic restoring term + internal LPF state
% CSV format: column1 = time [ms], column2 = angle [deg]
clear; close all; clc;

%% --------- Load data ----------
data = readmatrix("AoACar.csv");   % replace filename if needed
t_ms = data(:,1);
theta_deg = data(:,2);

t = t_ms/1000;
dt = mean(diff(t));    % sampling interval (s)
N  = length(t);

% convert to radians
theta_meas = deg2rad(theta_deg);

%% --------- Model parameters (tune as needed) ----------
k_damp = 1.9;      % viscous damping coefficient (1/s)
k_drag = 0.25;     % nonlinear restoring coefficient (rad/s^2 per rad)
f_lpf = 1.5;     % LPF cutoff (Hz) used for theta_LP state
tau_lpf = 1/(2*pi*f_lpf);

% Process/measurement noise (initial choices)
R_nominal = deg2rad(0.6)^2;  % measurement variance (rad^2)
R_osc     = deg2rad(1.0)^2;  % when oscillating, trust less

% process noise baseline (continuous-time-like magnitude then used in discrete)
Q_base = diag([5e-5, 2e-4, 5e-5]);  % [theta, theta_dot, theta_LP]
Q = Q_base;

% bounds / adaptive Q settings for theta_dot
Qdot_base = Q_base(2,2);
Qdot_min  = Qdot_base;
Qdot_max  = 0.02;

%% --------- EKF state definition ----------
% x = [ theta;
%       theta_dot;
%       theta_LP ]   (all in radians / rad/s)
x = [ theta_meas(1); 0; theta_meas(1) ];
P = eye(3) * 1e-3;   % initial covariance

% helper for RK4 prediction of continuous dynamics f(x)
f_cont = @(x) [ x(2);
                -k_drag * sin(x(1)) - k_damp * x(2);
                (x(1) - x(3)) / tau_lpf ];

% Jacobian df/dx (continuous-time)
% df/dx = [ 0, 1, 0;
%           -k_drag*cos(theta), -k_damp, 0;
%           1/tau_lpf, 0, -1/tau_lpf ]
jacobian_f = @(x) [ 0, 1, 0;
                    -k_drag * cos(x(1)), -k_damp, 0;
                    1/tau_lpf, 0, -1/tau_lpf ];

% measurement model: h(x) = theta (we measure raw angle)
H = [1 0 0];

% storage
x_log = zeros(3,N);
P_log = zeros(3,3,N);
theta_lp_out = zeros(N,1);

prev_innov = 0;

%% --------- EKF loop ----------
for k = 1:N
    % ---- Prediction (RK4 on continuous dynamics) ----
    % integrate x_dot = f_cont(x) over dt using RK4
    k1 = f_cont(x);
    k2 = f_cont(x + 0.5*dt*k1);
    k3 = f_cont(x + 0.5*dt*k2);
    k4 = f_cont(x + dt*k3);
    x_pred = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4);
    
    % Compute Jacobian at current x for linearized covariance propagation
    F_cont = jacobian_f(x);         % continuous-time Jacobian
    % Discrete-time approximation of transition Jacobian: Fd ≈ I + F_cont*dt
    Fd = eye(3) + F_cont * dt;
    
    % Discretize process noise roughly (we treat Q as discrete already)
    P_pred = Fd * P * Fd' + Q;
    
    % ---- Measurement update ----
    y = theta_meas(k);              % measured raw angle (rad)
    innov = y - H * x_pred;         % innovation (residual)
    
    % Detect oscillation by sign change of innovation (simple)
    oscillation = (innov * prev_innov < 0);
    prev_innov = innov;
    
    % ---- Mild adaptive Q on theta_dot (helps damp oscillations quickly) ----
    err_mag = abs(innov);
    if oscillation
        q2 = Qdot_base * (1 + 20 * err_mag);   % moderate boost
    else
        q2 = Qdot_base * (1 + 4 * err_mag);
    end
    q2 = min(max(q2, Qdot_min), Qdot_max);
    Q(2,2) = q2;
    % Since Q changed, re-evaluate P_pred more accurately
    P_pred = Fd * P * Fd' + Q;
    
    % Adaptive measurement variance scheduling
    if oscillation
        Rk = R_osc;
    else
        Rk = R_nominal;
    end
    
    % Kalman gain and update
    S = H * P_pred * H' + Rk;
    K = P_pred * H' / S;          % 3x1 gain
    x = x_pred + K * innov;
    P = (eye(3) - K * H) * P_pred;
    
    % Save logs
    x_log(:,k) = x;
    P_log(:,:,k) = P;
    theta_lp_out(k) = x(3);   % use low-pass state as the smooth output
end

%% --------- Results (convert to degrees and plot) ----------
theta_lp_deg = rad2deg(theta_lp_out);
theta_meas_deg = theta_deg;   % original degrees

figure('Position',[200 200 1000 480]);
subplot(1,1,1);
plot(t, theta_meas_deg, 'Color',[0.7 0.2 0.2], 'DisplayName','Measured (deg)'); hold on;
plot(t, theta_lp_deg, 'b', 'LineWidth',1.4, 'DisplayName','EKF filtered LPF (deg)');
xlabel('Time [s]'); ylabel('Angle [deg]');
legend('Location','best'); grid on;
title('EKF: angle measurement and filtered LPF output');

% subplot(2,1,2);
% plot(t, rad2deg(x_log(1,:)), '--', 'DisplayName','EKF θ (deg)'); hold on;
% plot(t, rad2deg(x_log(2,:)), '-.', 'DisplayName','EKF θdot (deg/s)');
% xlabel('Time [s]'); ylabel('State (deg / deg/s)');
% legend('Location','best'); grid on;
% title('EKF internal states');
% 
% fprintf('EKF finished. Final Q(2,2)=%.3e, last innovation = %.3e rad\n', Q(2,2), innov);
