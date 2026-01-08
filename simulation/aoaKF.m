%% Linear Kalman Filter (regular KF) for angle-only data
% CSV: column1 = time [ms], column2 = angle [deg]
clear; close all; clc;

% ---- Load data (user CSV) ----
data = readmatrix("AoACar.csv");   % replace filename if needed
t_ms      = data(:,1);
theta_deg = data(:,2);

t  = t_ms/1000;
dt = mean(diff(t));           % sampling (s)
N  = length(t);

% ---- Convert to radians for internal model ----
theta_meas = deg2rad(theta_deg);

% ---- Linear continuous-time model (small-angle approx)
% x = [theta; theta_dot]
% x_dot = A_cont * x
k_damp = 1.9;   % damping (1/s)      - tune if needed
k_drag = 0.25;  % restoring coef     - tune if needed

A_cont = [ 0,      1;
          -k_drag, -k_damp ];

% Discretize: Ad = expm(A_cont*dt)
Ad = expm(A_cont * dt);

% No control input (B = 0)
B = zeros(2,1);

% Measurement matrix (we measure theta only)
H = [1 0];

% ---- Noise covariances (tune) ----
% initial process noise Q and measurement noise R (radians^2)
Q = diag([5e-5, 2e-4]);       % baseline process noise
Q_base = Q(2,2);              % base for adaptive rule
R = deg2rad(0.8)^2;           % measurement variance (~0.8 deg std)

% ---- Initial state and covariance ----
x = [theta_meas(1); 0];       % initial [theta; theta_dot]
P = diag([1e-3, 1e-3]);

% ---- Storage ----
x_log = zeros(2,N);
P_log = zeros(2,2,N);
theta_filtered = zeros(N,1);

prev_innov = 0;

% ---- Discrete-time KF loop ----
for k = 1:N
    % Prediction
    x_pred = Ad * x;                % x_{k|k-1}
    P_pred = Ad * P * Ad.' + Q;    % P_{k|k-1}
    
    % Measurement
    y = theta_meas(k);              % scalar
    
    % Innovation
    innov = y - H * x_pred;         % measurement residual
    
    % ----- adaptive Q(2,2) (optional, kept from EKF behavior) -----
    % Boost Q(2,2) when innovation changes sign (indicates oscillation)
    % err_mag = abs(innov);
    % oscillation = (innov * prev_innov < 0);
    % if oscillation
    %     Q(2,2) = Q_base * (1 + 60 * err_mag);
    % else
    %     Q(2,2) = Q_base * (1 + 5 * err_mag);
    % end
    % Q(2,2) = min(max(Q(2,2), Q_base), 0.05);
    % prev_innov = innov;
    % -------------------------------------------------------------
    
    % Kalman gain
    S = H * P_pred * H.' + R;       % innovation covariance
    K = P_pred * H.' / S;           % 2x1 gain
    
    % Update
    x = x_pred + K * innov;         % x_{k|k}
    P = (eye(2) - K * H) * P_pred;  % P_{k|k}
    
    % Store
    x_log(:,k) = x;
    P_log(:,:,k) = P;
    theta_filtered(k) = x(1);
end

% ---- Convert to degrees for plotting ----
theta_f_deg = rad2deg(theta_filtered);

% ---- Plot ----
figure('Position',[200 200 900 420]);
plot(t, theta_deg, 'r-', 'DisplayName','Measured (deg)'); hold on;
plot(t, theta_f_deg, 'b-', 'LineWidth',1.4, 'DisplayName','KF filtered (deg)');
xlabel('Time [s]'); ylabel('Angle [deg]');
legend('Location','best'); grid on;
title('Linear Kalman Filter (small-angle approximation)');

% ---- Optional: export filtered data ----
% out = [t_ms, theta_deg, theta_f_deg];
% writematrix(out, 'filtered_output.csv');   % uncomment to save
