close all; clear; clc;

%% ============================================================
%  Load data (CSV format: column 1 = time [ms], column 2 = angle [deg])
% ==============================================================
data = readmatrix("AoACar.csv");
t_ms        = data(:,1);   % time in milliseconds
theta_deg   = data(:,2);   % angle in degrees

t = t_ms / 1000;           % convert to seconds
dt = mean(diff(t));        % compute sampling period

% convert angle to radians for internal processing
theta_meas = deg2rad(theta_deg);

%% ============================================================
%  EKF MODEL (you only measure angle, no pitch-rate, no inputs)
% ==============================================================
% x(1) = θ
% x(2) = θdot

% aerodynamic damping model parameters (tune as needed)
k_damp = 1.9;     % damping term
k_drag = 0.25;    % restoring force coefficient

%% ============================================================
%  Noise tuning (these are good starting points)
% ==============================================================
R = deg2rad(0.8)^2;          % measurement noise (variance of ~0.8 deg)

Q = diag([5e-5, 2e-4]);      % baseline process noise
Q_base = Q(2,2);             % baseline noise for θdot

%% ============================================================
%  Initialization
% ==============================================================
x = [theta_meas(1); 0];      % initial state guess
P = diag([1e-3, 1e-3]);      % initial covariance

theta_filtered = zeros(length(t), 1);
prev_error = 0;

%% ============================================================
%  Extended Kalman Filter Loop
% ==============================================================
for k = 1:length(t)

    % -------------------------
    %  Nonlinear system model
    % -------------------------
    % x1(k+1) = x1 + x2*dt
    % x2(k+1) = x2 + (-k_drag*sin(x1) - k_damp*x2)*dt

    f = @(x) [ x(1) + x(2)*dt;
               x(2) + (-k_drag*sin(x(1)) - k_damp*x(2)) * dt ];

    % Jacobian of f
    F = [1, dt;
        -k_drag*cos(x(1))*dt, 1 - k_damp*dt];

    % measurement model y = θ
    h = @(x) x(1);
    H = [1 0];

    % -------------------------
    %  Prediction step
    % -------------------------
    x_pred = f(x);
    P_pred = F * P * F' + Q;

    % -------------------------
    %  Measurement update
    % -------------------------
    y = theta_meas(k);
    innov = y - h(x_pred);

    % -------------------------
    %  Adaptive Q to kill oscillations
    % -------------------------
    err_mag = abs(innov);
    oscillating = (innov * prev_error < 0);

    if oscillating
        % strong boost → kills oscillations inside < 1 cycle
        Q(2,2) = Q_base * (1 + 60 * err_mag);
    else
        % weak boost → tracks steps faster
        Q(2,2) = Q_base * (1 + 5 * err_mag);
    end

    % clamp to safe limits
    Q(2,2) = min(max(Q(2,2), Q_base), 0.05);

    prev_error = innov;

    % -------------------------
    %  Kalman gain
    % -------------------------
    S = H * P_pred * H' + R;
    K = P_pred * H' / S;

    % -------------------------
    %  Update step
    % -------------------------
    x = x_pred + K * innov;
    P = (eye(2) - K * H) * P_pred;

    % store filtered angle
    theta_filtered(k) = x(1);
end

%% ============================================================
%  Plot results
% ==============================================================
figure; hold on; grid on;
plot(t, theta_deg, 'r', 'DisplayName', 'Measured angle');
plot(t, rad2deg(theta_filtered), 'b', 'LineWidth', 2, ...
     'DisplayName', 'Filtered EKF angle');
xlabel("Time [s]");
ylabel("Angle [deg]");
legend("Location", "best");
title("Angle-Only EKF with Adaptive Oscillation Suppression");
