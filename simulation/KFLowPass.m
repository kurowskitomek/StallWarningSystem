%% Linear Kalman Filter with built-in low-pass filter (0.44 Hz cutoff)
clear; close all; clc;

% ---- Load data ----
data = readmatrix("AoACar.csv");
t_ms      = data(:,1);
theta_deg = data(:,2);

t  = t_ms/1000;
dt = 0.009;
N  = length(t);

theta_meas = deg2rad(theta_deg);

%% ----- Model parameters -----
k_damp = 2.0;      % damping
k_drag = 0.25;     % restoring
tau_lpf = 1/(2*pi*1.5);  % LPF time constant

%% ------ Continuous-time A -------
% States: [theta; theta_dot; theta_LP]
A_cont = [ 0       1        0;
          -k_drag -k_damp  0;
           1/tau_lpf 0   -1/tau_lpf ];

% discretization
%Ad = expm(A_cont*dt);

Ad = eye(3) + A_cont * dt;

% Measurement matrix
H = [1 0 0];   % measure only theta

%% ---- Covariances ----
Q = diag([5e-5, 2e-4, 2e-5]);   % LPF state has small Q
R = deg2rad(0.01)^2;

%% ---- Initial state ----
x = [theta_meas(1); 0; theta_meas(1)];
P = diag([1e-3,1e-3,1e-3]);

%% ---- Loop ----
prev_innov = 0;
theta_filt = zeros(N,1);

for k = 1:N
    % Prediction
    x_pred = Ad * x;
    P_pred = Ad * P * Ad.' + Q;

    y = theta_meas(k);
    innov = y - H*x_pred;

    % Update
    S = H * P_pred * H.' + R;
    K = P_pred * H.' / S;
    x = x_pred + K * innov;
    P = (eye(3) - K*H) * P_pred;

    theta_filt(k) = x(3);  % <- use low-pass-filtered state
end

%% ---- Convert back to deg ----
theta_f_deg = rad2deg(theta_filt);

%% ---- Plot ----
figure; hold on; grid on;
plot(t, theta_deg, 'r', 'DisplayName','Raw angle');
plot(t, theta_f_deg, 'b', 'LineWidth',1.4, 'DisplayName','KF+LPF output');
xlabel("Time [s]");
ylabel("Angle [deg]");
title("KF + LPF");
legend;
