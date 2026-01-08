% ekf_sensor_ring.m
clear; clc; close all;

%% --- Load data ---
data = readtable('AoATest3.csv');     % first col: time [ms], second col: angle [deg]
t_ms = data{:,1};
z_meas = data{:,2};

% convert time to seconds
t = t_ms * 1e-3;
Ts = mean(diff(t));
n = numel(t);
fprintf('Average sample time Ts = %.4f s\n', Ts);

%% --- Model parameters (tune wn,zeta to match sensor ringing) ---
omega_n = 2*pi*0.5;   % [rad/s] try 20 Hz as start (adjust to match ringing)
zeta = 0.05;         % light damping start (adjust)
% Note: if ringing frequency seen in data is ~f Hz, set omega_n = 2*pi*f

%% --- Continuous-time state matrix (states: s, x1, x2, b) ---
% x = [s; x1; x2; b]
A = [ 0            0               0           0;
      0            0               1           0;
    omega_n^2  -omega_n^2   -2*zeta*omega_n   0;
      0            0               0           0 ];
% measurement: z = x1 + b + v
H = [0 1 0 1];

% Discretize
Ad = expm(A * Ts);
Hd = H;   % measurement matrix unchanged

%% --- Noise covariances (tune) ---
% process noise: small for s and b (true value and bias nearly constant),
% larger on x2 to allow sensor excitation/unmodelled forcing.
Q = diag([1e-1, 1.5e-1, 1e-2, 1e-10]);    % tune these
% measurement noise estimate from early samples (or use known sensor noise)
R = 100;%var(z_meas(1:min(50,n)));          % variance estimate

%% --- Initial conditions ---
x_hat = zeros(4, n);
% initialize s and x1 from first measurement (assume bias small initially)
x_hat(:,1) = [ z_meas(1); z_meas(1); 0; 0 ];
P = diag([0.2, 0.1, 0.1, 0.1]);   % initial covariance (tune)

%% --- Kalman/EKF loop (linear here; Jacobians constant) ---
for k = 2:n
    % Prediction
    x_pred = Ad * x_hat(:,k-1);
    P_pred = Ad * P * Ad' + Q;

    % Update
    z_pred = Hd * x_pred;
    y = z_meas(k) - z_pred;
    S = Hd * P_pred * Hd' + R;
    K = P_pred * Hd' / S;
    x_hat(:,k) = x_pred + K * y;
    P = (eye(4) - K * Hd) * P_pred;
end

%% === Plot measured vs filtered ===
figure;
plot(t, z_meas, 'k.', 'DisplayName', 'Measured angle (sensor)');
hold on;
plot(t, x_hat(1,:), 'r-', 'LineWidth', 1.5, 'DisplayName', 'EKF estimated true angle');
grid on;
xlabel('Time [s]');
ylabel('Angle [deg]');
legend('Location','best');
title('EKF Filter Output vs Sensor Measurement');


%% --- Diagnostic prints ---
fprintf('Final estimates:\n s = %.5f deg, bias = %.5f deg\n', x_hat(1,end), x_hat(4,end));
