% ukf_sensor_ring.m
% Unscented Kalman Filter for sensor that rings around true value
clear; clc; close all;

%% --- Load data (first col time [ms], second col angle [deg]) ---
data = readtable('AoATest3.csv');
t_ms = data{:,1};
z_meas = data{:,2};

t = t_ms * 1e-3;          % seconds
Ts = mean(diff(t));       % sampling period
n = numel(t);
fprintf('Average sample time Ts = %.4f s\n', Ts);

%% --- Model parameters (tune to match your sensor ringing) ---
f_ring_hz = 0.5;           % approximate ringing frequency [Hz] (adjust)
omega_n = 2*pi*f_ring_hz;
zeta = 0.05;

% Continuous-time A as in the sensor-driven-by-true-value model:
% states x = [s; x1; x2; b]
A = [ 0            0               0           0;
      0            0               1           0;
    omega_n^2  -omega_n^2   -2*zeta*omega_n   0;
      0            0               0           0 ];

% Discrete dynamics (linear) used as f(x): x_{k+1} = Ad * x_k + process_noise
Ad = expm(A * Ts);

% measurement function: z = x1 + b (+ v)
H = [0 1 0 1];

%% --- UKF parameters ---
L = 4;                      % state dimension
alpha = 1e-3;               % spread of sigma points (small recommended)
beta = 2;                   % optimal for Gaussian
kappa = 0;                  % secondary scaling
lambda = alpha^2*(L+kappa) - L;
c = L + lambda;             % scaling factor

% weights
Wm = [lambda/c, repmat(1/(2*c),1,2*L)];   % mean weights
Wc = Wm;
Wc(1) = Wc(1) + (1 - alpha^2 + beta);     % covariance weight adjustment

%% --- Noise / initial covariances (tune) ---
Q = diag([1e-1, 1.5e-1, 1e-2, 1e-10]);   % process noise covariance
R = var(z_meas(1:min(50,n)))*2;         % measurement noise variance (scalar)

% initial state & covariance
x_hat = zeros(L, n);
x_hat(:,1) = [ z_meas(1); z_meas(1); 0; 0 ];   % initial guess
P = diag([1, 1, 1, 0.1]);

%% --- Helper: sigma points function ---
sigma_points = @(x,P) ( ...
    [ x, repmat(x,1,L) + chol((c)*P,'lower'), repmat(x,1,L) - chol((c)*P,'lower') ] ...
);

%% --- UKF main loop ---
for k = 2:n
    % --- 1) Generate sigma points from previous estimate ---
    X = sigma_points(x_hat(:,k-1), P);    % size L x (2L+1)
    
    % --- 2) Propagate sigma points through dynamics f ---
    % For our linear discrete-time model: f(x) = Ad * x
    X_pred = Ad * X;                      % each column propagated
    % Predicted mean
    x_pred = X_pred * Wm';                % L x 1
    % Predicted covariance
    P_pred = zeros(L);
    for i = 1:(2*L+1)
        dx = X_pred(:,i) - x_pred;
        P_pred = P_pred + Wc(i) * (dx * dx');
    end
    P_pred = P_pred + Q;
    
    % --- 3) Predict measurements from sigma points ---
    Z_pred_pts = zeros(1, 2*L+1);
    for i = 1:(2*L+1)
        xi = X_pred(:,i);
        % measurement function h(x) = x1 + b
        Z_pred_pts(i) = xi(2) + xi(4);
    end
    z_pred = Z_pred_pts * Wm';            % scalar predicted measurement
    % measurement covariance and cross-covariance
    Pzz = 0;
    Pxz = zeros(L,1);
    for i = 1:(2*L+1)
        dz = Z_pred_pts(i) - z_pred;
        dx = X_pred(:,i) - x_pred;
        Pzz = Pzz + Wc(i) * (dz * dz');
        Pxz = Pxz + Wc(i) * (dx * dz');
    end
    Pzz = Pzz + R;
    
    % --- 4) Kalman gain and update ---
    K = Pxz / Pzz;                        % L x 1
    y = z_meas(k) - z_pred;               % innovation
    x_upd = x_pred + K * y;
    P_upd = P_pred - K * Pzz * K';
    
    % store
    x_hat(:,k) = x_upd;
    P = P_upd;
end

%% --- Plot measured vs UKF-estimated true value s on same plot ---
figure('Position',[100 100 900 450]);
plot(t, z_meas, 'k.', 'DisplayName', 'Measured angle (sensor)');
hold on;
plot(t, x_hat(1,:), 'r-', 'LineWidth', 1.6, 'DisplayName', 'UKF estimated true angle (s)');
plot(t, x_hat(2,:) + x_hat(4,:), 'b--', 'LineWidth', 1.2, 'DisplayName', 'UKF predicted sensor output (x1+b)');
xlabel('Time [s]'); ylabel('Angle [deg]');
legend('Location','best'); grid on;
title('UKF: measured vs estimated true value and predicted sensor output');

%% --- Optional: show bias and sensor internal states ---
figure('Position',[120 120 900 600]);
subplot(3,1,1);
plot(t, x_hat(2,:), 'b'); hold on;
plot(t, x_hat(1,:), 'r--'); ylabel('x1 / s'); legend('x1 (sensor)', 's (true)');
grid on; title('States: sensor pos (x1) and true value (s)');

subplot(3,1,2);
plot(t, x_hat(3,:), 'm'); ylabel('x2 (sensor vel)'); grid on;

subplot(3,1,3);
plot(t, x_hat(4,:), 'g'); ylabel('bias b [deg]'); xlabel('Time [s]'); grid on;

fprintf('Final estimates: s = %.5f deg, bias = %.5f deg\n', x_hat(1,end), x_hat(4,end));
