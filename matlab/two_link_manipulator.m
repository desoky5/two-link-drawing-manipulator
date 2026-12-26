clc; clear; close all;

%% 1. SETTINGS
shape = 'circle';               % 'line', 'circle' or 'infinity'
T  = 8;                         % drawing time [s]: bigger = slower motors
dt = 0.01;                      % time step [s] = ESP32 control period
N  = round(T/dt) + 1;           % number of points

% link lengths [cm]
l1 = 10;
l2 = 7.5;

% joint limits [rad]
q_min = deg2rad([0;  15]);      % [theta1; theta2]
q_max = deg2rad([180; 150]);

%% 2-3. PATH with smooth timing (see make_path.m)
% P = [x1 y1; x2 y2]: line start/end, or centre and size point
switch shape
    case 'line',     P = [-7 10; 7 13];
    case 'circle',   P = [ 0 12; 3 12];
    case 'infinity', P = [ 0 12; 6 12];
end
[t, X, Y, VX, VY] = make_path(shape, P, T, dt);

%% 4. FOR EVERY POINT: joint angles (IKPM), then joint speeds (IKVM)
theta = zeros(2, N);            % row 1 = theta1, row 2 = theta2
w     = zeros(2, N);            % row 1 = omega1, row 2 = omega2

for i = 1:N
    [q_i, ok, msg] = ikpm(X(i), Y(i), l1, l2, q_min, q_max);
    if ~ok
        error('Point %d (%.1f, %.1f) %s', i, X(i), Y(i), msg);
    end
    theta(:,i) = q_i;
    w(:,i)     = jacobian_rr(q_i, l1, l2) \ [VX(i); VY(i)];
end

fprintf('%s: start pose = (%.1f, %.1f) deg\n', shape, rad2deg(theta(1,1)), rad2deg(theta(2,1)));
fprintf('top joint speeds = (%.2f, %.2f) rad/s\n', max(abs(w(1,:))), max(abs(w(2,:))));

%% 5. DRIFT CHECK: add up the joint speeds, as the motors would
th_int = zeros(2, N);
th_int(:,1) = theta(:,1);                       % start from the IKPM pose
for i = 1:N-1
    th_int(:,i+1) = th_int(:,i) + w(:,i)*dt;    % Euler integration
end
[x_int, y_int] = dkpm(th_int, l1, l2);
drift = 10*sqrt((x_int - X).^2 + (y_int - Y).^2);   % [mm]
fprintf('largest drift = %.2f mm\n', max(drift));

%% 6. PLOTS
figure('Name', shape)
subplot(2,2,1)
plot(X, Y, 'b', x_int, y_int, 'r--'); axis equal; grid on
legend('desired', 'integrated speeds'); xlabel('x [cm]'); ylabel('y [cm]'); title('Pen path')

subplot(2,2,2)
plot(t, rad2deg(theta(1,:)), t, rad2deg(theta(2,:))); grid on
legend('\theta_1', '\theta_2'); xlabel('t [s]'); ylabel('deg'); title('Joint angles (IKPM)')

subplot(2,2,3)
plot(t, w(1,:), t, w(2,:)); grid on
legend('\omega_1', '\omega_2'); xlabel('t [s]'); ylabel('rad/s'); title('Joint speeds (IKVM)')

subplot(2,2,4)
plot(t, drift); grid on
xlabel('t [s]'); ylabel('mm'); title('Drift')

%% 6b. EXPORT the joint trajectory (for LabVIEW and the ESP32)
traj = [t' theta' w'];                         % columns: t, theta1, theta2, omega1, omega2
here = fileparts(mfilename('fullpath'));       % folder this script is saved in
writematrix(traj, fullfile(here, 'data', ['trajectory_' shape '.csv']));
fprintf('saved trajectory_%s.csv\n', shape);

%% 7. ANIMATION with the Peter Corke toolbox (run startup_rvc first)
L(1) = Link('revolute', 'd', 0, 'a', l1, 'alpha', 0);
L(2) = Link('revolute', 'd', 0, 'a', l2, 'alpha', 0);
robot = SerialLink(L, 'name', 'RR');

step = max(1, round(N/100));    % show about 100 frames
q = theta(:, 1:step:end)';      % one row per frame, one column per joint

figure
theme(gcf, 'light')             % needs MATLAB R2025a or newer
robot.plot(q, 'workspace', [-20 20 -20 20 -5 5], 'view', [0 90], ...
    'tile1color', [0.93 0.93 0.93], ...
    'tile2color', [1 1 1], ...
    'linkcolor',  [0.2 0.4 0.8], ...
    'toolcolor',  [0.9 0.5 0.1], ...
    'jointcolor', [0.3 0.3 0.3], ...
    'trail', {'r', 'LineWidth', 2}, ...
    'delay', step*dt, ...
    'nowrist', 'noname')

% Functions used: make_path.m, ikpm.m, dkpm.m, jacobian_rr.m (same folder)