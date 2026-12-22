clc; clear; close all;

%% 1. SETTINGS
shape = 'circle';             % 'line', 'circle' or 'infinity'
T = 8;                          % drawing time [s]: bigger = slower motors
N = 100;                         % number of points

% link lengths [cm]
l1 = 10;
l2 = 7.5;

% joint limits [rad]
q1_min = deg2rad(0);    q1_max = deg2rad(180);
q2_min = deg2rad(15);   q2_max = deg2rad(150);

%% 2. SMOOTH TIMING: s goes from 0 to 1, starting and ending at rest
t     = linspace(0, T, N);
s     = 3*(t/T).^2 - 2*(t/T).^3;
s_dot = 6*t/T^2 - 6*t.^2/T^3;   

phi     = 2*pi*s;              
phi_dot = 2*pi*s_dot;

%% 3. PATH: pen position (X, Y) and pen velocity (VX, VY)
switch shape
    case 'line'
        x1 = -7;  y1 = 10;      % start point
        x2 =  7;  y2 = 13;      % end point
        X  = x1 + s*(x2 - x1);
        Y  = y1 + s*(y2 - y1);
        VX = s_dot*(x2 - x1);
        VY = s_dot*(y2 - y1);

    case 'circle'
        x_center = 0;  y_center = 12;  radius = 3;
        X  = x_center + radius*cos(phi);
        Y  = y_center + radius*sin(phi);
        VX = -radius*sin(phi).*phi_dot;
        VY =  radius*cos(phi).*phi_dot;

    case 'infinity'
        x_center = 0;  y_center = 12;  a = 6;
        D  = 1 + sin(phi).^2;
        X  = x_center + a*cos(phi)./D;
        Y  = y_center + a*sin(phi).*cos(phi)./D;
        VX = -a*sin(phi).*(2 + cos(phi).^2)./D.^2 .* phi_dot;
        VY =  a*(1 - 3*sin(phi).^2)./D.^2 .* phi_dot;

    otherwise
        error('Unknown shape: %s', shape);
end

%% 4. FOR EVERY POINT: joint angles, then motor speeds
theta1 = zeros(1, N);
theta2 = zeros(1, N);
w      = zeros(2, N);           % row 1 = motor 1, row 2 = motor 2

for i = 1:N
    x  = X(i);    y  = Y(i);
    vx = VX(i);   vy = VY(i);

    % --- inverse kinematics: theta2 ---
    r_squared  = x^2 + y^2;
    cos_theta2 = (r_squared - l1^2 - l2^2)/(2*l1*l2);

    % check 1: can the links reach the point?
    if abs(cos_theta2) > 1
        error('Point %d (%.1f, %.1f) cannot be reached', i, x, y);
    end
    theta2(i) = atan2(sqrt(1 - cos_theta2^2), cos_theta2);

    % --- inverse kinematics: theta1 ---
    direction = atan2(y, x);
    forward   = l1 + l2*cos(theta2(i));
    sideways  = l2*sin(theta2(i));
    offset    = atan2(sideways, forward);
    theta1(i) = direction - offset;
    theta1(i) = atan2(sin(theta1(i)), cos(theta1(i)));   % keep in -180..180

    % check 2: do the joints allow it?
    if theta1(i) < q1_min || theta1(i) > q1_max || ...
       theta2(i) < q2_min || theta2(i) > q2_max
        error('Point %d (%.1f, %.1f) is outside the joint limits: theta1 = %.1f, theta2 = %.1f deg', ...
              i, x, y, rad2deg(theta1(i)), rad2deg(theta2(i)));
    end

    % --- Jacobian: each column = pen minus centre, turned by 90 degrees ---
    xe = l1*cos(theta1(i));     % elbow position
    ye = l1*sin(theta1(i));
    J = [ -y,  -(y - ye);
           x,    x - xe ];

    % --- motor speeds that give this pen velocity ---
    w(:,i) = J \ [vx; vy];
end

fprintf('%s: start pose = (%.1f, %.1f) deg\n', shape, rad2deg(theta1(1)), rad2deg(theta2(1)));
fprintf('top motor speeds = (%.2f, %.2f) rad/s\n', max(abs(w(1,:))), max(abs(w(2,:))));

%% 5. PLOTS
figure
plot(t, rad2deg(theta1), t, rad2deg(theta2)); grid on
legend('\theta_1', '\theta_2')
xlabel('t [s]'); ylabel('joint angle [deg]'); title(shape)

figure
plot(t, w(1,:), t, w(2,:)); grid on
legend('\omega_1', '\omega_2')
xlabel('t [s]'); ylabel('motor speed [rad/s]'); title(shape)

%% 6. ANIMATION with the Peter Corke toolbox (run startup_rvc first)
L(1) = Link('revolute', 'd', 0, 'a', l1, 'alpha', 0);
L(2) = Link('revolute', 'd', 0, 'a', l2, 'alpha', 0);
robot = SerialLink(L, 'name', 'RR');
q = [theta1' theta2'];          % one row per moment, one column per joint

figure
theme(gcf, 'light')             % needs MATLAB R2025a or newer
robot.plot(q, 'workspace', [-20 20 -20 20 -5 5], 'view', [0 90], ...
    'tile1color', [0.93 0.93 0.93], ...
    'tile2color', [1 1 1], ...
    'linkcolor',  [0.2 0.4 0.8], ...
    'toolcolor',  [0.9 0.5 0.1], ...
    'jointcolor', [0.3 0.3 0.3], ...
    'trail', {'r', 'LineWidth', 2}, ...
    'delay', T/N, ...
    'nowrist', 'noname')
