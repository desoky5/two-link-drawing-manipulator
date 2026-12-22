clc; clear; close all;
l1 = 10;  l2 = 7.5;
q1_min = deg2rad(0);    q1_max = deg2rad(180);
q2_min = deg2rad(15);   q2_max = deg2rad(150);

n   = 200;
q1  = linspace(q1_min, q1_max, n);
q2  = linspace(q2_min, q2_max, n);
one = ones(1, n);

% walk around the joint limits: sides 1, 2, 3, 4
b1 = [q1,          q1_max*one,  fliplr(q1),  q1_min*one];
b2 = [q2_min*one,  q2,          q2_max*one,  fliplr(q2)];

% direct kinematics: where the pen goes
xb = l1*cos(b1) + l2*cos(b1 + b2);
yb = l1*sin(b1) + l2*sin(b1 + b2);

% Green's theorem
dx = diff(xb);                      dy = diff(yb);
xm = (xb(1:end-1) + xb(2:end))/2;   ym = (yb(1:end-1) + yb(2:end))/2;
area_green = abs(0.5*sum(xm.*dy - ym.*dx));

% closed-form area
area_exact = l1*l2*(q1_max - q1_min)*(cos(q2_min) - cos(q2_max));
fprintf('Green: %.2f cm^2, exact: %.2f cm^2\n', area_green, area_exact);

figure
fill(xb, yb, [0.9 0.9 0.9]); axis equal; grid on
xlabel('x [cm]'); ylabel('y [cm]'); title('Working area')