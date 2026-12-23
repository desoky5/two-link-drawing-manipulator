function [x, y] = dkpm(theta, l1, l2)
% DKPM  Direct kinematics (position) of the two-link arm.
%   theta is 2 x N (row 1 = theta1, row 2 = theta2, in rad).
%   Returns the pen position as 1 x N lists x, y.
    x = l1*cos(theta(1,:)) + l2*cos(theta(1,:) + theta(2,:));
    y = l1*sin(theta(1,:)) + l2*sin(theta(1,:) + theta(2,:));
end
