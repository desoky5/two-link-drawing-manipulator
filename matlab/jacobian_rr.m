function J = jacobian_rr(theta, l1, l2)
% JACOBIAN_RR  Jacobian of the two-link arm: pen velocity = J * joint speeds.
%   Column k = pen velocity when only joint k turns at 1 rad/s
%   (pen minus the joint's centre, turned by 90 degrees).
    [x, y] = dkpm(theta, l1, l2);                     % pen
    xe = l1*cos(theta(1));   ye = l1*sin(theta(1));   % elbow
    J = [ -y,  -(y - ye);
           x,    x - xe ];
end
