function [q, ok, msg] = ikpm(x, y, l1, l2, q_min, q_max)
% IKPM  Inverse kinematics (position) of the two-link arm.
%   Tries both elbow solutions and returns the first one inside the
%   joint limits.  q = [theta1; theta2] in rad.
%   ok = false and msg = the reason if the point cannot be used.
    q = [NaN; NaN];  ok = false;
    cos_theta2 = (x^2 + y^2 - l1^2 - l2^2)/(2*l1*l2);
    if abs(cos_theta2) > 1
        msg = 'cannot be reached';  return
    end
    msg = 'is outside the joint limits';
    for elbow = [1 -1]                          % +1: theta2 > 0, -1: theta2 < 0
        theta2   = atan2(elbow*sqrt(1 - cos_theta2^2), cos_theta2);
        forward  = l1 + l2*cos(theta2);
        sideways = l2*sin(theta2);
        theta1   = atan2(y, x) - atan2(sideways, forward);
        theta1   = atan2(sin(theta1), cos(theta1));   % keep in -180..180
        cand = [theta1; theta2];
        if all(cand >= q_min) && all(cand <= q_max)
            q = cand;  ok = true;  msg = '';  return
        end
    end
end
