function [t, X, Y, VX, VY] = make_path(shape, P, T, dt)
% MAKE_PATH  Pen path with smooth (cubic) timing.
%   shape: 'line', 'circle' or 'infinity' (any case)
%   P = [x1 y1; x2 y2]:
%       line     -> start point, end point
%       circle   -> centre, a point on the circle (radius and start)
%       infinity -> centre, tip of one loop (size)
%   T: drawing time [s], dt: time step [s]
%   Returns time t and pen position X, Y [cm] and velocity VX, VY [cm/s].

    % smooth timing: s goes from 0 to 1, starting and ending at rest
    N     = round(T/dt) + 1;
    t     = linspace(0, T, N);
    s     = 3*(t/T).^2 - 2*(t/T).^3;
    s_dot = 6*t/T^2 - 6*t.^2/T^3;

    switch lower(shape)
        case 'line'
            X  = P(1,1) + s*(P(2,1) - P(1,1));
            Y  = P(1,2) + s*(P(2,2) - P(1,2));
            VX = s_dot*(P(2,1) - P(1,1));
            VY = s_dot*(P(2,2) - P(1,2));

        case 'circle'
            d       = P(2,:) - P(1,:);
            radius  = norm(d);
            phi0    = atan2(d(2), d(1));        % start at the second point
            phi     = phi0 + 2*pi*s;
            phi_dot = 2*pi*s_dot;
            X  = P(1,1) + radius*cos(phi);
            Y  = P(1,2) + radius*sin(phi);
            VX = -radius*sin(phi).*phi_dot;
            VY =  radius*cos(phi).*phi_dot;

        case 'infinity'
            a       = norm(P(2,:) - P(1,:));    % centre to loop tip
            phi     = 2*pi*s;
            phi_dot = 2*pi*s_dot;
            D  = 1 + sin(phi).^2;
            X  = P(1,1) + a*cos(phi)./D;
            Y  = P(1,2) + a*sin(phi).*cos(phi)./D;
            VX = -a*sin(phi).*(2 + cos(phi).^2)./D.^2 .* phi_dot;
            VY =  a*(1 - 3*sin(phi).^2)./D.^2 .* phi_dot;

        otherwise
            error('Unknown shape: %s', shape);
    end
end
