function drawing_arm_gui
% ---------- arm data ----------
arm.l1    = 10;
arm.l2    = 7.5;
arm.q_min = deg2rad([0; 15]);
arm.q_max = deg2rad([180; 150]);
arm.area  = arm.l1*arm.l2*(arm.q_max(1) - arm.q_min(1)) ...
            *(cos(arm.q_min(2)) - cos(arm.q_max(2)));

% ---------- window ----------
fig  = uifigure('Name', 'Two-Link Drawing Manipulator', ...
                'Position', [100 100 1000 600]);
main = uigridlayout(fig, [1 2]);
main.ColumnWidth = {260, '1x'};

left = uigridlayout(main, [9 1]);      % column for the controls
left.RowHeight = {'fit','fit','fit','fit','fit','fit','fit','fit','1x'};

ax = uiaxes(main);                     % the plot
axis(ax, 'equal'); grid(ax, 'on');
xlabel(ax, 'x [cm]'); ylabel(ax, 'y [cm]');
title(ax, 'Working area');

% ---------- arm info ----------
uilabel(left, 'Text', 'Arm', 'FontWeight', 'bold');
uilabel(left, 'Text', { ...
    sprintf('l1 = %.1f cm,  l2 = %.1f cm', arm.l1, arm.l2), ...
    sprintf('θ1: %.0f° to %.0f°', rad2deg(arm.q_min(1)), rad2deg(arm.q_max(1))), ...
    sprintf('θ2: %.0f° to %.0f°', rad2deg(arm.q_min(2)), rad2deg(arm.q_max(2))), ...
    sprintf('Working area = %.1f cm²', arm.area)});

% ---------- controls ----------
uilabel(left, 'Text', 'Trajectory', 'FontWeight', 'bold');
shapeBox = uidropdown(left, 'Items', {'Line', 'Circle', 'Infinity'});
timeBox  = uieditfield(left, 'numeric', 'Value', 8, 'Limits', [1 60], ...
                       'ValueDisplayFormat', 'T = %.1f s');
pickBtn  = uibutton(left, 'Text', 'Pick points');
runBtn   = uibutton(left, 'Text', 'Run', 'Enable', 'off');
status   = uilabel(left, 'Text', 'Choose a trajectory, then pick points.', ...
                   'WordWrap', 'on');

% ---------- working area on the plot ----------
[xb, yb] = workspace_border(arm);
hold(ax, 'on');
fill(ax, xb, yb, [0.75 0.80 0.90], 'EdgeColor', [0.4 0.5 0.7], ...
     'FaceAlpha', 0.5, 'HitTest', 'off');
plot(ax, 0, 0, 'ko', 'MarkerFaceColor', 'k', 'HitTest', 'off');   % base
xlim(ax, [-20 20]);  ylim(ax, [-10 20]);

% ---------- picking points ----------
pts     = zeros(0, 2);      % clicked points, one row each [x y]
marks   = gobjects(0);      % their markers on the plot
picking = false;            % are we waiting for clicks?

disableDefaultInteractivity(ax);        % stop drag/zoom from taking the clicks
ax.ButtonDownFcn         = @onClick;    % click on the plot
pickBtn.ButtonPushedFcn  = @onPick;     % "Pick points" button
shapeBox.ValueChangedFcn = @onPick;     % changing the shape starts over
runBtn.ButtonPushedFcn   = @onRun;      % "Run" button

dt    = 0.01;               % time step [s], same as the ESP32
drawn = gobjects(0);        % arm, trail and path from the last run

    function onPick(~, ~)
        pts = zeros(0, 2);
        delete(marks);  marks = gobjects(0);
        delete(drawn);  drawn = gobjects(0);
        picking = true;
        runBtn.Enable = 'off';
        status.Text = first_prompt(shapeBox.Value);
    end

    function onClick(~, ~)
        if ~picking, return; end
        p = ax.CurrentPoint(1, 1:2);            % where you clicked [x y]
        if ~inpolygon(p(1), p(2), xb, yb)
            status.Text = 'That point is outside the working area. Click again.';
            return
        end
        pts(end+1, :) = p;
        marks(end+1)  = plot(ax, p(1), p(2), 'r+', 'MarkerSize', 12, ...
                             'LineWidth', 2, 'HitTest', 'off');
        if size(pts, 1) == 1
            status.Text = second_prompt(shapeBox.Value);
        else
            picking = false;
            runBtn.Enable = 'on';
            status.Text = 'Points picked. Press Run.';
        end
    end

    function onRun(~, ~)
        set_busy(true);
        delete(drawn);  drawn = gobjects(0);

        % 1. path from the two clicked points
        [t, X, Y, VX, VY] = make_path(shapeBox.Value, pts, timeBox.Value, dt);
        N = numel(t);

        % 2. joint angles (IKPM) and joint speeds (IKVM) for every point
        theta = zeros(2, N);
        w     = zeros(2, N);
        for i = 1:N
            [q_i, ok, msg] = ikpm(X(i), Y(i), arm.l1, arm.l2, arm.q_min, arm.q_max);
            if ~ok
                drawn(end+1) = plot(ax, X, Y, 'r--', 'LineWidth', 1.5, 'HitTest', 'off');
                status.Text = sprintf(['Point (%.1f, %.1f) on the path %s. ' ...
                                       'Pick other points.'], X(i), Y(i), msg);
                set_busy(false);
                runBtn.Enable = 'off';
                return
            end
            theta(:,i) = q_i;
            w(:,i)     = jacobian_rr(q_i, arm.l1, arm.l2) \ [VX(i); VY(i)];
        end

        % 3. animation at real speed
        [xp, yp] = dkpm(theta, arm.l1, arm.l2);           % pen, from the angles
        xe = arm.l1*cos(theta(1,:));  ye = arm.l1*sin(theta(1,:));   % elbow
        trail   = plot(ax, NaN, NaN, 'r', 'LineWidth', 2, 'HitTest', 'off');
        armLine = plot(ax, NaN, NaN, '-o', 'Color', [0.95 0.6 0.2], 'LineWidth', 4, ...
                       'MarkerFaceColor', 'w', 'HitTest', 'off');
        drawn = [trail, armLine];

        frames = unique([1:max(1, round(N/150)):N, N]);   % about 150 frames
        tic
        for i = frames
            if ~isvalid(fig), return; end                % window closed
            armLine.XData = [0, xe(i), xp(i)];
            armLine.YData = [0, ye(i), yp(i)];
            trail.XData = xp(1:i);
            trail.YData = yp(1:i);
            status.Text = sprintf('t = %.1f s', t(i));
            drawnow
            pause(max(0, t(i) - toc))                     % wait for real time
        end
        status.Text = sprintf(['Done. Start pose (%.0f°, %.0f°). ' ...
                               'Peak joint speeds %.2f and %.2f rad/s.'], ...
                              rad2deg(theta(1,1)), rad2deg(theta(2,1)), ...
                              max(abs(w(1,:))), max(abs(w(2,:))));
        set_busy(false);
    end

    function set_busy(busy)
        if busy, state = 'off'; else, state = 'on'; end
        pickBtn.Enable  = state;
        runBtn.Enable   = state;
        shapeBox.Enable = state;
        timeBox.Enable  = state;
    end
end

function [xb, yb] = workspace_border(arm)
% Border of the working area: walk around the 4 sides of the joint limits
    n   = 200;
    q1  = linspace(arm.q_min(1), arm.q_max(1), n);
    q2  = linspace(arm.q_min(2), arm.q_max(2), n);
    one = ones(1, n);
    b1 = [q1,                 arm.q_max(1)*one,  fliplr(q1),        arm.q_min(1)*one];
    b2 = [arm.q_min(2)*one,   q2,                arm.q_max(2)*one,  fliplr(q2)];
    xb = arm.l1*cos(b1) + arm.l2*cos(b1 + b2);
    yb = arm.l1*sin(b1) + arm.l2*sin(b1 + b2);
end

function txt = first_prompt(shape)
    if strcmp(shape, 'Line'), txt = 'Click the start point.';
    else,                     txt = 'Click the centre.';
    end
end

function txt = second_prompt(shape)
    switch shape
        case 'Line',     txt = 'Click the end point.';
        case 'Circle',   txt = 'Click a point on the circle (sets the radius).';
        case 'Infinity', txt = 'Click the tip of one loop (sets the size).';
    end
end
