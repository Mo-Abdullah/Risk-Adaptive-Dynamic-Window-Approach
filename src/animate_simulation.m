function [state_new, path_new, hit, reached] = animate_simulation( ...
    state, u, goal, obstacles, path, dt, obs_R, robotR, world, T_pred)
    % Integrate one simulated control step and draw the updated scene.
    x  = state(1);
    y  = state(2);
    th = state(3);
    v  = u(1);
    w  = u(2);
    % Apply the unicycle model.
    x  = x  + v * cos(th) * dt;
    y  = y  + v * sin(th) * dt;
    th = th + w * dt;
    th = wrapToPi(th);
    state_new = [x; y; th; v; w];
    % Append the new position to the path.
    path_new = [path; x, y];
    % Check collision against the current obstacle set.
    dx = obstacles(:,1) - x;
    dy = obstacles(:,2) - y;
    d  = sqrt(dx.^2 + dy.^2);
    hit = any(d <= (robotR + obs_R));
    % Check if the robot reached the goal.
    d_goal = sqrt((goal(1) - x)^2 + (goal(2) - y)^2);
    reached = d_goal < 0.25;
    % Draw the map, path, goal, robot, and predicted trajectory.
    figure(1); clf; hold on; axis equal; axis(world); xticks(0:0.5:5); yticks(0:0.5:5);
    plot(obstacles(:,1), obstacles(:,2), 'ko', 'MarkerSize', 1.5, 'MarkerFaceColor', 'k', ...
       'LineWidth', 1.2);
    plot(path_new(:,1), path_new(:,2), 'b-', 'LineWidth', 1.5);
    plot(goal(1), goal(2), 'go', 'MarkerSize', 10, 'LineWidth', 1.5);

    robotRadius = 0.10;
    Draw_robot(x, y, th, robotRadius);
    % Draw the predicted trajectory for the current control.
    if any(u ~= 0)
        nSteps = max(1, round(T_pred / dt));
        x_tmp  = state(1); y_tmp  = state(2); th_tmp = state(3);
        v_draw = u(1); w_draw = u(2);
        traj_x = zeros(nSteps,1);
        traj_y = zeros(nSteps,1);

        for k = 1:nSteps
            x_tmp  = x_tmp  + v_draw * cos(th_tmp) * dt;
            y_tmp  = y_tmp  + v_draw * sin(th_tmp) * dt;
            th_tmp = th_tmp + w_draw * dt;
            traj_x(k) = x_tmp;
            traj_y(k) = y_tmp;
        end
        plot(traj_x, traj_y, 'g-', 'LineWidth', 1.5);
    end
    xlabel('X Coordinate [m]');
    ylabel('Y Coordinate [m]');
    title('DWA - Perception-Adaptive Weights');
    drawnow;
end

function Draw_robot(x, y, th, r)
    % Draw a circular robot with a heading line.
    ang = linspace(0, 2*pi, 30);
    xc  = x + r*cos(ang);
    yc  = y + r*sin(ang);
    plot(xc, yc, 'r-', 'LineWidth', 1.5);
    hx = x + r*cos(th);
    hy = y + r*sin(th);
    plot([x hx], [y hy], 'r-', 'LineWidth', 1.5);
end

function ang = wrapToPi(ang)
    % Wrap angles to the range (-pi, pi].
    ang = mod(ang + pi, 2*pi) - pi;
end



