% Risk-Adaptive Dynamic Window Approach simulation.
% Runs a 2D differential-drive robot with 360 degree LiDAR perception.
% The DWA objective weights are adapted online from local risk signals.
clear; close all; clc; clf;

% Set the default plotting style.
font_name   = 'Helvetica';
font_size   = 10;
font_weight = 'bold';
set(0,'DefaultAxesFontName',font_name);
set(0,'DefaultAxesFontSize',font_size);
set(0,'DefaultAxesFontWeight',font_weight);
set(0,'DefaultTextFontName',font_name);
set(0,'DefaultTextFontSize',font_size);
set(0,'DefaultTextFontWeight',font_weight);
set(0, 'DefaultAxesXGrid', 'on', 'DefaultAxesYGrid', 'on');

% Initialize scenario, parameters, and state.
[dt, kin, T_pred, D_max, a_brake, robotR, obs_R, maxSteps, ...
 wts, lidar, world, obstacles, state, goal] = initialize_simulation_scenario(7);

% Allocate trajectory, velocity, and adaptive-weight logs.
path  = state(1:2)';            
v_log = zeros(maxSteps,1);      
w_log = zeros(maxSteps,1);          

alpha_log = zeros(maxSteps,1);
beta_log  = zeros(maxSteps,1);
gamma_log = zeros(maxSteps,1);

% Track terminal events and the desired critical time-to-collision.
reached = false;
hit     = false;
R_star = 0.5;

% Run the planner-control loop.
for k = 1:maxSteps
    
    t = (k-1)*dt;

    % Update the moving obstacle and combine it with the static map.
    moving_obstacle = Moving_Obstacle(t);

    obstacles_k = [obstacles; moving_obstacle];

    % Plan against both static and moving obstacles.
    [u, bestMetrics] = DWA_Core(state, goal,...
                        obstacles_k, obs_R, robotR, ...
                        dt, kin, T_pred, D_max, a_brake, ...
                         wts, lidar);

    % Simulate the selected control and redraw the scene.
    [state, path, hit, reached] = animate_simulation(...
                                    state, u, goal, obstacles_k, ...
                                    path, dt, obs_R, ...
                                    robotR, world, T_pred);

    % Log executed velocities.
    v_log(k) = state(4);
    w_log(k) = state(5);

    % Update DWA weights from the current LiDAR risk signals.
    if ~(hit || reached)
        HeadingN   = bestMetrics(1);
        [beam_ranges, ~] = Perceive_beams(state, obstacles_k, lidar);  
        wts = PA_DWA(HeadingN, beam_ranges, D_max, R_star, dt);
    end

    % Store adaptive weights.
    alpha_log(k) = wts(1);
    beta_log(k)  = wts(2);
    gamma_log(k) = wts(3);

    if hit || reached
        break;
    end
end

% Trim logs to the executed trajectory.
steps_used = k;
v_log     = v_log(1:steps_used);
w_log     = w_log(1:steps_used);
alpha_log = alpha_log(1:steps_used);
beta_log  = beta_log(1:steps_used);
gamma_log = gamma_log(1:steps_used);

% Plot final results.
Plot_Velocities(v_log, w_log, dt);
Print_Navigation_Stats(path, v_log, dt);
Plot_Adaptive_Weights(alpha_log, beta_log, gamma_log, dt);
Final_Map_Legend(world, obstacles, moving_obstacle, path, state, goal);

function [beam_ranges, minBeamClear] = Perceive_beams(state, obstacles, lidar)
    % Model a 360 degree LiDAR scan and return the minimum beam range.
    x   = state(1);
    y   = state(2);
    th  = state(3);

    N_beams   = lidar(2);
    range_max = lidar(3);
   
    beam_ranges = range_max * ones(1, N_beams);
    dx = obstacles(:,1) - x;
    dy = obstacles(:,2) - y;
    d  = sqrt(dx.^2 + dy.^2);

    valid = d > 0 & d <= range_max;
    dx = dx(valid);
    dy = dy(valid);
    d  = d(valid);

    ang = atan2(dy, dx) - th;
    ang = wrapToPi(ang);

    for i = 1:length(d)
        a = ang(i);
        idx = round((a + pi) / (2*pi) * (N_beams - 1)) + 1;
        if idx < 1
            idx = 1;
        elseif idx > N_beams
            idx = N_beams;
        end
        if d(i) < beam_ranges(idx)
            beam_ranges(idx) = d(i);
        end
    end

    minBeamClear = min(beam_ranges);
end

function [u_best, bestMetrics] = DWA_Core(state, goal, obstacles, ...
                                         obs_R, robotR, ...
                                         dt, kin, T_pred, ...
                                         D_max, a_brake, ...
                                         wts, lidar)

    % Unpack
    x = state(1); y = state(2); th = state(3); v0 = state(4); w0 = state(5);
    v_max = kin(1); w_max = kin(2); a_v = kin(3); a_w = kin(4); dv = kin(5); dw = kin(6);
    a = wts(1); b = wts(2); g = wts(3);

    % Beam-based clearance proxy (kept as-is)
    [~, minBeamClear_rawRange] = Perceive_beams(state, obstacles, lidar);
    minBeamClear_raw = minBeamClear_rawRange - (robotR + obs_R);

    % Dynamic window + samples
    v_set = max(0, v0 - a_v*dt) : dv : min(v_max, v0 + a_v*dt);
    w_set = max(-w_max, w0 - a_w*dt) : dw : min(w_max, w0 + a_w*dt);

    goal_ang = atan2(goal(2) - y, goal(1) - x);
    nSteps   = max(1, round(T_pred/dt));
    Rsum     = robotR + obs_R;

    % Best trackers
    bestG = -inf; u_best = [0;0];
    bestHeadingN = 0; bestDistN = 0; bestVelN = 0; bestMinClearArc = 0;

    for v_c = v_set
        for w_c = w_set

            % Predict + minimum clearance along arc
            xt = x; yt = y; tht = th; minClearArc = inf;
            for k = 1:nSteps
                xt  = xt  + v_c*cos(tht)*dt;
                yt  = yt  + v_c*sin(tht)*dt;
                tht = tht + w_c*dt;

                if ~isempty(obstacles)
                    d = hypot(obstacles(:,1) - xt, obstacles(:,2) - yt) - Rsum;
                    minClearArc = min(minClearArc, min(d));
                end
            end

            % Preserve your exact behavior: if inf/NaN -> 0 (=> rejected)
            if ~isfinite(minClearArc), minClearArc = 0; end

            % Admissibility
            if minClearArc <= 0, continue; end
            if (v_c^2)/(2*a_brake) > minClearArc, continue; end

            % Objective (normalized)
            heading_err = abs(wrapToPi(goal_ang - tht));
            HeadingN = 1 - heading_err/pi;
            DistN = min(minClearArc, D_max)/D_max;
            VelN     = v_c/v_max;

            G = a*HeadingN + b*DistN + g*VelN;

            if G > bestG
                bestG = G; u_best = [v_c; w_c];
                bestHeadingN = HeadingN; bestDistN = DistN; bestVelN = VelN;
                bestMinClearArc = minClearArc;
            end
        end
    end
    bestMetrics = [bestHeadingN, bestDistN, bestVelN, bestG, bestMinClearArc, minBeamClear_raw.'];
end

function wts = PA_DWA(HeadingN, beam_ranges, D_max, R_star, dt)
    e = 1e-9;
    
    r = double(beam_ranges(:))';
    N = numel(r);
    r(r<0) = 0;
    r(r>D_max) = D_max;
    
    mid = round((N+1)/2);
    h = max(1, round(N/36));
    idxF = (mid-h):(mid+h);
    idxF(idxF<1) = [];
    idxF(idxF>N) = [];
    
    q = max(1, round(N/4));
    idxR = 1:q;
    idxL = (N-q+1):N;
    
    dF = prctile(r(idxF),10);
    
    l10 = prctile(r(idxL),10);
    r10 = prctile(r(idxR),10);
    l50 = prctile(r(idxL),50);
    r50 = prctile(r(idxR),50);
    
    f = dF / max(D_max,e);
    f = max(0, min(1, f));
    Rf = 1 - f;
    
    s = min(l10, r10) / max(D_max,e);
    s = max(0, min(1, s));
    Rs = 1 - s;
    
    A = (l50 - r50) / (l50 + r50 + e);
    A = abs(max(-1, min(1, A)));
    
    persistent dF_prev
    if isempty(dF_prev), dF_prev = dF; end
    v_rel = (dF_prev - dF) / max(dt,e);
    dF_prev = dF;
    v_rel = max(v_rel, 0);
    
    TTC = dF / (v_rel + e);
    TTCcrit = max(R_star, e);
    Rttc = 1 - TTC / TTCcrit;
    Rttc = max(0, min(1, Rttc));
    
    Hn = min(max(HeadingN,0),1);
    eh = 1 - Hn;
    
    S_speed = 1 - Rttc;
    S_clear = ((Rf + Rttc) + (Rs * A));
    S_head  = eh * (1 - Rttc);
    
    S = [S_head S_clear S_speed];
    S(S<0) = 0;
    w_new = S / (sum(S) + e);
    
    persistent w_prev
    
    if isempty(w_prev), w_prev = w_new; end
    
    a = exp(-2*dt);
    wts = a*w_prev + (1-a)*w_new;
    
    w_prev = wts;

end

function Plot_Velocities(v_log, w_log, dt)
    % plots linear and angular velocity over time with legends
    n = length(v_log); t = (0:n-1)' * dt;
    figure(2); clf;
    subplot(2,1,1);
    plot(t, v_log, 'b-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('v [m/s]');
    grid on;
    legend('Linear velocity v','Location','best');
    ylim([0 0.3])
    title("Linear & Angular Velocities");
    subplot(2,1,2);
    plot(t, w_log, 'r-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('\omega [rad/s]');
    grid on;
    legend('Angular velocity \omega','Location','best');
end

function Final_Map_Legend(world, obstacles, moving_obstacle, path, state, goal)
    % Final static snapshot with legend, matching the live animation style
    % obstacles        : static obstacles (Nx2)
    % moving_obstacle  : moving obstacle at final time (Mx2)

    x  = state(1);
    y  = state(2);
    th = state(3);

    robotRadius = 0.105;   % same as in Animate_And_Update (keep as-is)

    figure(3);
    clf;
    hold on;
    axis equal;
    axis(world);
    xticks(0:0.5:5);
    yticks(0:0.5:5);

    % static obstacles (same style as live figure)
    h_obs = plot(obstacles(:,1), obstacles(:,2), ...
                 'ko', 'MarkerSize', 1.5, 'MarkerFaceColor', 'k', ...
                 'LineWidth', 1.2);

    % moving obstacle (final position)
    if nargin >= 3 && ~isempty(moving_obstacle)
        h_mobs = plot(moving_obstacle(:,1), moving_obstacle(:,2), ...
                      'ro', 'MarkerSize', 2.0, 'MarkerFaceColor', 'r', ...
                      'LineWidth', 1.2);
    else
        h_mobs = [];
    end

    % path (same style)
    h_path = plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5);

    % goal (same style)
    h_goal = plot(goal(1), goal(2), 'go', 'MarkerSize', 10, 'LineWidth', 1.5);

    % Draw the robot body and heading.
    ang = linspace(0, 2*pi, 30);
    xc  = x + robotRadius*cos(ang);
    yc  = y + robotRadius*sin(ang);
    h_robot = plot(xc, yc, 'r-', 'LineWidth', 1.5);

    hx = x + robotRadius*cos(th);
    hy = y + robotRadius*sin(th);
    plot([x hx], [y hy], 'r-', 'LineWidth', 2);

    xlabel('X Coordinate [m]');
    ylabel('Y Coordinate [m]');
    title('DWA - Risk-Adaptive Weights');
    grid on;

    % Show the plotted object labels.
    if ~isempty(h_mobs)
        legend([h_robot, h_path, h_goal, h_obs, h_mobs], ...
               {'Robot','Path','Goal','Static Obstacles','Moving Obstacle'}, ...
               'Location','best');
    else
        legend([h_robot, h_path, h_goal, h_obs], ...
               {'Robot','Path','Goal','Obstacles'}, ...
               'Location','best');
    end
end

function Plot_Adaptive_Weights(alpha_log, beta_log, gamma_log, dt)
    n = length(alpha_log);
    t = (0:n-1)' * dt;
    figure(4); clf;
    subplot(3,1,1);
    plot(t, alpha_log, 'b-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('\alpha');
    title('Adaptive DWA Weights'); ylim([0 1]);
    grid on;
    legend('Heading weight \alpha','Location','best');
    subplot(3,1,2);
    plot(t, beta_log, 'r-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('\beta');
    grid on; ylim([0 1]);
    legend('Clearance weight \beta','Location','best');
    subplot(3,1,3);
    plot(t, gamma_log, 'g-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('\gamma');
    grid on; ylim([0 1]);
    legend('Velocity weight \gamma','Location','best');
end

function Print_Navigation_Stats(path, v_log, dt)
    L = 0;
    for k = 2:size(path,1)
        dx = path(k,1) - path(k-1,1);
        dy = path(k,2) - path(k-1,2);
        L = L + sqrt(dx*dx + dy*dy);
    end
    n = length(v_log);
    if n > 1
        T = (n-1) * dt;
    else
        T = 0;
    end
    if T > 0
        v_avg = L / T;
    else
        v_avg = 0;
    end
    fprintf('Final navigation statistics\n');
    fprintf('Path Length      : %6.3f m\n', L);
    fprintf('Average Velocity : %6.3f m/s\n', v_avg);
    fprintf('Total Time       : %6.3f s\n', T);
end

function moving_obstacle = Moving_Obstacle(t)

    % parameters
    r = 0.15;                % radius
    n = 20;                   % number of points
    c0 = [2.5; 1.5];         % base center

    omega = 0.60;            % speed
    Ax = 0.0; Ay = 0.5;      % motion amplitude

    theta = linspace(0,2*pi,n);

    % circular motion
    cx = c0(1) + Ax*cos(omega*t);
    cy = c0(2) + Ay*sin(omega*t);

    x = cx + r*cos(theta);
    y = cy + r*sin(theta);

    moving_obstacle = [x(:), y(:)];
end

function ang = wrapToPi(ang)
    % wraps angles to (-pi, pi]
    ang = mod(ang + pi, 2*pi) - pi;
end



