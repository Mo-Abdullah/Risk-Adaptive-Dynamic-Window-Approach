% TurtleBot3 Burger Risk-Adaptive DWA experiment.
% Uses ROS 2 Humble topics for live LiDAR, odometry, and velocity commands.
% The DWA objective weights are adapted online from local LiDAR risk signals.
clear; close all; clc;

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
set(0,'DefaultAxesXGrid','on','DefaultAxesYGrid','on');

% Set the navigation goal.
goal = [4.5, 1.0];   % meters in the 5 m by 5 m experiment frame
% Define DWA and robot parameters. 
dt      = 0.1;
v_max   = 0.22;
w_max   = 2.84;
a_lin   = 0.20;
a_ang   = 10.0;
v_res   = 0.01;
w_res   = (1/180)*pi;
kin     = [v_max, w_max, a_lin, a_ang, v_res, w_res];
T_pred  = 1.0;
D_max   = 1.0;
a_brake = a_lin;
obs_R   = 0.10;
robotR  = 0.105;
maxSteps = 800;
alpha   = 0.33;
beta    = 0.33;
gamma   = 0.33;
wts     = [alpha, beta, gamma];
FOV_deg   = 360;    
N_beams   = 360;
range_max = 2.0;
lidar     = [FOV_deg, N_beams, range_max];
world = [0, 5, 0, 5];  

% Set the critical time-to-collision threshold.
R_star = 0.5;

% Initialize state and logs (state will be overwritten by odometry)
state  = [0.5; 0.5; 0; 0; 0];      % [x; y; theta; v; w] (experiment frame)

% Configure ROS 2 communication (node, /scan, /odom, /cmd_vel)
setenv('ROS_DOMAIN_ID','33');  

node = ros2node("/matlab_dwa_tb3");

% Create the LiDAR subscriber.
timeout_s = 10.0;
scanSub = ros2subscriber(node,"/scan","sensor_msgs/LaserScan", ...
    Reliability="besteffort", Durability="volatile", ...
    History="keeplast", Depth=25);

disp("Waiting for /scan...");
lastScan = receive(scanSub, timeout_s);

while isempty(lastScan)
    lastScan = receive(scanSub, timeout_s);
end

% LiDAR properties from first scan (for obstacle construction)
angle_min0 = double(lastScan.angle_min);
angle_inc0 = double(lastScan.angle_increment);
range_min0 = double(lastScan.range_min);
range_max0 = double(lastScan.range_max);


% Create odometry subscriber and velocity publisher.
subOdom = ros2subscriber(node,"/odom","nav_msgs/Odometry");
pubCmd  = ros2publisher(node,"/cmd_vel","geometry_msgs/Twist");
cmdMsg  = ros2message(pubCmd);

%  odometry origin
yawFromQuat = @(qx,qy,qz,qw) atan2( 2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz) );

odom = subOdom.LatestMessage;
while isempty(odom)
    odom = subOdom.LatestMessage;
    pause(0.05);
end

px0 = double(odom.pose.pose.position.x);
py0 = double(odom.pose.pose.position.y);
qx0 = double(odom.pose.pose.orientation.x);
qy0 = double(odom.pose.pose.orientation.y);
qz0 = double(odom.pose.pose.orientation.z);
qw0 = double(odom.pose.pose.orientation.w);
th0 = yawFromQuat(qx0,qy0,qz0,qw0);
c0  = cos(th0);
s0  = sin(th0);
x_offset = 0.5;
y_offset = 0.5;

fprintf('Experiment origin from /odom: x0 = %.3f m, y0 = %.3f m, th0 = %.3f rad (%.1f deg)\n', ...
        px0, py0, th0, rad2deg(th0));

% obstacles from LiDAR (will be updated each loop)
obstacles = zeros(0,2);
% Start the experiment timer.
t0 = tic;

% Run the DWA control loop.
reached = false;
hit     = false;
v_log = zeros(maxSteps,1);
w_log = zeros(maxSteps,1);
t_log = zeros(maxSteps,1);
path  = zeros(maxSteps,2);
map_points = zeros(maxSteps*200, 2);   
mp_idx = 0;   
fprintf('\nStarting DWA control loop...\n');

% Allocate adaptive-weight logs.
alpha_log = zeros(maxSteps,1);
beta_log  = zeros(maxSteps,1);
gamma_log = zeros(maxSteps,1);

for k = 1:maxSteps

    % Transform odometry into the experiment frame.
    odom = subOdom.LatestMessage;
    while isempty(odom)
        odom = subOdom.LatestMessage;
        pause(0.01);
    end

    px = double(odom.pose.pose.position.x);
    py = double(odom.pose.pose.position.y);
    qx = double(odom.pose.pose.orientation.x);
    qy = double(odom.pose.pose.orientation.y);
    qz = double(odom.pose.pose.orientation.z);
    qw = double(odom.pose.pose.orientation.w);
    yaw = yawFromQuat(qx,qy,qz,qw);

    dx = px - px0;
    dy = py - py0;
    x_local  = x_offset + (c0*dx + s0*dy);
    y_local  = y_offset + (-s0*dx + c0*dy);
    th_local = wrapToPi(yaw - th0);

    state(1:3) = [x_local; y_local; th_local];

    % Project LiDAR ranges into the experiment frame.
    lastScan = scanSub.LatestMessage;
    while isempty(lastScan)
        lastScan = scanSub.LatestMessage;
        pause(0.01);
    end

    rangesAll = double(lastScan.ranges(:));
    Ncurr     = numel(rangesAll);
    angles    = angle_min0 + (0:Ncurr-1)' * angle_inc0;

    r = rangesAll;
    r(~isfinite(r)) = range_max0;
    r = min(r, range_max0);

    valid = (r > range_min0) & (r < range_max0);
    r     = r(valid);
    ang   = angles(valid);

    xr = r .* cos(ang);
    yr = r .* sin(ang);

    ct = cos(th_local);
    st = sin(th_local);

    xw = x_local + ct.*xr - st.*yr;
    yw = y_local + st.*xr + ct.*yr;

    obstacles = [xw, yw];
    nObs = size(obstacles,1);
    map_points(mp_idx+1 : mp_idx+nObs, :) = obstacles;
    mp_idx = mp_idx + nObs;

    keep = obstacles(:,1) >= world(1) & obstacles(:,1) <= world(2) & ...
           obstacles(:,2) >= world(3) & obstacles(:,2) <= world(4);
    obstacles = obstacles(keep,:);

    % Run the DWA planner.
    [u, bestMetrics] = DWA_Core(state, goal, ...
                        obstacles, ...
                        obs_R, robotR, ...
                        dt, kin, T_pred, D_max, ...
                        a_brake, wts, lidar);
    
    % Print the selected control and score terms.
    Print_cost_summary(k, u, bestMetrics, wts);

    % Send the command to TurtleBot3 Burger.
    cmdMsg.linear.x  = u(1);
    cmdMsg.angular.z = u(2);
    send(pubCmd, cmdMsg);

    % Log commands, time, and path.
    v_log(k) = u(1);
    w_log(k) = u(2);
    t_log(k) = toc(t0);
    path(k, :)  = [x_local, y_local];

    % Update measured velocities and redraw the scene.
    state(4) = double(odom.twist.twist.linear.x);
    state(5) = double(odom.twist.twist.angular.z);

    [state, ~, hit, reached, ~] = animate_turtlebot3( ...
                                    state, u, goal, obstacles, ...
                                    path(1:k,:), map_points(1:mp_idx,:), ...
                                    dt, obs_R, robotR, world, T_pred);

    % Update DWA weights from current LiDAR risk signals.
    if ~(hit || reached)
        HeadingN   = bestMetrics(1);
        [~, beam_ranges, ~] = Perceive_beams(state, obstacles, lidar);  
        wts = PA_DWA(HeadingN, beam_ranges, D_max, R_star, dt);
    end

    % Log updated weights for plotting.
    alpha_log(k) = wts(1);
    beta_log(k)  = wts(2);
    gamma_log(k) = wts(3);
        
    if hit || reached
        break;
    end

    if k > 1
        dt_used = t_log(end) - t_log(end-1);
        if dt_used < dt
            pause(dt - dt_used);
        end
    end
end

v_log = v_log(1:k);
w_log = w_log(1:k);
t_log = t_log(1:k);
path  = path(1:k,:);
map_points = map_points(1:mp_idx, :);   % trim LiDAR map

% Stop the robot at the end.
cmdMsg.linear.x  = 0.0;
cmdMsg.angular.z = 0.0;
send(pubCmd, cmdMsg);

% Trim logs to the executed trajectory.
v_log = v_log(1:k);
w_log = w_log(1:k);
t_log = t_log(1:k);
path  = path(1:k, :);

steps_used = k;  % or length(v_log)


if reached
    fprintf('\nGoal reached in %d steps.\n', steps_used);
elseif hit
    fprintf('\nCollision detected after %d steps.\n', steps_used);
else
    fprintf('\nMaximum steps reached without goal.\n');
end

Final_Map_Legend(world, obstacles, path, state, goal);

Plot_Velocities(v_log, w_log, dt);

alpha_log = alpha_log(1:k);
beta_log  = beta_log(1:k);
gamma_log = gamma_log(1:k);

Print_Navigation_Stats(path, v_log, t_log);
Plot_Adaptive_Weights(alpha_log, beta_log, gamma_log, dt);
 
function [beam_angles, beam_ranges, minBeamClear] = Perceive_beams(state, obstacles, lidar)

    x  = state(1);
    y  = state(2);
    th = state(3);
    FOV_deg   = lidar(1);
    N_beams   = lidar(2);
    range_max = lidar(3);

    if N_beams < 1
        N_beams = 1;
    end

    FOV = FOV_deg * pi / 180;
    beam_angles = linspace(-pi, pi, N_beams)';
    beam_ranges = range_max * ones(N_beams,1);

    if isempty(obstacles)
        minBeamClear = range_max;
        return;
    end

    dx = obstacles(:,1) - x;
    dy = obstacles(:,2) - y;
    d  = sqrt(dx.^2 + dy.^2);

    % angle of each obstacle relative to robot heading
    a = atan2(dy, dx) - th;
    a = wrapToPi(a);

    % keep obstacles in FOV and range
    keep = (abs(a) <= FOV/2) & (d <= range_max);
    d    = d(keep);
    a    = a(keep);

    for i = 1:length(d)
        ai = a(i);
        di = d(i);

        idx = round((ai + pi) / (2*pi) * (N_beams - 1)) + 1;
        if idx < 1
            idx = 1;
        elseif idx > N_beams
            idx = N_beams;
        end

        if di < beam_ranges(idx)
            beam_ranges(idx) = di;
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
    [~, ~, minBeamClear_rawRange] = Perceive_beams(state, obstacles, lidar);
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
    S_clear = (Rf + Rttc) + (Rs * A);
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
    % velocity traces
    n = length(v_log);
    t = (0:n-1)' * dt;
    figure(2); clf;
    subplot(2,1,1);
    plot(t, v_log, 'b-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('v [m/s]');
    grid on;
    legend('Linear velocity v','Location','best');
    ylim([0 0.3]);
    title("Linear & Angular Velocities ");
    subplot(2,1,2);
    plot(t, w_log, 'r-', 'LineWidth', 1.5);
    xlabel('time [s]');
    ylabel('\omega [rad/s]');
    grid on;
    legend('Angular velocity \omega','Location','best');
end

function Final_Map_Legend(world, obstacles, path, state, goal)
    % final static snapshot
    x  = state(1);
    y  = state(2);
    th = state(3);
    robotRadius = 0.105;
    figure(3); clf; hold on;
    axis equal;
    axis(world);
    xticks(0:0.5:5);
    yticks(0:0.5:5);
    % obstacles
    if ~isempty(obstacles)
        h_obs = plot(obstacles(:,1), obstacles(:,2), ...
            'ko', 'MarkerSize', 1.5, 'MarkerFaceColor', 'k', ...
            'LineWidth', 1.5);
    else
        h_obs = plot(nan, nan, 'ko');
    end
    % path
    if ~isempty(path)
        h_path = plot(path(:,1), path(:,2), 'b-', 'LineWidth', 1.5);
    else
        h_path = plot(nan, nan, 'b-');
    end
    % goal
    h_goal = plot(goal(1), goal(2), 'go', 'MarkerSize', 10, 'LineWidth', 1.5);
    % robot body
    ang = linspace(0, 2*pi, 30);
    xc  = x + robotRadius*cos(ang);
    yc  = y + robotRadius*sin(ang);
    h_robot = plot(xc, yc, 'r-', 'LineWidth', 1.5);
    hx = x + robotRadius*cos(th);
    hy = y + robotRadius*sin(th);
    plot([x hx], [y hy], 'r-', 'LineWidth', 2);
    xlabel('X Coordinate [m]');
    ylabel('Y Coordinate [m]');
    title('TurtleBot3B - Risk-Adaptive DWA');
    legend([h_robot, h_path, h_goal, h_obs], ...
           {'Robot','Path','Goal','Obstacles'}, ...
           'Location','best');
    grid on;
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

function Print_cost_summary(k, u, bestMetrics, wts)
    % compact line printout of chosen control and terms
    v = u(1); w = u(2);
    H  = bestMetrics(1);
    D  = bestMetrics(2);
    Vn = bestMetrics(3);
    G  = bestMetrics(4);
    arc  = bestMetrics(5);
    beam = bestMetrics(6);
    alpha = wts(1);
    beta  = wts(2);
    gamma = wts(3);

    if k == 1
        fprintf('\nDWA step summary (weights: alpha=%.2f, beta=%.2f, gamma=%.2f)\n', ...
                alpha, beta, gamma);
        fprintf('%-5s  %-18s  %-23s  %-7s  %-22s\n', ...
                'Step', 'v [m/s], w [rad/s]', 'H, D, V (norm terms)', 'G', ...
                'minArc, minBeam [m]');
    end

    fprintf('%-5d  v=%5.3f, w=%6.3f   H=%5.3f, D=%5.3f, V=%5.3f   %6.3f   arc=%5.3f, beam=%5.3f\n', ...
            k, v, w, H, D, Vn, G, arc, beam);
end

function Print_Navigation_Stats(path, ~, t_log)
    % Print basic navigation statistics: path length, average speed, total time.
    %
    % path  : [N x 2] positions (x,y) along the executed trajectory
    % v_log : [N x 1] log of linear velocity commands
    % dt    : control timestep [s]
    % Compute total path length.
    L = 0;
    for k = 2:size(path,1)
        dx = path(k,1) - path(k-1,1);
        dy = path(k,2) - path(k-1,2);
        L  = L + sqrt(dx*dx + dy*dy);
    end
    % Compute total elapsed time.
    if numel(t_log) > 1
        T = t_log(end) - t_log(1);
    else
        T = 0;
    end
    % Compute average velocity.
    if T > 0
        v_avg = L / T;
    else
        v_avg = 0;
    end
    % Print summary statistics.
    fprintf('Final navigation statistics\n');
    fprintf('Path Length      : %6.3f m\n',   L);
    fprintf('Average Velocity : %6.3f m/s\n', v_avg);
    fprintf('Total Time       : %6.3f s\n',   T);
end

function ang = wrapToPi(ang)
    % wrap to (-pi, pi)
    ang = mod(ang + pi, 2*pi) - pi;
end



