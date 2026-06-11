function [dt, kin, T_pred, D_max, a_brake, robotR, obs_R, maxSteps, ...
          wts, lidar, world, obstacles, state, goal] = initialize_simulation_scenario(map_id)
    % Build the simulation parameters and selected obstacle map.
    % map_id selects one of the predefined benchmark environments.
    dt      = 0.1;
    % Use TurtleBot3 Burger-like kinematic limits.
    v_max   = 0.22;      
    w_max   = 2.84;      
    a_lin   = 0.20;        
    a_ang   = 10.0;
    v_res   = 0.01;
    w_res   = (1/180)*pi;
    kin     = [v_max, w_max, a_lin, a_ang, v_res, w_res];
    % Set prediction horizon and safety distances.
    T_pred  = 1.0;
    D_max   = 1.0;
    a_brake = a_lin;
    robotR  = 0.105;
    obs_R   = 0.10;
    maxSteps = 800;
    % Set initial DWA weights: heading, clearance, velocity.
    alpha   = 0.10;
    beta    = 0.10;
    gamma   = 0.80;
    wts     = [alpha, beta, gamma];
    % Configure a 360 degree LiDAR with 360 beams.
    FOV_deg   = 360;
    N_beams   = 360;
    range_max = 3.0;
    lidar     = [FOV_deg, N_beams, range_max];
    % Use a 5 m by 5 m world window.
    world = [0, 5, 0, 5];
    % Generate and rescale the selected obstacle configuration.
    obstacles = Map_Scenario(map_id);
    % Set initial robot state [x; y; theta; v; w].
    state = [0.5; 0.5; pi/2; 0; 0];
    % Set goal position.
    goal  = [4.0, 4.5];
end

function obstacles = Map_Scenario(Scenario_ID)
    % Return obstacle points for a predefined map.
    obstacles = [];
    sc = 0.5;
    dx = 0.2;
    switch Scenario_ID
        case 1
            x1 = 0:dx:7;  y1 = 5 * ones(size(x1));  obstacles = [obstacles; x1(:), y1(:)];
            x2 = 0:dx:8;  y2 = 4 * ones(size(x2));  obstacles = [obstacles; x2(:), y2(:)];
            x3 = 7:dx:8;  y3 = 7 * ones(size(x3));  obstacles = [obstacles; x3(:), y3(:)];
            y4 = 0:dx:3;  x4 = 8 * ones(size(y4));  obstacles = [obstacles; x4(:), y4(:)];
            y5 = 0:dx:3;  x5 = 7 * ones(size(y5));  obstacles = [obstacles; x5(:), y5(:)];
            y6 = 4:dx:7;  x6 = 8 * ones(size(y6));  obstacles = [obstacles; x6(:), y6(:)];
            y7 = 5:dx:7;  x7 = 7 * ones(size(y7));  obstacles = [obstacles; x7(:), y7(:)];
            x8 = 7:dx:8;  y8 = 3 * ones(size(x8));  obstacles = [obstacles; x8(:), y8(:)];
            x9 = 5:dx:6;  y9 = 6 * ones(size(x9));  obstacles = [obstacles; x9(:), y9(:)];
            x10 = 5:dx:6; y10 = 9 * ones(size(x10)); obstacles = [obstacles; x10(:), y10(:)];
            y11 = 6:dx:9; x11 = 5 * ones(size(y11)); obstacles = [obstacles; x11(:), y11(:)];
            y12 = 6:dx:9; x12 = 6 * ones(size(y12)); obstacles = [obstacles; x12(:), y12(:)];
        case 2
            x1 = 0:dx:6;  y1 = 1 * ones(size(x1));  obstacles = [obstacles; x1(:), y1(:)];
            x2 = 0:dx:4;  y2 = 3 * ones(size(x2));  obstacles = [obstacles; x2(:), y2(:)];
            y3 = 3:dx:8;  x3 = 4 * ones(size(y3));  obstacles = [obstacles; x3(:), y3(:)];
            y4 = 1:dx:6;  x4 = 6 * ones(size(y4));  obstacles = [obstacles; x4(:), y4(:)];
            x5 = 6:dx:8;  y5 = 6 * ones(size(x5));  obstacles = [obstacles; x5(:), y5(:)];
            x6 = 4:dx:6;  y6 = 8 * ones(size(x6));  obstacles = [obstacles; x6(:), y6(:)];
            y7 = 6:dx:8;  x7 = 8 * ones(size(y7));  obstacles = [obstacles; x7(:), y7(:)];
        case 3
            x1 = 0:dx:3;  y1 = 5 * ones(size(x1));  obstacles = [obstacles; x1(:), y1(:)];
            x2 = 4:dx:6;  y2 = 6 * ones(size(x2));  obstacles = [obstacles; x2(:), y2(:)];
            x3 = 4:dx:6;  y3 = 4 * ones(size(x3));  obstacles = [obstacles; x3(:), y3(:)];
            y4 = 4:dx:6;  x4 = 4 * ones(size(y4));  obstacles = [obstacles; x4(:), y4(:)];
        case 4
            sc = 0.25; dx = 0.4;
            x = 3:dx:7;  obstacles = [obstacles; x(:), 8 * ones(numel(x),1)];
            x = 3:dx:7;  obstacles = [obstacles; x(:), 11 * ones(numel(x),1)];
            y = 8:dx:11; obstacles = [obstacles; 3 * ones(numel(y),1), y(:)];
            y = 8:dx:11; obstacles = [obstacles; 7 * ones(numel(y),1), y(:)];
            x = 3:dx:7;  obstacles = [obstacles; x(:), 3 * ones(numel(x),1)];
            x = 3:dx:7;  obstacles = [obstacles; x(:), 6 * ones(numel(x),1)];
            y = 3:dx:6;  obstacles = [obstacles; 3 * ones(numel(y),1), y(:)];
            y = 3:dx:6;  obstacles = [obstacles; 7 * ones(numel(y),1), y(:)];
            x = 13.5:dx:17.5; obstacles = [obstacles; x(:), 2.5 * ones(numel(x),1)];
            x = 13.5:dx:17.5; obstacles = [obstacles; x(:), 7.0 * ones(numel(x),1)];
            y = 2.5:dx:7.0;   obstacles = [obstacles; 13.5 * ones(numel(y),1), y(:)];
            y = 2.5:dx:7.0;   obstacles = [obstacles; 17.5 * ones(numel(y),1), y(:)];
            y = 8:dx:12;      obstacles = [obstacles; 10 * ones(numel(y),1), y(:)];
            x = 10:dx:12;     obstacles = [obstacles; x(:), 8 * ones(numel(x),1)];
            t = 0:(dx*2*pi):2*pi;
            cx = 9.5; cy = 1.5; a = 1.0; b = 0.6;
            obstacles = [obstacles; (cx + a*cos(t(:))), (cy + b*sin(t(:)))];
        case 5
            sc = 0.25; dx = 0.4;
            x = -1:dx:6; obstacles = [obstacles; x(:), 10 * ones(numel(x),1)];
            x = 8:dx:12; obstacles = [obstacles; x(:), 8 * ones(numel(x),1)];
            x = 8:dx:12; obstacles = [obstacles; x(:), 12 * ones(numel(x),1)];
            y = 8:dx:12; obstacles = [obstacles; 8 * ones(numel(y),1), y(:)];
        case 6
            sc = 0.25; dx = 0.4;
            x = -1:dx:6;  obstacles = [obstacles; x(:), 8 * ones(numel(x),1)];
            y = 8:dx:14;  obstacles = [obstacles; 6 * ones(numel(y),1), y(:)];
            x = 6:dx:12;  obstacles = [obstacles; x(:), 14 * ones(numel(x),1)];
            y = 8:dx:12;  obstacles = [obstacles; 8 * ones(numel(y),1), y(:)];
            x = 8:dx:12;  obstacles = [obstacles; x(:), 8 * ones(numel(x),1)];
            x = 8:dx:12;  obstacles = [obstacles; x(:), 12 * ones(numel(x),1)];
            y = 8:dx:12;  obstacles = [obstacles; 12 * ones(numel(y),1), y(:)];
            y = 8:dx:14;  obstacles = [obstacles; 14 * ones(numel(y),1), y(:)];
            x = 14:dx:20; obstacles = [obstacles; x(:), 14 * ones(numel(x),1)];
        case 7
            sc = 0.25; dx = 0.4;
            S = 1.0;
            
            offset = 0.5;   % zigzag offset
            
            xs = [3 6 9 12 15];
            ys = [3.5 6.5 9.5 12.5 15.5];
            
            for i = 1:numel(xs)
                for j = 1:numel(ys)
            
                    % Apply a zigzag shift in the x direction.
                    xc = xs(i) + offset * mod(j,2);  
                    yc = ys(j);
            
                    x1 = (xc-S/2):dx:(xc+S/2); y1 = (yc-S/2) * ones(size(x1));
                    obstacles = [obstacles; x1(:), y1(:)];
            
                    x2 = (xc-S/2):dx:(xc+S/2); y2 = (yc+S/2) * ones(size(x2));
                    obstacles = [obstacles; x2(:), y2(:)];
            
                    y3 = (yc-S/2):dx:(yc+S/2); x3 = (xc-S/2) * ones(size(y3));
                    obstacles = [obstacles; x3(:), y3(:)];
            
                    y4 = (yc-S/2):dx:(yc+S/2); x4 = (xc+S/2) * ones(size(y4));
                    obstacles = [obstacles; x4(:), y4(:)];
            
                end
            end
                        
            case 8
                sc = 0.25; dx = 0.4;
                x = 3:dx:7;  y = 8;  obstacles = [obstacles; x(:), y*ones(numel(x),1)];
                x = 3:dx:7;  y = 11; obstacles = [obstacles; x(:), y*ones(numel(x),1)];
                y = 8:dx:11; x = 3;  obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                y = 8:dx:11; x = 7;  obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                x = 3:dx:7;  y = 3;  obstacles = [obstacles; x(:), y*ones(numel(x),1)];
                x = 3:dx:7;  y = 6;  obstacles = [obstacles; x(:), y*ones(numel(x),1)];
                y = 3:dx:6;  x = 3;  obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                y = 3:dx:6;  x = 7;  obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                x = 14:dx:18; y = 1.5; obstacles = [obstacles; x(:), y*ones(numel(x),1)];
                x = 14:dx:18; y = 6.0; obstacles = [obstacles; x(:), y*ones(numel(x),1)];
                y = 1.5:dx:6.0; x = 14; obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                y = 1.5:dx:6.0; x = 18; obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                y = 8:dx:12; x = 10; obstacles = [obstacles; x*ones(numel(y),1), y(:)];
                x = 10:dx:12; y = 8; obstacles = [obstacles; x(:), y*ones(numel(x),1)];

        otherwise
            error('Unknown Scenario_ID: %d', Scenario_ID);
    end
    obstacles = obstacles * sc;
end


