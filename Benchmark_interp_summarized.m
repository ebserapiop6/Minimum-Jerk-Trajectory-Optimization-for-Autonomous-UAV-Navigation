function [mission_waypoints, mission_metrics] = Benchmark_interp_summarized(targetLLA_input, telemetry_input)
% Benchmark_interp_summarized
% Path planning and visualization for indoor gap navigation.
% Inputs:
%   targetLLA_input - JSON string/char/struct containing targetLLA.lat/lon/alt/service_ceiling
%   telemetry_input - struct with fields lat (deg), lon (deg), alt (m), yaw_deg (heading wrt true north)
% Outputs:
%   mission_waypoints - table of LAT/LON/ALT and heading for MAVLink ingestion
%   mission_metrics   - struct summarizing computation metrics and file outputs

simulation_mode = (nargin == 0);
if simulation_mode
    close all;
    clc;
    sampleJson = jsonencode(struct('targetLLA', struct( ...
        'lat', 16.408975, 'lon', 120.597865, 'alt', 0.0, 'service_ceiling', 8.0)));
    targetLLA_input = sampleJson;
    telemetry_input = struct('lat', 16.408900, 'lon', 120.597700, 'alt', 0.0, 'yaw_deg', 270.0);
end

warning('off','MATLAB:singularMatrix')
warning('off','MATLAB:nearlySingularMatrix')

targetLLA = parseTargetLLAInput(targetLLA_input);
currentPoseLLA = parseTelemetryInput(telemetry_input);
[testcase_mode, testcase_cfg] = extractTestcaseConfig(targetLLA);

origin_lla = [currentPoseLLA.lat, currentPoseLLA.lon, currentPoseLLA.alt];
if testcase_mode
    targetLLA.lat = currentPoseLLA.lat;
    targetLLA.lon = currentPoseLLA.lon;
    targetLLA.alt = currentPoseLLA.alt;
end
target_lla = [targetLLA.lat, targetLLA.lon, targetLLA.alt];

dest_enu = lla2enu_custom(target_lla, origin_lla);
origin = [0, 0, 0];
dest   = dest_enu(:).';

initial_heading_deg = currentPoseLLA.yaw_deg;
initial_yaw = deg2rad(90 - initial_heading_deg);  % convert heading wrt north to yaw wrt east          

% ==================== DRONE PHYSICAL PROPERTIES ====================
% Overall weight (without payload): 2162.7 grams
% Payload weight: 1000 grams
% Total weight: 3162.7 grams (3.1627 kg)
% Dimensions (W x L x H): 65 x 65 x 19.5 cm
%
% USAGE:
% - Mass properties: Defined for documentation; available for thrust/force
%   calculations if needed (currently not used in trajectory planning)
% - Dimensions: Used for 3D visualization (drone body rendering, animation)
%   at lines 693-702 and 806-815
drone_mass_no_payload_kg = 2.1627;  % kg
drone_payload_mass_kg = 1.0;        % kg
drone_total_mass_kg = drone_mass_no_payload_kg + drone_payload_mass_kg;  % 3.1627 kg
drone_wid = 0.65;      % width (m) - 65 cm
drone_len = 0.65;      % length (m) - 65 cm
drone_height = 0.195;  % height (m) - 19.5 cm
% ===================================================================

% Wall offset parameters
if isfield(targetLLA, 'service_ceiling')
    service_ceiling = targetLLA.service_ceiling;
else
    service_ceiling = 8;   % default if broadcast ceiling absent
end
gap_height  = 1.0;      % clearance gap below ceiling

% Ensure walls are safely away from start/dest
wall_offset   = 3.0;    % distance from origin/dest along path (m)
wall_halfspan = 1.0;    % half-width in perpendicular direction (m)
wall_diag = sqrt(2) * wall_halfspan; % diagonal of wall footprint
min_offset = wall_diag + 0.5;       % extra 0.5 m clearance

safety_margin = 0.1;          % inflate walls by this margin (m)
grid_res = 0.25;              % grid resolution (m)
clearance_radius = 0.5;       % avoid marking obstacles too close to start/dest

% ==================== PERFORMANCE LIMITS (with 20% safety margin) ====================
% Specifications: Max speed 26 m/s, Ascent 8 m/s, Descent 10 m/s
%                 Pitch/Roll 200 deg/s, Yaw 150 deg/s
% Applied values: 80% of spec for safety margin, rounded to integers
v_max = 21.0;                % m/s (horizontal max speed: 26 * 0.8 = 20.8 -> 21)
v_max_ascent = 6.0;          % m/s (max climb rate: 8 * 0.8 = 6.4 -> 6)
v_max_descent = 8.0;         % m/s (max descent rate: 10 * 0.8 = 8)

% Derived values (not specified in manual):
% Max acceleration: Based on thrust-to-weight ratio ~1.5g for 3.16 kg drone
%                   = 1.5 * 9.81 = 14.7 m/s^2, with 20% safety = 11.76 -> 12 m/s^2
% Max jerk: Based on control response time (~1 sec to max accel)
%           = 12 m/s^2 / 1 s = 12 m/s^3, with 20% safety = 9.6 -> 10 m/s^3
a_max = 12.0;                % m/s^2 (max linear acceleration magnitude)
j_max = 10.0;                % m/s^3 (max jerk magnitude)

% Angular velocity limits
pitch_roll_rate_max = deg2rad(160.0);  % rad/s (200 deg/s * 0.8 = 160 deg/s)
yaw_rate_max = deg2rad(120.0);         % rad/s (150 deg/s * 0.8 = 120 deg/s)
% Note: Current trajectory planning uses yaw_rate_max; pitch/roll rates
%       are implicitly limited by tilt angle constraints
% =================================================================================
turn_offset = 0.5;    % meters before/after gap to start turning (tune as needed)

% Start tracking computational requirements
% Measure computation time
tic;

% Measure initial memory usage
[usr, sys] = memory;
mem_before = usr.MemUsedMATLAB;

region_info = struct();

if ~testcase_mode
    % ---------------- Single solid box ------------------
    dxy = dest(1:2) - origin(1:2);
    L = norm(dxy);
    if L < 1e-6
        dxy_unit = [1, 0];
    else
        dxy_unit = dxy / L;
    end

    box_xmin = origin(1) + max(wall_offset, min_offset) * dxy_unit(1) - wall_halfspan;
    box_xmax = dest(1) - max(wall_offset, min_offset) * dxy_unit(1) + wall_halfspan;
    box_ymin = origin(2) + max(wall_offset, min_offset) * dxy_unit(2) - wall_halfspan;
    box_ymax = dest(2) - max(wall_offset, min_offset) * dxy_unit(2) + wall_halfspan;
    box_zmax = service_ceiling - gap_height;

    walls = struct('xmin', box_xmin, 'xmax', box_xmax, ...
                   'ymin', box_ymin, 'ymax', box_ymax, ...
                   'zmax', box_zmax);

    %% ----------------- Build occupancy grid -----------------
    pad = 2; % margin
    xmin = min(origin(1), dest(1)) - pad;
    xmax = max(origin(1), dest(1)) + pad;
    ymin = min(origin(2), dest(2)) - pad;
    ymax = max(origin(2), dest(2)) + pad;
floor_level = min(origin(3), dest(3)) - clearance_radius;
region_info = struct();

    xgv = xmin:grid_res:xmax;
    ygv = ymin:grid_res:ymax;
    zgv = floor_level:grid_res:service_ceiling;
    [Xg,Yg,Zg] = ndgrid(xgv, ygv, zgv);

    occ = false(size(Xg));

    % ----- Add central box -----
    x_min_block = walls.xmin - safety_margin;
    x_max_block = walls.xmax + safety_margin;
    y_min_block = walls.ymin - safety_margin;
    y_max_block = walls.ymax + safety_margin;
    z_min_block = floor_level;
    z_max_block = walls.zmax;

    mask_box = (Xg >= x_min_block & Xg <= x_max_block & ...
                Yg >= y_min_block & Yg <= y_max_block & ...
                Zg >= z_min_block & Zg <= z_max_block);
    occ = occ | mask_box;

    % ----- Compute start / goal indices FIRST -----
    start_idx = world2grid3D(origin, xgv, ygv, zgv);
    goal_idx  = world2grid3D(dest, xgv, ygv, zgv);

    % ----- Block floor and ceiling -----
    occ(:,:,1) = true;
    occ(:,:,end) = true;

    % ----- Check start/goal after adding obstacles -----
    if occ(start_idx(1), start_idx(2), start_idx(3))
        error('Start is inside an obstacle. Increase corridor_clearance or wall_offset.');
    end
    if occ(goal_idx(1), goal_idx(2), goal_idx(3))
        error('Goal is inside an obstacle. Increase corridor_clearance or wall_offset.');
    end
end

% ---------------- PHASE-AWARE WAYPOINTS + YAW SCHEDULE ----------------
if ~testcase_mode
    gap_frac = 0.5; % 0..1 interpolation between box top and ceiling
    gap_z = walls(1).zmax + gap_frac * (service_ceiling - walls(1).zmax - 0.01); % small epsilon margin

    gap_center_xy = [ 0.5*(box_xmin + box_xmax), 0.5*(box_ymin + box_ymax) ];

    travel_xy = dest(1:2) - origin(1:2);
    travel_len = norm(travel_xy);
    if travel_len == 0
        travel_dir = [1,0];
    else
        travel_dir = travel_xy / travel_len;
    end

    gap_length = max( sqrt((box_xmax-box_xmin)^2 + (box_ymax-box_ymin)^2), 1.0 );

    gap_entry_xy = gap_center_xy - 0.5*gap_length*travel_dir;
    gap_exit_xy  = gap_center_xy + 0.5*gap_length*travel_dir;

    pre_entry_xy  = gap_entry_xy - turn_offset*travel_dir;
    post_exit_xy  = gap_exit_xy  + turn_offset*travel_dir;

    ascend_z = max(origin(3), gap_z - 0.05);  % keep small margin
    descend_z = max(dest(3), gap_z - 0.05);

    rotate_start_z = origin(3) + 0.2 * max(service_ceiling - origin(3), 0);
    rotate_start_z = min(rotate_start_z, ascend_z);

    waypoints = origin;
    yaw_origin = initial_yaw;
    yaw_waypoints = yaw_origin;

    height_tol = 1e-3;
    if rotate_start_z > origin(3) + height_tol && abs(rotate_start_z - ascend_z) > height_tol
        waypoints = [waypoints;
                     origin(1), origin(2), rotate_start_z];
    end

    waypoints = [waypoints;
                 origin(1), origin(2), ascend_z;
                 pre_entry_xy, gap_z;
                 gap_entry_xy, gap_z;
                 gap_exit_xy,  gap_z;
                 post_exit_xy, gap_z;
                 dest(1), dest(2), descend_z;
                 dest];

    travel_yaw = atan2(travel_dir(2), travel_dir(1));
    to_dest_vec = dest(1:2) - post_exit_xy;
    if norm(to_dest_vec) < 1e-6
        yaw_dest = travel_yaw;
    else
        yaw_dest = atan2(to_dest_vec(2), to_dest_vec(1));
    end

    yaw_waypoints = yaw_origin;
    if rotate_start_z > origin(3) + height_tol && abs(rotate_start_z - ascend_z) > height_tol
        yaw_waypoints = [yaw_waypoints; yaw_origin];
    end

    yaw_waypoints = [yaw_waypoints;
                     travel_yaw;
                     travel_yaw;
                     travel_yaw;
                     travel_yaw;
                     yaw_dest;
                     yaw_dest;
                     yaw_dest];
else
    [walls, waypoints, yaw_waypoints, transition_idx, gap_z, region_info] = ...
        buildTestcaseWaypoints(origin, initial_yaw, service_ceiling, testcase_cfg);
    xmin = min(waypoints(:,1)) - 1;
    xmax = max(waypoints(:,1)) + 1;
    ymin = min(waypoints(:,2)) - 1;
    ymax = max(waypoints(:,2)) + 1;
    floor_level = min(waypoints(:,3)) - clearance_radius;
end

% Force endpoints precisely
waypoints(1,:) = origin;
waypoints(end,:) = dest;

% Angle unwrap to avoid large wraps and then we'll interpolate when generating yaw_traj
yaw_waypoints = unwrap(yaw_waypoints);

d_wp = sqrt(sum(diff(waypoints).^2, 2));
eps_tw = 1e-3;
t_wp = [0; cumsum(max(d_wp / v_max, eps_tw))];
t_wp_norm = (t_wp - t_wp(1)) / max(t_wp(end) - t_wp(1), eps_tw);

%% ----------------- 2) Initialize control points for spline ----------------
z_tol = 0.05; % tolerance band
if ~testcase_mode
    transition_labels = {'pre_entry','gap_entry','gap_exit','post_exit'};
    transition_idx = 3:6;

    cand_idx = find(abs(waypoints(:,3) - gap_z) < z_tol);
    if numel(cand_idx) >= 2
        transition_idx = cand_idx(1):cand_idx(end);
    end
end

num_ctrl = 25;        % number of spline control points (including start & end)
if testcase_mode
    ctrl_init = waypoints;
else
    t_way = linspace(0,1,length(transition_idx));
    t_ctrl = linspace(0,1,num_ctrl);
    ctrl_core = interp1(t_way, waypoints(transition_idx,:), t_ctrl, 'linear');

    % Reinsert endpoints explicitly so outside-transition path is piecewise linear
    ctrl_init = [waypoints(1,:); ctrl_core; waypoints(end,:)];
end

safe_z = min(gap_z + 0.05, service_ceiling - 0.01);  % small margin above gap_z
if ~testcase_mode
    for i = 2:num_ctrl-1
        x = ctrl_init(i,1);
        y = ctrl_init(i,2);

        if x >= box_xmin && x <= box_xmax && y >= box_ymin && y <= box_ymax
            ctrl_init(i,3) = max(ctrl_init(i,3), safe_z);
        end

        dist_to_gap = norm([x,y] - gap_center_xy);
        if dist_to_gap <= (gap_length*0.75)
            ctrl_init(i,3) = max(ctrl_init(i,3), gap_z);
        end
    end
end

if ~testcase_mode
    corridor_offset = 3.0; % push farther out so it does not intersect ascent/descent
    corridor_halfspan = wall_halfspan;

    walls(end+1).xmin = origin(1) - corridor_offset*dxy_unit(1) - corridor_halfspan;
    walls(end).xmax   = origin(1) - corridor_offset*dxy_unit(1) + corridor_halfspan;
    walls(end).ymin   = origin(2) - corridor_offset*dxy_unit(2) - corridor_halfspan;
    walls(end).ymax   = origin(2) - corridor_offset*dxy_unit(2) + corridor_halfspan;
    walls(end).zmax   = service_ceiling;

    walls(end+1).xmin = dest(1) + corridor_offset*dxy_unit(1) - corridor_halfspan;
    walls(end).xmax   = dest(1) + corridor_offset*dxy_unit(1) + corridor_halfspan;
    walls(end).ymin   = dest(2) + corridor_offset*dxy_unit(2) - corridor_halfspan;
    walls(end).ymax   = dest(2) + corridor_offset*dxy_unit(2) + corridor_halfspan;
    walls(end).zmax   = service_ceiling;

    for i = numel(walls)-1 : numel(walls)
        w = walls(i);
        mask = (Xg >= w.xmin - safety_margin & Xg <= w.xmax + safety_margin & ...
                Yg >= w.ymin - safety_margin & Yg <= w.ymax + safety_margin & ...
                Zg >= floor_level & Zg <= w.zmax);
        occ = occ | mask;
    end
end

flat_z_idx = [];
flat_z_value = [];
if testcase_mode
    [ctrl_opt, transition_ctrl_idx, flat_z_idx] = buildTestcaseTrajectory(ctrl_init, gap_z);
    flat_z_value = gap_z;
else
% ----------------- Initialize optimization variables -----------------
% Flatten interior control points into a single vector x0
% ctrl_init has N x 3 points, exclude first & last (origin & dest)
N = size(ctrl_init,1);
% Indices of mandatory waypoints (lock them)
locked_idx = [2, N-1];  % above origin, above dest

% Interior indices excluding locked
free_idx = setdiff(2:N-1, locked_idx);

% Flatten only the free interior points
num_free = numel(free_idx);                % number of free interior waypoints
x0 = reshape(ctrl_init(free_idx,:), num_free*3, 1);

% ----------------- Build Aineq/bineq for FREE interior variables only ----------
% We'll enforce the conservative z >= safe_z for any free control point
safe_z = walls(1).zmax + 0.1;

% number of optimization variables (3 per free control point)
nVar = num_free * 3;

% Initialize Aineq/bineq for the reduced variable set
Aineq = zeros(0, nVar);
bineq  = zeros(0, 1);

% For each free control point, set local indices and add -z <= -safe_z  =>  z >= safe_z
for local_i = 1:num_free
    % local indices in flattened vector: [x1..xF, y1..yF, z1..zF]
    xi = local_i;                 % x
    yi = local_i + num_free;      % y
    zi = local_i + 2*num_free;    % z

    a = zeros(1, nVar); a(zi) = -1;
    Aineq = [Aineq; a];
    bineq  = [bineq; -safe_z];
end

% Bounds for quadprog/fmincon
lb = -inf(size(x0)); 
ub = inf(size(x0));

% Solve QP: minimize (1/2)x'Hx + f'x subject to lb<=x<=ub and Aineq*x <= bineq
% ------------------ Define QP cost (minimize squared differences / jerk) -----------------

% nVar already set above to num_free*3
H = eye(nVar);           % minimization on free variables only
f = zeros(nVar,1);       % no linear term

optsQP = optimoptions('quadprog','Display','off','MaxIterations',200);

% solver preference
use_quadprog = (exist('quadprog','file')==2);
if use_quadprog
    try
        x_opt = quadprog(H, f, Aineq, bineq, [], [], lb, ub, x0, optsQP);
    catch ME
        warning('quadprog failed - falling back to fmincon. Msg: %s', ME.message);
        use_quadprog = false;
    end
end

if ~use_quadprog
    % fallback: use fmincon
    fun = @(x) 0.5*x'*H*x + f'*x;
    nonlcon = [];
    opts = optimoptions('fmincon','Algorithm','sqp','Display','iter','MaxIterations',200);
    x_opt = fmincon(fun, x0, [], [], [], [], lb, ub, nonlcon, opts);
end

% Reconstruct full control points
if isempty(x_opt)
    warning('Optimization returned empty solution. Using initial control points instead.');
    x_opt = x0;  % fallback to initial guess
end

ctrl_opt = ctrl_init;   % start with the initial control points
if ~isempty(x_opt)
    expected_numel = length(free_idx)*3;
    if numel(x_opt) ~= expected_numel
        error('x_opt has %d elements, but expected %d (=%d free points × 3 dims). Check how x0 and optimization variables are built.', ...
        numel(x_opt), expected_numel, length(free_idx));
    end
    
    vars = reshape(x_opt, length(free_idx), 3);
    ctrl_opt(free_idx,:) = vars;
end

safe_z = max([walls.zmax]) + 0.1;
for i = locked_idx
    if ctrl_opt(i,3) < safe_z
        ctrl_opt(i,3) = safe_z;
    end
end

transition_ctrl_idx = find(abs(ctrl_opt(:,3) - gap_z) < z_tol);
if numel(transition_ctrl_idx) < 2
    transition_ctrl_idx = 2:(size(ctrl_opt,1)-1);
end

end % testcase_mode branch


%% ----------------- 4) Minimum-jerk piecewise polynomial trajectory -----------------
% We generate a 7th-degree polynomial for each segment between control points,
% re-scaling segment times as needed to keep the implied tilt within limits.
samp_pts = 500;                         % samples for diagnostics/plots
theta_max_deg = 30;                     % allowable body tilt (deg)
tilt_limit_rad = deg2rad(theta_max_deg);
tilt_tol_rad = deg2rad(0.5);            % small tolerance to avoid chattering
gravity = 9.81;                         % m/s^2 (used for tilt estimate)
max_tilt_iters = 12;                    % limit re-scaling attempts
seg_t = [];                             % filled on first build, rescaled if needed

vel_tol = 1e-3;
acc_tol = 1e-3;
jerk_tol = 1e-3;
yaw_rate_tol = deg2rad(0.5);           % tolerance for yaw-rate check
scale_safety = 1.02;
limit_push_target = 0.94;
limit_push_margin = 0.02;
tighten_gain = 0.55;
tighten_scale_floor = 0.72;

tilt_stats = [];
max_speed_obs = 0;
max_acc_obs = 0;
max_jerk_obs = 0;
max_yaw_rate_obs = 0;
yaw_traj = [];

for tilt_iter = 1:max_tilt_iters
[traj, seg_t, t_break] = buildMinimumJerkTrajectory(ctrl_opt, seg_t, v_max, transition_ctrl_idx, samp_pts, flat_z_idx, flat_z_value);
    if testcase_mode
        traj = snapTrajectoryToWaypoints(traj, waypoints);
    end
    tilt_stats = computeTiltStats(traj.acc, tilt_limit_rad, gravity);

    speed_profile = vecnorm(traj.vel, 2, 2);
    acc_profile   = vecnorm(traj.acc, 2, 2);
    jerk_profile  = vecnorm(traj.jerk, 2, 2);

    max_speed_obs = max(speed_profile);
    max_acc_obs   = max(acc_profile);
    max_jerk_obs  = max(jerk_profile);

    t_norm = (traj.t - traj.t(1)) / max(traj.t(end) - traj.t(1), eps_tw);
    yaw_traj = interp1(t_wp_norm, yaw_waypoints, t_norm, 'pchip', 'extrap');
    yaw_traj = unwrap(yaw_traj);
    yaw_rate_profile = abs(gradient(yaw_traj, traj.t));
    max_yaw_rate_obs = max(yaw_rate_profile);

    scale_candidates = 1;

    if tilt_stats.max_tilt > tilt_limit_rad + tilt_tol_rad
        tan_limit = tan(tilt_limit_rad);
        numerator = tilt_stats.max_a_h - tan_limit * tilt_stats.a_z_at_max;
        scale_sq = numerator / (gravity * tan_limit);
        if ~isfinite(scale_sq) || scale_sq <= 1
            scale_sq = (tan(tilt_stats.max_tilt) / tan_limit);
        end
        scale_candidates(end+1) = sqrt(max(scale_sq, scale_safety)); %#ok<AGROW>
    end

    if max_speed_obs > v_max + vel_tol
        scale_candidates(end+1) = max_speed_obs / v_max + (scale_safety-1); %#ok<AGROW>
    end
    if max_acc_obs > a_max + acc_tol
        scale_candidates(end+1) = sqrt(max_acc_obs / a_max) + (scale_safety-1); %#ok<AGROW>
    end
    if max_jerk_obs > j_max + jerk_tol
        scale_candidates(end+1) = (max_jerk_obs / j_max)^(1/3) + (scale_safety-1); %#ok<AGROW>
    end
    if max_yaw_rate_obs > yaw_rate_max + yaw_rate_tol
        scale_candidates(end+1) = max_yaw_rate_obs / yaw_rate_max + (scale_safety-1); %#ok<AGROW>
    end

    overall_scale = max(scale_candidates);

    if overall_scale <= 1 + 1e-3
        utilization = max([ ...
            max_speed_obs / max(v_max, vel_tol), ...
            max_acc_obs / max(a_max, acc_tol), ...
            max_jerk_obs / max(j_max, jerk_tol), ...
            max_yaw_rate_obs / max(yaw_rate_max, yaw_rate_tol), ...
            tilt_stats.max_tilt / max(tilt_limit_rad, tilt_tol_rad)]);

        if utilization < (limit_push_target - limit_push_margin) && tilt_iter < max_tilt_iters
            slack = limit_push_target - utilization;
            tighten_scale = 1 - tighten_gain * slack;
            tighten_scale = min(tighten_scale, 0.98);
            tighten_scale = max(tighten_scale_floor, tighten_scale);
            seg_t = seg_t * tighten_scale;
            continue;
        end
        break;
    end

    seg_t = seg_t * overall_scale;
end

if tilt_stats.max_tilt > tilt_limit_rad + tilt_tol_rad
    warning('Maximum tilt %.1f deg exceeds %.1f deg limit even after scaling.', ...
        rad2deg(tilt_stats.max_tilt), theta_max_deg);
else
    fprintf('Max tilt %.2f deg within %.2f deg limit after scaling iteration %d.\n', ...
        rad2deg(tilt_stats.max_tilt), theta_max_deg, tilt_iter);
end

if max_speed_obs > v_max + vel_tol
    warning('Velocity limit exceeded after scaling: %.2f m/s > %.2f m/s', max_speed_obs, v_max);
end
if max_acc_obs > a_max + acc_tol
    warning('Acceleration limit exceeded after scaling: %.2f m/s^2 > %.2f m/s^2', max_acc_obs, a_max);
end
if max_jerk_obs > j_max + jerk_tol
    warning('Jerk limit exceeded after scaling: %.2f m/s^3 > %.2f m/s^3', max_jerk_obs, j_max);
end
if max_yaw_rate_obs > yaw_rate_max + yaw_rate_tol
    warning('Yaw rate limit exceeded after scaling: %.2f deg/s > %.2f deg/s', ...
        rad2deg(max_yaw_rate_obs), rad2deg(yaw_rate_max));
end

T_total = traj.t(end);

%% ----------------- 5) Orientation interpolation and MAVLink waypoint set -----------------

dist_thresh = 1.5;             % meters between straight-line waypoints
yaw_thresh = deg2rad(1.0);     % radians of heading change requiring new waypoint
keep_idx = 1;
last_keep = 1;
for ii = 2:(size(traj.pos,1)-1)
    delta_pos = traj.pos(ii,:) - traj.pos(last_keep,:);
    dist_step = norm(delta_pos);
    yaw_delta = abs(wrapToPi_custom(yaw_traj(ii) - yaw_traj(last_keep)));
    if dist_step >= dist_thresh || yaw_delta >= yaw_thresh
        keep_idx(end+1) = ii; %#ok<AGROW>
        last_keep = ii;
    end
end
if last_keep ~= size(traj.pos,1)
    keep_idx(end+1) = size(traj.pos,1);
end

heading_deg_full = mod(90 - rad2deg(yaw_traj), 360);
enu_waypoints = traj.pos(keep_idx,:);
heading_selected = heading_deg_full(keep_idx).';

speed_selected = vecnorm(traj.vel(keep_idx,:), 2, 2);
speed_selected = min(speed_selected, v_max);

lla_waypoints = enu2lla_custom(enu_waypoints, origin_lla);
lat_deg = round(lla_waypoints(:,1), 6);
lon_deg = round(lla_waypoints(:,2), 6);
seq = (0:(size(lla_waypoints,1)-1)).';
mission_waypoints = table(seq, lat_deg, lon_deg, lla_waypoints(:,3), heading_selected(:), speed_selected, ...
    'VariableNames', {'seq','lat','lon','alt','yaw','speed'});

% End of benchmark process
% Measure elapsed time
elapsed_time = toc;

% Measure memory after computation
[usr, sys] = memory;
mem_after = usr.MemUsedMATLAB;
mem_used = mem_after - mem_before;

timestamp_utc = datetime('now','TimeZone','UTC');
timestamp_str = datestr(timestamp_utc, 'yyyymmdd_HHMMSS');
metrics_filename = sprintf('mission_metrics_%s.csv', timestamp_str);
metrics_path = fullfile(pwd, metrics_filename);
waypoints_filename = sprintf('mission_waypoints_%s.csv', timestamp_str);
waypoints_path = fullfile(pwd, waypoints_filename);
writeWaypointCSV(waypoints_path, mission_waypoints);

metrics_table = table(timestamp_utc, elapsed_time, mem_used / (1024^2), ...
    rad2deg(tilt_stats.max_tilt), max_speed_obs, max_acc_obs, max_jerk_obs, rad2deg(max_yaw_rate_obs), ...
    T_total, height(mission_waypoints), ...
    'VariableNames', {'timestamp_utc','elapsed_time_s','memory_used_mb','max_tilt_deg', ...
    'max_speed_mps','max_acc_mps2','max_jerk_mps3','max_yaw_rate_degps','trajectory_time_s','waypoint_count'});
writetable(metrics_table, metrics_path);

mission_metrics = struct( ...
    'timestamp_utc', timestamp_utc, ...
    'elapsed_time_s', elapsed_time, ...
    'memory_used_mb', mem_used / (1024^2), ...
    'max_tilt_deg', rad2deg(tilt_stats.max_tilt), ...
    'max_speed_mps', max_speed_obs, ...
    'max_acc_mps2', max_acc_obs, ...
    'max_jerk_mps3', max_jerk_obs, ...
    'max_yaw_rate_degps', rad2deg(max_yaw_rate_obs), ...
    'trajectory_time_s', T_total, ...
    'waypoint_count', height(mission_waypoints), ...
    'metrics_file', metrics_path, ...
    'waypoints_file', waypoints_path);

% Print performance summary
fprintf('\n--- Performance Summary ---\n');
fprintf('Elapsed time: %.4f seconds\n', elapsed_time);
fprintf('Memory used: %.2f MB\n', mem_used / (1024^2));
fprintf('Max tilt observed: %.2f deg (limit %.2f deg)\n', ...
    rad2deg(tilt_stats.max_tilt), theta_max_deg);
fprintf('Max speed observed: %.2f m/s (limit %.2f m/s)\n', max_speed_obs, v_max);
fprintf('Max accel observed: %.2f m/s^2 (limit %.2f m/s^2)\n', max_acc_obs, a_max);
fprintf('Max jerk observed: %.2f m/s^3 (limit %.2f m/s^3)\n', max_jerk_obs, j_max);
fprintf('Max yaw rate observed: %.2f deg/s (limit %.2f deg/s)\n', ...
    rad2deg(max_yaw_rate_obs), rad2deg(yaw_rate_max));
fprintf('Total trajectory time: %.2f s\n', T_total);
fprintf('Waypoint count: %d\n', height(mission_waypoints));
fprintf('Metrics saved to: %s\n', metrics_path);
fprintf('Waypoints saved to: %s\n', waypoints_path);

% Estimate computational complexity (empirical)
fprintf('Approx. computational complexity: O(N) relative to input size (empirical)\n');
fprintf('--- End of Measurement ---\n');


% Plot drone along trajectory
%% =========================================================
%  STATIC 3D PLOT (Persistent)
% =========================================================
figure('Name','Drone Trajectory (Static View)');
hold on; grid on; axis equal;
xlabel('X'); ylabel('Y'); zlabel('Z');

% Calculate box-like (cubic) axis limits for better visualization
pad_axis = 2;
x_range = (xmax - xmin) + 2*pad_axis;
y_range = (ymax - ymin) + 2*pad_axis;
z_range = (service_ceiling - floor_level) + 2*pad_axis;
max_range = max([x_range, y_range, z_range]);
x_center = (xmin + xmax) / 2;
y_center = (ymin + ymax) / 2;
z_center = (floor_level + service_ceiling) / 2;

xlim([x_center - max_range/2, x_center + max_range/2]);
ylim([y_center - max_range/2, y_center + max_range/2]);
zlim([z_center - max_range/2, z_center + max_range/2]);
view(3);

% --- Plot environment (walls / obstacles)
if ~testcase_mode
    for i = 1:numel(walls)
        w = walls(i);
        ztop = w.zmax;
        fill3([w.xmin w.xmin w.xmax w.xmax], ...
              [w.ymin w.ymax w.ymax w.ymin], ...
              [floor_level floor_level ztop ztop], ...
              [0.8 0.3 0.3], 'FaceAlpha', 0.5, 'EdgeColor', 'k');
    end
else
    drawTestcaseRegion(region_info);
end

% --- Plot reference waypoints
h_wp = plot3(waypoints(:,1), waypoints(:,2), waypoints(:,3), ...
             'ko--', 'LineWidth', 1.2, 'MarkerSize', 6, 'MarkerFaceColor', 'y');
text(waypoints(:,1), waypoints(:,2), waypoints(:,3) + 0.3, ...
     compose('%d', 1:size(waypoints,1)), 'FontSize', 8, 'Color', 'k');

% --- Plot optimized trajectory
h_traj = plot3(traj.pos(:,1), traj.pos(:,2), traj.pos(:,3), ...
               'b-', 'LineWidth', 1.5);

% --- Plot gap altitude band
if ~testcase_mode
    [Xp, Yp] = meshgrid([box_xmin box_xmax], [box_ymin box_ymax]);
    fill3(Xp([1 2 2 1]), Yp([1 2 4 3]), ...
          [gap_z gap_z service_ceiling service_ceiling], ...
          'g', 'FaceAlpha', 0.15, 'EdgeColor', 'none');
end

sample_idx = round(linspace(1, length(traj.t), 10));
for k = sample_idx
    px = traj.pos(k,1); py = traj.pos(k,2); pz = traj.pos(k,3);
    yaw_k = yaw_traj(k);
    dir = [cos(yaw_k), sin(yaw_k), 0];
    quiver3(px, py, pz, dir(1), dir(2), dir(3), 1.0, 'b', 'LineWidth', 1.5, 'MaxHeadSize', 1.5);
end

% --- Draw drone body at final position
yaw_final = yaw_traj(end);
dir_final = [cos(yaw_final), sin(yaw_final), 0];
perp_final = [-sin(yaw_final), cos(yaw_final), 0];
px = traj.pos(end,1); py = traj.pos(end,2); pz = traj.pos(end,3);
h = drone_height/2;

p1 = [px, py, pz-h] + 0.5*drone_len*dir_final + 0.5*drone_wid*perp_final;
p2 = [px, py, pz-h] + 0.5*drone_len*dir_final - 0.5*drone_wid*perp_final;
p3 = [px, py, pz-h] - 0.5*drone_len*dir_final - 0.5*drone_wid*perp_final;
p4 = [px, py, pz-h] - 0.5*drone_len*dir_final + 0.5*drone_wid*perp_final;
p5 = p1 + [0 0 drone_height];
p6 = p2 + [0 0 drone_height];
p7 = p3 + [0 0 drone_height];
p8 = p4 + [0 0 drone_height];
faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
verts = [p1; p2; p3; p4; p5; p6; p7; p8];
patch('Vertices', verts, 'Faces', faces, 'FaceColor', 'r', 'FaceAlpha', 0.6);

title('Static 3D Drone Trajectory with Environment');
legend([h_wp, h_traj], {'Waypoints (reference)', 'Optimized Path'}, 'Location', 'bestoutside');
% Animation
%% =========================================================
% PLAYABLE ANIMATION (Separate Figure)
% =========================================================
f_anim = figure('Name','Drone Animation (Playable)');
hold on; grid on; axis equal;
xlabel('X'); ylabel('Y'); zlabel('Z');

% Use same box-like (cubic) axis limits as static plot
xlim([x_center - max_range/2, x_center + max_range/2]);
ylim([y_center - max_range/2, y_center + max_range/2]);
zlim([z_center - max_range/2, z_center + max_range/2]);
view(3);
title('Drone Animation: Orientation (Blue), Body Normal (Magenta), Opp. Thrust (Red)');

% --- Draw static environment and path for reference
if ~testcase_mode
    for i = 1:numel(walls)
        w = walls(i);
        fill3([w.xmin w.xmin w.xmax w.xmax], ...
              [w.ymin w.ymax w.ymax w.ymin], ...
              [floor_level floor_level w.zmax w.zmax], ...
              [0.8 0.3 0.3], 'FaceAlpha', 0.3, 'EdgeColor', 'none');
    end
else
    drawTestcaseRegion(region_info);
end
traj_path_anim = plot3(traj.pos(:,1), traj.pos(:,2), traj.pos(:,3), 'b-', 'LineWidth', 1.2);

%% --- Animation Setup
fps = 30;                        
dt = mean(diff(traj.t));   % real timestep from simulation data
t_anim = traj.t;           % use actual simulation time vector

% Interpolate position and yaw (acceleration already sampled on traj.t grid)
pos_interp = interp1(traj.t, traj.pos, t_anim, 'pchip');
yaw_interp = interp1(traj.t, yaw_traj, t_anim, 'pchip');
acc_interp = traj.acc;

% Visualization scaling
plane_scale = 1.5;          % enlarge drone footprint
arrow_len = 1.5;            % meters for all arrows

% Create handles for moving drone and arrows
h_plane = patch('Faces',[1 2 3 4], 'Vertices', nan(4,3), ...
                'FaceColor',[0 0 0], 'FaceAlpha',1.0, 'EdgeColor','none');
h_orient = quiver3(0,0,0,0,0,0,'b','LineWidth',2.0,'MaxHeadSize',2.0);
h_normal = quiver3(0,0,0,0,0,0,'m','LineWidth',1.8,'MaxHeadSize',2.0);
h_thrust = quiver3(0,0,0,0,0,0,'r','LineWidth',1.8,'MaxHeadSize',2.0);
h_time = text(xmin, ymin+0.2, floor_level+0.2, '', ...
              'FontSize',12,'FontWeight','bold', ...
              'BackgroundColor',[1 1 1],'EdgeColor',[0 0 0], ...
              'Margin',3);

legend([traj_path_anim, h_plane, h_orient, h_normal, h_thrust], ...
       {'Trajectory','Drone plane','Forward dir','Body normal','Opp. thrust'}, ...
       'Location','bestoutside');

disp('Animating...');

pitch_log = zeros(length(t_anim),1);
bank_log = zeros(length(t_anim),1);


%% --- 🔹 START RECORDING VIDEO 🔹
videoFile = 'Drone_Animation.mp4';   % Output filename
v = VideoWriter(videoFile, 'MPEG-4');
v.FrameRate = fps;
open(v);

%% --- Animation Loop
tic;  % start timing
for i = 1:length(t_anim)
    if ~isvalid(f_anim)  % Stop if animation window closed
        break;
    end

    pos = pos_interp(i,:);
    yaw = yaw_interp(i);
    acc_vec = acc_interp(i,:);

    thrust_vec = [acc_vec(1), acc_vec(2), gravity + acc_vec(3)];
    thrust_norm = norm(thrust_vec);
    if thrust_norm < 1e-6
        body_normal = [0 0 1];
    else
        body_normal = thrust_vec / thrust_norm;
    end

    fwd_desired = [cos(yaw), sin(yaw), 0];
    fwd_proj = fwd_desired - dot(fwd_desired, body_normal) * body_normal;
    if norm(fwd_proj) < 1e-6
        alt_dir = [1 0 0];
        if abs(dot(alt_dir, body_normal)) > 0.9
            alt_dir = [0 1 0];
        end
        fwd_proj = alt_dir - dot(alt_dir, body_normal) * body_normal;
    end
    fwd_axis = fwd_proj / norm(fwd_proj);
    right_axis = cross(body_normal, fwd_axis);
    right_axis_norm = norm(right_axis);
    if right_axis_norm < 1e-6
        right_axis = [0 1 0];
    else
        right_axis = right_axis / right_axis_norm;
    end

    plane_len = plane_scale * drone_len;
    plane_wid = plane_scale * drone_wid;
    half_len = plane_len / 2;
    half_wid = plane_wid / 2;
    plane_vertices = [
        pos + half_len*fwd_axis + half_wid*right_axis;
        pos + half_len*fwd_axis - half_wid*right_axis;
        pos - half_len*fwd_axis - half_wid*right_axis;
        pos - half_len*fwd_axis + half_wid*right_axis];

    orient_len = arrow_len;
    normal_len = arrow_len;
    thrust_len = arrow_len;

    set(h_plane, 'Vertices', plane_vertices);
    set(h_orient, 'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), ...
                  'UData', orient_len*fwd_axis(1), ...
                  'VData', orient_len*fwd_axis(2), ...
                  'WData', orient_len*fwd_axis(3));
    set(h_normal, 'XData', pos(1), 'YData', pos(2), 'ZData', pos(3), ...
                  'UData', normal_len*body_normal(1), ...
                  'VData', normal_len*body_normal(2), ...
                  'WData', normal_len*body_normal(3));
    thrust_origin = pos;
    set(h_thrust, 'XData', thrust_origin(1), 'YData', thrust_origin(2), 'ZData', thrust_origin(3), ...
                  'UData', thrust_len*body_normal(1), ...
                  'VData', thrust_len*body_normal(2), ...
                  'WData', thrust_len*body_normal(3));
    R_body = [fwd_axis(:), right_axis(:), body_normal(:)];
    pitch_deg = rad2deg(atan2(-R_body(3,1), sqrt(R_body(3,2)^2 + R_body(3,3)^2)));
    bank_deg = rad2deg(atan2(R_body(3,2), R_body(3,3)));
    pitch_log(i) = pitch_deg;
    bank_log(i) = bank_deg;
    %uncomment
    %set(h_time, 'Position', [xmin, ymin+0.2, floor_level+0.2], ...
    %            'String', sprintf('t = %.2f / %.2f s | pitch = %+5.2f° | bank = %+5.2f°', ...
    %                              t_anim(i), T_total, pitch_deg, bank_deg));

    drawnow;     % force frame update
    % 🔹 Capture frame for video
    frame = getframe(f_anim);
    writeVideo(v, frame);

    pause(dt);   % simulate real-time speed
end
toc;  % show elapsed time

%% --- 🔹 FINISH RECORDING 🔹
close(v);
disp(['Animation saved as ', videoFile]);
disp('Animation complete.');
fprintf('Pitch range: %.2f° to %.2f°, Bank range: %.2f° to %.2f°\n', ...
    min(pitch_log), max(pitch_log), min(bank_log), max(bank_log));

if simulation_mode && nargout == 0
    assignin('base', 'mission_waypoints', mission_waypoints);
    assignin('base', 'mission_metrics', mission_metrics);
end

end % function Benchmark_interp_summarized


function targetLLA = parseTargetLLAInput(input)
    if isstring(input) || ischar(input)
        decoded = jsondecode(char(input));
    elseif isstruct(input)
        decoded = input;
    else
        error('targetLLA input must be JSON text or struct.');
    end

    if isfield(decoded, 'targetLLA')
        targetLLA = decoded.targetLLA;
    else
        targetLLA = decoded;
    end

    hasTestcase = isfield(targetLLA, 'testcase') || isfield(targetLLA, 'testcase_id') || isfield(targetLLA, 'testcaseId');
    if hasTestcase
        if ~isfield(targetLLA, 'lat'); targetLLA.lat = NaN; end
        if ~isfield(targetLLA, 'lon'); targetLLA.lon = NaN; end
        if ~isfield(targetLLA, 'alt'); targetLLA.alt = NaN; end
        if isfield(targetLLA, 'testcase') && isstruct(targetLLA.testcase)
            tc = targetLLA.testcase;
            if ~isfield(targetLLA, 'testcase_id') && isfield(tc, 'id')
                targetLLA.testcase_id = tc.id;
            end
            if ~isfield(targetLLA, 'testcase_params') && isfield(tc, 'parameters')
                targetLLA.testcase_params = tc.parameters;
            end
        end
    else
        required = {'lat','lon','alt'};
        for k = 1:numel(required)
            if ~isfield(targetLLA, required{k})
                error('targetLLA missing required field: %s', required{k});
            end
        end
    end

    if ~isfield(targetLLA, 'service_ceiling')
        targetLLA.service_ceiling = 8.0;
    end
end


function pose = parseTelemetryInput(input)
    if ~isstruct(input)
        error('Telemetry input must be a struct with fields lat, lon, alt, yaw_deg.');
    end
    required = {'lat','lon','alt','yaw_deg'};
    for k = 1:numel(required)
        if ~isfield(input, required{k})
            error('Telemetry input missing required field: %s', required{k});
        end
    end
    pose = input;
end


function [is_testcase, cfg] = extractTestcaseConfig(targetLLA)
    is_testcase = false;
    cfg = struct('id', '', 'params', struct(), 'altitude', 2.0);
    if ~isfield(targetLLA, 'testcase_id') && ~isfield(targetLLA, 'testcase')
        return;
    end
    if isfield(targetLLA, 'testcase_id')
        cfg.id = lower(strtrim(string(targetLLA.testcase_id)));
    elseif isfield(targetLLA, 'testcase') && isstruct(targetLLA.testcase) && isfield(targetLLA.testcase, 'id')
        cfg.id = lower(strtrim(string(targetLLA.testcase.id)));
    end
    if cfg.id == ""
        return;
    end
    is_testcase = true;
    if isfield(targetLLA, 'testcase_params')
        cfg.params = targetLLA.testcase_params;
    elseif isfield(targetLLA, 'testcase') && isstruct(targetLLA.testcase) && isfield(targetLLA.testcase, 'parameters')
        cfg.params = targetLLA.testcase.parameters;
    end
    if isfield(cfg.params, 'altitude')
        cfg.altitude = cfg.params.altitude;
    end
end


function [walls, waypoints, yaw_waypoints, transition_idx, gap_z, region_info] = buildTestcaseWaypoints(origin, initial_yaw, service_ceiling, cfg)
    ascend_offset = cfg.altitude;
    if ~isfinite(ascend_offset) || ascend_offset <= 0
        ascend_offset = 2.0;
    end
    gap_z = min(service_ceiling - 0.5, origin(3) + ascend_offset);
    gap_z = max(gap_z, origin(3) + 0.5);

    switch cfg.id
        case {'testcasea','circular','circle'}
            [path_xy, region_meta] = generateCircularPattern(cfg.params, origin);
        case {'testcaseb','figure8','figure-8','lemniscate'}
            [path_xy, region_meta] = generateFigureEightPattern(cfg.params, origin);
            if isfield(region_meta, 'top_anchor')
                lead_vec = region_meta.top_anchor(:).' - origin(1:2);
                if norm(lead_vec) > 1e-6
                    initial_yaw = atan2(lead_vec(2), lead_vec(1));
                end
            end
        otherwise
            error('Unsupported testcase identifier: %s', cfg.id);
    end

    max_spacing = 0.3;
    if isfield(cfg, 'params') && isstruct(cfg.params) && isfield(cfg.params, 'arc_spacing')
        max_spacing = max(0.1, cfg.params.arc_spacing);
    elseif isfield(cfg, 'arc_spacing')
        max_spacing = max(0.1, cfg.arc_spacing);
    end
    path_xy = resampleClosedPath(path_xy, max_spacing);
    region_meta.outline = path_xy;

    path_points = [path_xy, gap_z * ones(size(path_xy,1),1)];

    ascend_point = [origin(1), origin(2), gap_z];
    if strcmpi(cfg.id, 'testcaseb') || strcmpi(cfg.id, 'figure8') || strcmpi(cfg.id, 'figure-8')
        if isfield(region_meta, 'top_anchor')
            lead_vec = region_meta.top_anchor(:).' - origin(1:2);
            lead_norm = norm(lead_vec);
            if lead_norm > 1e-6
                lead_dir = lead_vec / lead_norm;
                lead_step = min(0.5, 0.15 * lead_norm);
                lead_point = [origin(1:2) + lead_step * lead_dir, gap_z];
                path_points = [lead_point; path_points];
            end
        end
    end

    waypoints = [
        origin;
        ascend_point;
        path_points;
        ascend_point;
        origin];

    yaw_waypoints = computeYawFromPath(waypoints(:,1:2), initial_yaw);

    % Keep transition_idx empty so velocity smoothing is skipped for testcase loops,
    % preserving natural tangential velocities around the pattern.
    transition_idx = [];

    margin = 0.5;
    xmin = min(path_xy(:,1)) - margin;
    xmax = max(path_xy(:,1)) + margin;
    ymin = min(path_xy(:,2)) - margin;
    ymax = max(path_xy(:,2)) + margin;
    walls = struct('xmin', xmin, 'xmax', xmax, ...
                   'ymin', ymin, 'ymax', ymax, ...
                   'zmax', gap_z + 0.5);

    region_info = region_meta;
    region_info.alt_band = [gap_z, min(service_ceiling, gap_z + 0.5)];
end


function drawTestcaseRegion(region_info)
    if nargin < 1 || isempty(region_info) || ~isfield(region_info, 'type')
        return;
    end
    switch region_info.type
        case 'circle'
            theta = linspace(0, 2*pi, 200);
            cx = region_info.center(1);
            cy = region_info.center(2);
            for alt = region_info.alt_band
                plot3(cx + region_info.inner_r*cos(theta), ...
                      cy + region_info.inner_r*sin(theta), ...
                      alt*ones(size(theta)), 'Color', [0 0.6 0], 'LineStyle', '--', 'LineWidth', 1.2);
                plot3(cx + region_info.outer_r*cos(theta), ...
                      cy + region_info.outer_r*sin(theta), ...
                      alt*ones(size(theta)), 'Color', [0 0.4 0.8], 'LineWidth', 1.2);
                plot3(region_info.outline(:,1), region_info.outline(:,2), ...
                      alt*ones(size(region_info.outline,1),1), 'Color', [0 0.5 0.8], 'LineWidth', 1.0);
            end
            card = linspace(0, 2*pi, 5);
            for k = 1:length(card)
                ang = card(k);
                inner_pt = [cx + region_info.inner_r*cos(ang), cy + region_info.inner_r*sin(ang)];
                outer_pt = [cx + region_info.outer_r*cos(ang), cy + region_info.outer_r*sin(ang)];
                plot3([inner_pt(1), outer_pt(1)], [inner_pt(2), outer_pt(2)], ...
                      [region_info.alt_band(1), region_info.alt_band(1)], 'Color', [0.3 0.3 0.3], 'LineStyle', ':');
                plot3([inner_pt(1), outer_pt(1)], [inner_pt(2), outer_pt(2)], ...
                      [region_info.alt_band(2), region_info.alt_band(2)], 'Color', [0.3 0.3 0.3], 'LineStyle', ':');
                plot3([outer_pt(1), outer_pt(1)], [outer_pt(2), outer_pt(2)], region_info.alt_band, ...
                      'Color', [0.5 0 0], 'LineStyle', '--');
            end
        case 'figure8'
            cx = region_info.center(1);
            cy = region_info.center(2);
            hx = region_info.half_length;
            hy = region_info.half_width;
            rect = [cx-hx, cy-hy;
                    cx+hx, cy-hy;
                    cx+hx, cy+hy;
                    cx-hx, cy+hy;
                    cx-hx, cy-hy];
            for alt = region_info.alt_band
                plot3(rect(:,1), rect(:,2), alt*ones(size(rect,1),1), 'Color', [0.4 0 0.6], 'LineWidth', 1.2);
                plot3(region_info.outline(:,1), region_info.outline(:,2), alt*ones(size(region_info.outline,1),1), ...
                      'Color', [0 0.5 0.8], 'LineWidth', 1.0, 'LineStyle','-');
            end
            for idx = 1:4
                p = rect(idx,:);
                plot3([p(1) p(1)], [p(2) p(2)], region_info.alt_band, 'Color', [0.6 0.2 0], 'LineStyle', '--');
            end
    end
end


function [path_xy, region_meta] = generateCircularPattern(params, origin)
    if isfield(params, 'circumference_min')
        c_min = params.circumference_min;
    else
        c_min = 8.0;
    end
    if isfield(params, 'circumference_max')
        c_max = params.circumference_max;
    else
        c_max = max(c_min, 8.0);
    end
    r_min = max(c_min / (2*pi), 0.5);
    r_max = max(c_max / (2*pi), r_min + 0.1);
    radius = max(mean([c_min, c_max]) / (2*pi), 0.5);
    num_pts = max(24, ceil(c_max));
    theta = linspace(0, 2*pi, num_pts+1).';
    path_local = [radius * cos(theta), radius * sin(theta)];
    offset = origin(1:2) - path_local(1,:);
    path_xy = path_local + offset;
    center = offset;

    region_meta = struct('type','circle', ...
        'center', center, ...
        'inner_r', r_min, ...
        'outer_r', r_max, ...
        'outline', path_xy);
end


function [path_xy, region_meta] = generateFigureEightPattern(params, origin)
    if isfield(params, 'length_long')
        len = max(params.length_long, 2.0);
    else
        len = 6.0;
    end
    if isfield(params, 'path_width')
        wid = max(params.path_width, 1.0);
    else
        wid = 3.0;
    end
    num_pts = max(48, ceil(len * 8));
    t = linspace(0, 2*pi, num_pts).';
    a = len / 4;
    b = wid / 4;
    x = a * sin(t);
    y = b * sin(t) .* cos(t);
    path_local = [x, y];
    offset = origin(1:2) - path_local(1,:);
    path_xy = path_local + offset;
    path_xy(end+1,:) = path_xy(1,:);

    top_anchor = offset + [0, wid/2];
    region_meta = struct('type','figure8', ...
        'center', offset, ...
        'half_length', len/2, ...
        'half_width', wid/2, ...
        'top_anchor', top_anchor, ...
        'outline', path_xy);
end


function path_xy = resampleClosedPath(path_xy, max_spacing)
    if nargin < 2 || ~isfinite(max_spacing) || max_spacing <= 0
        max_spacing = 0.3;
    end
    if isempty(path_xy)
        return;
    end

    if size(path_xy,1) == 1
        return;
    end

    if norm(path_xy(1,:) - path_xy(end,:)) > 1e-6
        path_xy(end+1,:) = path_xy(1,:);
    end

    diffs = [true; vecnorm(diff(path_xy,1,1), 2, 2) > 1e-6];
    path_xy = path_xy(diffs,:);
    if size(path_xy,1) < 2
        return;
    end

    seg_len = vecnorm(diff(path_xy,1,1), 2, 2);
    cum_len = [0; cumsum(seg_len)];
    total_len = cum_len(end);

    if total_len < max_spacing
        return;
    end

    samples = 0:max_spacing:total_len;
    if samples(end) < total_len
        samples(end+1) = total_len;
    end

    path_xy = interp1(cum_len, path_xy, samples, 'pchip');
    path_xy(end,:) = path_xy(1,:);
end


function yaw_seq = computeYawFromPath(path_xy, initial_yaw)
    yaw_seq = zeros(size(path_xy,1),1);
    yaw_seq(1) = initial_yaw;
    for idx = 2:size(path_xy,1)
        delta = path_xy(idx,:) - path_xy(idx-1,:);
        if norm(delta) < 1e-6
            yaw_seq(idx) = yaw_seq(idx-1);
        else
            yaw_seq(idx) = atan2(delta(2), delta(1));
        end
    end
end


function [ctrl_points, transition_ctrl_idx, flat_band_idx] = buildTestcaseTrajectory(ctrl_init, gap_z)
    ctrl_points = ctrl_init;
    pattern_start = 3;
    pattern_end = size(ctrl_points,1) - 2;
    if pattern_end >= pattern_start
        transition_ctrl_idx = pattern_start:pattern_end;
    else
        mask = find(abs(ctrl_init(:,3) - gap_z) < 1e-3);
        if numel(mask) >= 2
            transition_ctrl_idx = mask(1):mask(end);
        else
            transition_ctrl_idx = 2:(size(ctrl_init,1)-1);
        end
    end
    flat_band_idx = transition_ctrl_idx;
end


function stats = computeTiltStats(acc, tilt_limit_rad, gravity)
    if isempty(acc)
        stats.angles = [];
        stats.max_tilt = 0;
        stats.max_index = 1;
        stats.max_a_h = 0;
        stats.a_z_at_max = 0;
        stats.horizontal_acc = [];
        stats.vertical_acc = [];
        stats.limit = tilt_limit_rad;
        stats.gravity = gravity;
        stats.exceeds = false;
        return;
    end

    a_h = sqrt(acc(:,1).^2 + acc(:,2).^2);
    a_z = acc(:,3);
    denom = gravity + a_z;
    denom = max(denom, 1e-6);

    angles = atan2(a_h, denom);
    [max_tilt, idx] = max(angles);

    stats.angles = angles;
    stats.max_tilt = max_tilt;
    stats.max_index = idx;
    stats.max_a_h = a_h(idx);
    stats.a_z_at_max = a_z(idx);
    stats.horizontal_acc = a_h;
    stats.vertical_acc = a_z;
    stats.limit = tilt_limit_rad;
    stats.gravity = gravity;
    stats.exceeds = angles > tilt_limit_rad;
end


function pts = removeConsecutiveDuplicates(pts, tol)
    if nargin < 2 || isempty(tol)
        tol = 1e-6;
    end
    if isempty(pts) || size(pts,1) < 2
        return;
    end
    keep = true(size(pts,1),1);
    for i = 2:size(pts,1)
        if norm(pts(i,:) - pts(i-1,:)) < tol
            keep(i) = false;
        end
    end
    pts = pts(keep,:);
end


function traj = snapTrajectoryToWaypoints(traj, waypoints)
    if isempty(traj.pos) || isempty(waypoints) || size(waypoints,1) < 2
        return;
    end
    path = removeConsecutiveDuplicates(waypoints, 1e-5);
    d_path = vecnorm(diff(path,1,1), 2, 2);
    s_path = [0; cumsum(d_path)];
    total_path = s_path(end);
    if total_path < 1e-6
        return;
    end
    if traj.t(end) == traj.t(1)
        s_query = zeros(size(traj.t));
    else
        s_query = (traj.t - traj.t(1)) / (traj.t(end) - traj.t(1));
        s_query = s_query * total_path;
    end
    pos_new = interp1(s_path, path, s_query, 'pchip');
    traj.pos = pos_new;
    traj = recomputeTrajectoryDerivatives(traj);
end


function traj = recomputeTrajectoryDerivatives(traj)
    if isempty(traj.pos)
        return;
    end
    t = traj.t(:);
    N = size(traj.pos,1);
    eps_t = 1e-3;
    vel = zeros(N,3);
    acc = zeros(N,3);
    jerk = zeros(N,3);

    if N >= 2
        vel(1,:) = (traj.pos(2,:) - traj.pos(1,:)) / max(t(2) - t(1), eps_t);
        vel(N,:) = (traj.pos(N,:) - traj.pos(N-1,:)) / max(t(N) - t(N-1), eps_t);
    end
    for i = 2:(N-1)
        dt = t(i+1) - t(i-1);
        if dt == 0
            vel(i,:) = [0 0 0];
        else
            vel(i,:) = (traj.pos(i+1,:) - traj.pos(i-1,:)) / dt;
        end
    end

    if N >= 2
        acc(1,:) = (vel(2,:) - vel(1,:)) / max(t(2) - t(1), eps_t);
        acc(N,:) = (vel(N,:) - vel(N-1,:)) / max(t(N) - t(N-1), eps_t);
    end
    for i = 2:(N-1)
        dt = t(i+1) - t(i-1);
        if dt == 0
            acc(i,:) = [0 0 0];
        else
            acc(i,:) = (vel(i+1,:) - vel(i-1,:)) / dt;
        end
    end

    if N >= 2
        jerk(1,:) = (acc(2,:) - acc(1,:)) / max(t(2) - t(1), eps_t);
        jerk(N,:) = (acc(N,:) - acc(N-1,:)) / max(t(N) - t(N-1), eps_t);
    end
    for i = 2:(N-1)
        dt = t(i+1) - t(i-1);
        if dt == 0
            jerk(i,:) = [0 0 0];
        else
            jerk(i,:) = (acc(i+1,:) - acc(i-1,:)) / dt;
        end
    end

    traj.vel = vel;
    traj.acc = acc;
    traj.jerk = jerk;
end


function [traj, seg_t, t_break] = buildMinimumJerkTrajectory(ctrl_opt, seg_t_guess, v_max, transition_idx, samp_pts, flat_z_idx, flat_z_value)
    if nargin < 5 || isempty(samp_pts)
        samp_pts = 500;
    end
    if nargin < 6
        flat_z_idx = [];
    end
    if nargin < 7
        flat_z_value = [];
    end

    if isempty(flat_z_idx)
        flat_z_idx = [];
    else
        flat_z_idx = flat_z_idx(:).';
        valid_mask = flat_z_idx >= 1 & flat_z_idx <= size(ctrl_opt,1);
        flat_z_idx = flat_z_idx(valid_mask);
    end
    if ~isempty(flat_z_idx) && ~isempty(flat_z_value)
        ctrl_opt(flat_z_idx,3) = flat_z_value;
    end

    eps_t = 1e-3;
    dch = sqrt(sum(diff(ctrl_opt).^2,2));
    if isempty(seg_t_guess)
        speed_seed_ratio = 0.97;
        seg_t = max(dch / max(speed_seed_ratio * v_max, eps_t), eps_t);
    else
        seg_t = max(seg_t_guess, eps_t);
    end

    t_break = [0; cumsum(seg_t)];
    T_total = t_break(end);
    N = size(ctrl_opt,1);
    N_seg = N - 1;

    poly_coeffs = zeros(N_seg, 8, 3);
    vel_ctrl = zeros(N,3);

    if N >= 2
        vel_ctrl(1,:) = (ctrl_opt(2,:) - ctrl_opt(1,:)) / max(t_break(2) - t_break(1), eps_t);
        vel_ctrl(N,:) = (ctrl_opt(N,:) - ctrl_opt(N-1,:)) / max(t_break(N) - t_break(N-1), eps_t);
        for ii = 2:(N-1)
            dtc = t_break(ii+1) - t_break(ii-1);
            dtc = max(dtc, eps_t);
            vel_ctrl(ii,:) = (ctrl_opt(ii+1,:) - ctrl_opt(ii-1,:)) / dtc;
        end
    end

    if nargin >= 4 && ~isempty(transition_idx) && numel(transition_idx) >= 2
        v_start = vel_ctrl(transition_idx(1),:);
        v_end   = vel_ctrl(transition_idx(end),:);
        for ii = 1:numel(transition_idx)
            alpha = (ii-1) / (numel(transition_idx) - 1);
            vel_ctrl(transition_idx(ii),:) = (1 - alpha) * v_start + alpha * v_end;
        end
    end

    if ~isempty(flat_z_idx)
        vel_ctrl(flat_z_idx,3) = 0;
    end

    for k = 1:N_seg
        t0 = t_break(k);
        tf = t_break(k+1);

        p0 = ctrl_opt(k,:);
        pf = ctrl_opt(k+1,:);
        v0 = vel_ctrl(k,:);
        vf = vel_ctrl(k+1,:);
        a0 = zeros(1,3);
        af = zeros(1,3);

        T = tf - t0;
        M = [...
            1 0 0 0 0 0 0 0;
            0 1 0 0 0 0 0 0;
            0 0 2 0 0 0 0 0;
            1 T T^2 T^3 T^4 T^5 T^6 T^7;
            0 1 2*T 3*T^2 4*T^3 5*T^4 6*T^5 7*T^6;
            0 0 2 6*T 12*T^2 20*T^3 30*T^4 42*T^5;
            0 0 0 6 0 0 0 0;
            0 0 0 6 24*T 60*T^2 120*T^3 210*T^4];

        for dim = 1:3
            b = [p0(dim); v0(dim); a0(dim); pf(dim); vf(dim); af(dim); 0; 0];
            coeffs = M\b;
            poly_coeffs(k,:,dim) = coeffs.';
        end
    end

    t_dense = linspace(0, T_total, samp_pts);
    traj.pos = zeros(samp_pts,3);

    for i = 1:samp_pts
        t_curr = t_dense(i);
        seg_idx = find(t_curr >= t_break(1:end-1) & t_curr < t_break(2:end), 1);
        if isempty(seg_idx)
            seg_idx = N_seg;
        end

        tau = t_curr - t_break(seg_idx);
        Tseg = t_break(seg_idx+1) - t_break(seg_idx);
        tau = max(0, min(tau, Tseg));

        for dim = 1:3
            c = poly_coeffs(seg_idx,:,dim);
            traj.pos(i,dim) = polyval(flip(c), tau);
        end
    end

    if any(isnan(traj.pos(:)))
        warning('traj.pos contains NaN values. Check polynomial solves or time segmentation.');
    end

    traj.t = t_dense;
    t = traj.t(:);
    M = size(traj.pos,1);

    traj.vel  = zeros(M,3);
    traj.acc  = zeros(M,3);
    traj.jerk = zeros(M,3);

    if M >= 2
        traj.vel(1,:) = (traj.pos(2,:) - traj.pos(1,:)) / max(t(2) - t(1), eps_t);
        traj.vel(M,:) = (traj.pos(M,:) - traj.pos(M-1,:)) / max(t(M) - t(M-1), eps_t);
    end

    for i = 2:(M-1)
        dt_c = t(i+1) - t(i-1);
        if dt_c == 0
            traj.vel(i,:) = [0 0 0];
        else
            traj.vel(i,:) = (traj.pos(i+1,:) - traj.pos(i-1,:)) / dt_c;
        end
    end

    if M >= 2
        traj.acc(1,:) = (traj.vel(2,:) - traj.vel(1,:)) / max(t(2) - t(1), eps_t);
        traj.acc(M,:) = (traj.vel(M,:) - traj.vel(M-1,:)) / max(t(M) - t(M-1), eps_t);
    end
    for i = 2:(M-1)
        dt_c = t(i+1) - t(i-1);
        if dt_c == 0
            traj.acc(i,:) = [0 0 0];
        else
            traj.acc(i,:) = (traj.vel(i+1,:) - traj.vel(i-1,:)) / dt_c;
        end
    end

    if M >= 2
        traj.jerk(1,:) = (traj.acc(2,:) - traj.acc(1,:)) / max(t(2) - t(1), eps_t);
        traj.jerk(M,:) = (traj.acc(M,:) - traj.acc(M-1,:)) / max(t(M) - t(M-1), eps_t);
    end
    for i = 2:(M-1)
        dt_c = t(i+1) - t(i-1);
        if dt_c == 0
            traj.jerk(i,:) = [0 0 0];
        else
            traj.jerk(i,:) = (traj.acc(i+1,:) - traj.acc(i-1,:)) / dt_c;
        end
    end
end


function idx = world2grid3D(pt, xgv, ygv, zgv)
    % pt = [x,y,z] world coords
    % Find nearest grid indices along x, y, z
    [~, ix] = min(abs(xgv - pt(1)));  % x
    [~, iy] = min(abs(ygv - pt(2)));  % y
    [~, iz] = min(abs(zgv - pt(3)));  % z 
    
    % Return as [ix, iy, iz] for 3D occupancy grid
    idx = [ix, iy, iz];
end


function ang = wrapToPi_custom(theta)
    ang = mod(theta + pi, 2*pi) - pi;
end


function enu = lla2enu_custom(lla, lla_ref)
    lla = ensureRowMatrix(lla);
    lla_ref = ensureRowMatrix(lla_ref);
    ecef_ref = lla2ecef_custom(lla_ref);
    ecef = lla2ecef_custom(lla);
    enu = ecef2enu_custom(ecef, ecef_ref, lla_ref);
end


function lla = enu2lla_custom(enu, lla_ref)
    enu = ensureRowMatrix(enu);
    lla_ref = ensureRowMatrix(lla_ref);
    ecef_ref = lla2ecef_custom(lla_ref);
    ecef = enu2ecef_custom(enu, ecef_ref, lla_ref);
    lla = ecef2lla_custom(ecef);
end


function ecef = enu2ecef_custom(enu, ecef_ref, lla_ref)
    lat0 = deg2rad(lla_ref(1,1));
    lon0 = deg2rad(lla_ref(1,2));

    R = [ -sin(lon0),              cos(lon0),             0;
          -sin(lat0)*cos(lon0),   -sin(lat0)*sin(lon0),   cos(lat0);
           cos(lat0)*cos(lon0),    cos(lat0)*sin(lon0),   sin(lat0) ];

    ecef = (R.' * enu.').';
    ecef = ecef + ecef_ref;
end


function enu = ecef2enu_custom(ecef, ecef_ref, lla_ref)
    lat0 = deg2rad(lla_ref(1,1));
    lon0 = deg2rad(lla_ref(1,2));

    R = [ -sin(lon0),              cos(lon0),             0;
          -sin(lat0)*cos(lon0),   -sin(lat0)*sin(lon0),   cos(lat0);
           cos(lat0)*cos(lon0),    cos(lat0)*sin(lon0),   sin(lat0) ];

    diff = ecef - ecef_ref;
    enu = (R * diff.').';
end


function ecef = lla2ecef_custom(lla)
    lla = ensureRowMatrix(lla);
    lat = deg2rad(lla(:,1));
    lon = deg2rad(lla(:,2));
    alt = lla(:,3);

    a = 6378137.0;                 % WGS84 semi-major axis (m)
    e2 = 6.69437999014e-3;         % WGS84 first eccentricity squared

    N = a ./ sqrt(1 - e2 * sin(lat).^2);

    x = (N + alt) .* cos(lat) .* cos(lon);
    y = (N + alt) .* cos(lat) .* sin(lon);
    z = (N .* (1 - e2) + alt) .* sin(lat);

    ecef = [x, y, z];
end


function lla = ecef2lla_custom(ecef)
    ecef = ensureRowMatrix(ecef);
    x = ecef(:,1);
    y = ecef(:,2);
    z = ecef(:,3);

    a = 6378137.0;
    e2 = 6.69437999014e-3;
    b = a * sqrt(1 - e2);
    ep2 = (a^2 - b^2) / b^2;

    lon = atan2(y, x);
    p = sqrt(x.^2 + y.^2);
    th = atan2(a * z, b * p);
    lat = atan2(z + ep2 * b * sin(th).^3, p - e2 * a * cos(th).^3);
    N = a ./ sqrt(1 - e2 * sin(lat).^2);
    alt = p ./ cos(lat) - N;

    lla = [rad2deg(lat), rad2deg(lon), alt];
end


function mat = ensureRowMatrix(val)
    if isvector(val)
        mat = reshape(val, 1, []);
    else
        mat = val;
    end
end


function writeWaypointCSV(filepath, waypoint_table)
    fid = fopen(filepath, 'w');
    if fid == -1
        error('Unable to open waypoint file for writing: %s', filepath);
    end
    cleaner = onCleanup(@() fclose(fid));
    fprintf(fid, 'seq,lat,lon,alt,yaw,speed\n');
    for ii = 1:height(waypoint_table)
        fprintf(fid, '%d,%.6f,%.6f,%.3f,%.2f,%.3f\n', ...
            waypoint_table.seq(ii), ...
            waypoint_table.lat(ii), ...
            waypoint_table.lon(ii), ...
            waypoint_table.alt(ii), ...
            waypoint_table.yaw(ii), ...
            waypoint_table.speed(ii));
    end
end
