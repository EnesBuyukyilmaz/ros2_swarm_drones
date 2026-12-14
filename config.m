function cfg = config()
%CONFIG Central parameter file for the UAV-UGV rendezvous project.
%   Every module reads its numbers from this struct; nothing is
%   hardcoded elsewhere. Change an experiment here, not in the code.

%% General ---------------------------------------------------------------
cfg.nDim = 3;                       % spatial dimension (2 or 3)

%% UGV: path and constant-speed motion ------------------------------------
% Columns are waypoints [m]. Ground vehicle stays in the z = 0 plane.
cfg.ugv.waypoints = [  0    0   0;
                      10    2   0;
                      18   10   0;
                      22   22   0;
                      30   28   0;
                      42   30   0 ]';     % -> 3 x m

cfg.ugv.speed  = 2.0;               % constant speed V [m/s]
cfg.ugv.sGrid  = 2000;              % arc-length refit resolution
cfg.ugv.closed = false;             % open path (clamped at the ends)

%% UAV: dynamics limits and initial state ---------------------------------
cfg.uav.vMax = 5.0;                 % max speed [m/s]
cfg.uav.aMax = 3.0;                 % max acceleration [m/s^2]
% Vertical speed limits (z up). PX4 defaults: MPC_Z_VEL_MAX_UP = 3.0,
% MPC_Z_VEL_MAX_DN = 1.5. A plan above these makes PX4 saturate and lag.
cfg.uav.vzUpMax   = 3.0;            % max climb rate  [m/s]
cfg.uav.vzDownMax = 1.5;            % max descent rate [m/s]
cfg.uav.p0   = [40; -25; 15];      % initial position [m]
cfg.uav.v0   = [  0;   0;  0];      % initial velocity [m/s]

%% Gazebo / ROS: UGV relative localization from AprilTag ------------------
% map frame origin (navsat datum = Gazebo spherical_coordinates)
cfg.est.datumLat  = 37.412173071650805;
cfg.est.datumLon  = -121.998878727967;
% Camera (gimbal held at nadir, yaw locked to body) relative to the drone
% reference point, body FLU [m]
cfg.est.camMount  = [0.041; 0; 0.098];
% Landing pad relative to UGV base_link, UGV FLU [m] (from TF)
cfg.est.padOffset = [0.08; 0; 0.651];
% tag x-axis yaw minus UGV yaw [rad] (measured 179.6 deg)
cfg.est.tagYawOffset = pi;
% UGV speed per Nav2 controller (not landing / landing)
cfg.est.ugvSpeed = struct('FollowPath', 1.0, 'FollowPathPrecise', 0.5);

%% Planner ----------------------------------------------------------------
cfg.plan.N        = 20;             % collocation intervals
cfg.plan.wEffort  = 1e-3;           % control effort weight w
cfg.plan.tfMin    = 0.2;            % lower bound on time-to-go [s]
cfg.plan.dtReplan = 0.25;           % replanning period [s]
cfg.plan.dtSim    = 0.01;           % plant integration step [s]

%% Gazebo / PX4: live landing server (landing_server.m) -------------------
cfg.landing.rate         = 10;      % replanning rate [Hz]
cfg.landing.N            = 8;       % collocation intervals (real-time)
cfg.landing.targetHeight = 1.0;     % rendezvous point above the pad [m]. = drone_mission
                                    % final_align_height: the trajectory already ends where the
                                    % drone aligns on the (small) tag before PX4 Land, so it does not
                                    % climb 0.5 -> 1.0 m at the end (0.5 m was at the small tag's
                                    % minimum detection range)
cfg.landing.ugvSpeed     = 0.5;     % fallback UGV speed if no controller_selector seen [m/s]
                                    % (normally from cfg.est.ugvSpeed by Nav2 controller)
cfg.landing.speedWindow  = 0.5;     % UGV speed measured over this window from odometry [s];
                                    % used speed = min(nominal, measured)
cfg.landing.minSpeed     = 0.02;    % floor so ugv.NavPath stays valid when the UGV stops [m/s]
cfg.landing.tfMin        = 1.0;     % rendezvous never closer than this [s]. With 0.2 s the
                                    % problem degenerates after catching up (0.6-2.3 s solves);
                                    % 1 s keeps it a smooth "fly with the pad" plan.
cfg.landing.maxSolveTime = 0.3;     % slower solve => plan is stale, not published [s]
cfg.landing.tagMaxAge    = 0.5;     % older tag => "not visible", no new plan [s]
                                    % (measured tag ages 0.30-0.36 s were common)
cfg.landing.minRemaining = 1.0;     % skip planning when less UGV path is left [m]
% UGV path sanity: Nav2 may not republish /plan (e.g. the same goal sent
% again), leaving an old path. No plan if the UGV is farther than maxLateral
% from it or (above dirCheckSpeed) drives against its direction.
cfg.landing.maxLateral    = 2.0;    % [m]
cfg.landing.dirCheckSpeed = 0.2;    % [m/s]
% Final approach: once drone-pad < finalDistance, the end point of the last
% sent plan is the rendezvous. MATLAB publishes it (/landing/rendezvous, drone
% local ENU) and where the UGV must stop for its pad to be under it
% (/landing/ugv_stop, map, base_link), then stops planning and only publishes
% the tag-measured pad (/landing/pad). drone_mission stops the UGV, aligns
% the drone over the pad, lands with PX4 Land and releases the UGV.
cfg.landing.finalDistance = 1.5;    % [m] drone-pad; = targetHeight + 0.5 (final starts ~0.5 m
                                    % before the rendezvous point, as with 0.5 / 1.0 before)
% Synchronised stop: the final plan's target brakes at finalDecel to a stop
% (ugv.BrakingPath), so its terminal velocity is 0 and its end is the stop
% point. /landing/ugv_brake [t0 v0 a] lets drone_mission command the UGV
% the same speed profile v(t) = v0 - a (t - t0).
cfg.landing.finalDecel = 0.5;       % [m/s^2] (A200 limit 1.0)
cfg.landing.solver = struct( ...    % measured: ~20-50 ms per warm solve, < 1 cm
    'constraintTol', 1e-2, 'optimalityTol', 1e-2, 'stepTol', 1e-6, ...
    'coldMaxIter', 300, 'warmMaxIter', 8, 'warmMaxFunEvals', 60, ...
    'stopViolation', 1e-2);
cfg.landing.accept = struct('maxIneqViol', 0.05, 'termPosErr', 0.01, 'maxDefect', 0.1);
cfg.landing.topics = struct( ...
    'active',     '/landing/active', ...
    'droneState', '/landing/drone_state', ...
    'px4Ref',     '/landing/px4_ref', ...
    'ugvPlan',    '/landing/ugv_plan', ...
    'trajectory', '/landing/trajectory', ...
    'ugvOdom',    '/a200_0000/odometry/global', ...
    'controller', '/a200_0000/controller_selector', ...
    'tf',         '/tf', ...
    'rendezvous', '/landing/rendezvous', ...
    'ugvStop',    '/landing/ugv_stop', ...
    'pad',        '/landing/pad', ...
    'ugvBrake',   '/landing/ugv_brake');

%% Swarm formation simulation (main_formation.m) -------------------------
% Mirrors what will run in Gazebo: one formation agent per drone (the
% C++ formation_agent node) + PX4's velocity loop.
%   Agent  : from its neighbours' messages computes a velocity setpoint and an
%            acceleration feedforward for PX4 (offboard velocity mode).
%            Leader: tracks a waypoint route. Follower: target = average of its
%            neighbours' formation-corrected states + own slot offset.
%            Safety: each follower filters its own velocity (CBF, small QP);
%            the leader never yields.
%   Network: a drone shares its state only with its graph neighbours (and,
%            for collision avoidance, with drones within cbfRange), one
%            control period late.
%   PX4    : velocity PI loop with PX4 default gains, tilt limit, and a
%            first-order acceleration lag (px4Tau, to be measured in Gazebo).
cfg.formation.N            = 3;
cfg.formation.leader       = 1;             % index of the leader drone
cfg.formation.graph        = 'line';        % 'line': 1-2-3 (drone 3 hears the leader only via 2)
                                            % 'ring' | 'complete'
cfg.formation.waypoints    = [0 60 60 10;   % leader route, x (east) [m]
                              0  0 40 40];  %              y (north) [m]
cfg.formation.cornerRadius = 12;            % route corners rounded with arcs of this radius [m]
cfg.formation.leaderSpeed  = 2.0;           % [m/s]
cfg.formation.rampTime     = 3;             % leader speeds up from 0 over this time [s]
cfg.formation.altitude     = 30;            % flight height [m] (Gazebo: baylands agaclari <= 27 m)
cfg.formation.spacing      = 5;             % slot spacing [m]
cfg.formation.shapes       = {'V', 'line'}; % first shape, then switch to the second
cfg.formation.switchTime   = 36;            % [s]; inf = no switch
cfg.formation.reassign     = true;          % new slots by Hungarian assignment at the switch;
                                            % false = followers keep their order
cfg.formation.kpos         = 0.95;          % agent position gain [1/s] (= PX4 MPC_XY_P)
cfg.formation.vMax         = 5;             % agent velocity command limit [m/s]
cfg.formation.px4VelP      = [1.8 1.8 4.0]; % PX4 MPC_XY_VEL_P_ACC (x, y), MPC_Z_VEL_P_ACC
cfg.formation.px4VelI      = [0.4 0.4 2.0]; % PX4 MPC_XY_VEL_I_ACC, MPC_Z_VEL_I_ACC
cfg.formation.px4TiltMax   = 45;            % PX4 MPC_TILTMAX_AIR [deg]
cfg.formation.px4Tau       = 0.2;           % PX4 acceleration response lag [s] (assumed)
cfg.formation.dt           = 0.02;          % control period, as drone_mission [s]
cfg.formation.T            = 80;            % simulated time, capped at the route end [s]
cfg.formation.Ds           = 2.5;           % minimum separation (CBF) [m]
cfg.formation.cbfGamma     = 1.0;           % CBF: how fast a pair may approach the limit [1/s]
cfg.formation.cbfRange     = 12;            % drones closer than this are checked [m]
cfg.formation.initSpread   = 8;             % followers start (hovering) within +-this of the leader [m]
cfg.formation.initMinSep   = 4;             % [m]
cfg.formation.seed         = 3;             % random start positions

%% Simulation / replanning loop (Step 6) ----------------------------------
cfg.sim.tMax         = 60;          % hard safety stop [s]
cfg.sim.posTol       = 0.05;        % touchdown position tolerance [m]
cfg.sim.velTol       = 0.20;        % touchdown velocity tolerance [m/s]
cfg.sim.terminalHold = 0.20;        % stop replanning below this t_go [s]
cfg.sim.disturbance  = @(t, x) zeros(cfg.nDim, 1);   % wind hook (accel)

% Standing feasibility assumptions (checked in tests / planner):
%   cfg.uav.vMax > cfg.ugv.speed
%   cfg.uav.aMax > kappa_max * cfg.ugv.speed^2
end
