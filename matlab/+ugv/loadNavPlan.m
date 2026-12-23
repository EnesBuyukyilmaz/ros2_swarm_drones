function plan = loadNavPlan(jsonFile)
%LOADNAVPLAN Nav2 nav_msgs/Path kaydini (tools/record_plan.py) okur.
%
%   plan = ugv.loadNavPlan('data/plan_latest.json')
%
%   plan.P        3 x K konumlar [m], map frame (ENU: x dogu, y kuzey)
%   plan.yaw      1 x K yon [rad] (NavFn bu alani doldurmaz, hepsi 0 gelir)
%   plan.stamp    header.stamp [s, sim zamani]
%   plan.frameId  header.frame_id ('map' olmali)
%   plan.length   toplam yol uzunlugu [m]

if nargin < 1
    jsonFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'plan_latest.json');
end

raw = jsondecode(fileread(jsonFile));
assert(~isempty(raw.poses), 'loadNavPlan:empty', 'Kayitta poz yok: %s', jsonFile);

% jsondecode ayni uzunluktaki [x y z yaw] listelerini K x 4 matrise cevirir
poses = raw.poses;
plan.P       = poses(:, 1:3)';
plan.yaw     = poses(:, 4)';
plan.stamp   = raw.stamp;
plan.frameId = raw.frame_id;
plan.length  = sum(vecnorm(diff(plan.P(1:2, :), 1, 2)));
end
