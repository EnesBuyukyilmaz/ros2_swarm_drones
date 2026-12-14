%PLOT_NAV_PLAN  Gazebo'daki UGV yolunu (Nav2 /a200_0000/plan) map frame'inde cizer.
%
%   Once yolu kaydet (ROS tarafinda):
%       python3 tools/record_plan.py --goal 480 -144.3
%   Sonra bu script'i calistir. Cikti: nav_plan.png (harita ustunde),
%   nav_plan_xyz.png (map frame x, y, z eksenlerinde)

clear; clc; close all;
root = fileparts(mfilename('fullpath'));
addpath(root);

plan = ugv.loadNavPlan(fullfile(root, 'data', 'plan_latest.json'));
map  = viz.loadOccupancyMap();          % ~/ros2_swarm_drones_ws/.../baylands_roads.yaml

fprintf('yol: %d poz, %.1f m, frame=%s, stamp=%.2f s\n', ...
        size(plan.P, 2), plan.length, plan.frameId, plan.stamp);
fprintf('harita: %d x %d hucre, %.2f m, origin [%.1f %.1f]\n', ...
        numel(map.x), numel(map.y), map.resolution, map.origin(1:2));

% kontrol: yolun her noktasi haritada serbest hucreye dusmeli
col = round((plan.P(1, :) - map.origin(1)) / map.resolution + 0.5);
row = round((plan.P(2, :) - map.origin(2)) / map.resolution + 0.5);
onRoad = map.free(sub2ind(size(map.free), row, col));
fprintf('yol uzerindeki noktalarin %%%.1f''i serbest hucrede\n', 100 * mean(onRoad));

fig = figure('Name', 'Nav2 plan', 'Position', [60 60 1500 650], 'Color', 'w');
tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
viz.plotNavPlan(plan, map, 'Parent', nexttile);
viz.plotNavPlan(plan, map, 'Parent', nexttile, 'Margin', 15);
exportgraphics(fig, fullfile(root, 'nav_plan.png'), 'Resolution', 110);

% map frame'inin x, y, z eksenlerinde
figXYZ = viz.plotNavPlanXYZ(plan);
exportgraphics(figXYZ, fullfile(root, 'nav_plan_xyz.png'), 'Resolution', 110);
