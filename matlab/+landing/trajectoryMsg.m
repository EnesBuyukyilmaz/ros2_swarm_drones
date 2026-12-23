function msg = trajectoryMsg(sol, stamp, frameId)
%TRAJECTORYMSG Optimizer cozumunu trajectory_msgs/MultiDOFJointTrajectory'ye cevirir.
%
%   header.stamp     = plan ani (drone durumunun sim zamani damgasi)
%   points(k)        : transforms.translation = konum, velocities.linear = hiz,
%                      accelerations.linear = kontrol (ivme), hepsi PX4 yerel ENU
%   time_from_start  = plan anina gore dugum zamani
%   drone_mission bu dugumleri zamanda enterpole edip PX4'e (NED) gonderir.

% ros2message her cagrida yavas (~100 ms); sablonlar bir kez kurulur.
persistent M0 pt tr tw st du
if isempty(M0)
    M0 = ros2message('trajectory_msgs/MultiDOFJointTrajectory');
    pt = ros2message('trajectory_msgs/MultiDOFJointTrajectoryPoint');
    tr = ros2message('geometry_msgs/Transform');
    tw = ros2message('geometry_msgs/Twist');
    st = ros2message('builtin_interfaces/Time');
    du = ros2message('builtin_interfaces/Duration');
    tr.rotation.w = 1;
end

msg = M0;
msg.header.stamp = toTime(st, stamp);
msg.header.frame_id = frameId;
msg.joint_names = {'x500'};

K = size(sol.X, 2);
pts = repmat(pt, 1, K);
for k = 1:K
    p = tr;  p.translation.x = sol.X(1, k);  p.translation.y = sol.X(2, k);  p.translation.z = sol.X(3, k);
    v = tw;  v.linear.x = sol.X(4, k);  v.linear.y = sol.X(5, k);  v.linear.z = sol.X(6, k);
    a = tw;  a.linear.x = sol.U(1, k);  a.linear.y = sol.U(2, k);  a.linear.z = sol.U(3, k);
    pts(k).transforms = p;
    pts(k).velocities = v;
    pts(k).accelerations = a;
    pts(k).time_from_start = toTime(du, sol.tNodes(k) - sol.t0);
end
msg.points = pts;
end

function m = toTime(m, t)
% builtin_interfaces/Time ya da Duration: sec + nanosec
m.sec = int32(floor(t));
m.nanosec = uint32(min(round((t - floor(t)) * 1e9), 999999999));
end
