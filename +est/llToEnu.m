function [east, north] = llToEnu(lat, lon, lat0, lon0)
%LLTOENU Lat/lon -> (lat0, lon0) noktasina gore yerel dogu/kuzey [m].
%   Duzlemsel WGS-84 yaklasimi; birkac km icinde cm hassasiyet. ROS
%   tarafindaki gps_to_xy.py ve droneTfPublisher ile ayni matematik.

a  = 6378137.0;
f  = 1 / 298.257223563;
e2 = f * (2 - f);
s0 = sind(lat0);
den = 1 - e2 * s0^2;
rMeridian = a * (1 - e2) / den^1.5;
rNormal   = a / sqrt(den);
north = deg2rad(lat - lat0) * rMeridian;
east  = deg2rad(lon - lon0) * rNormal * cosd(lat0);
end
