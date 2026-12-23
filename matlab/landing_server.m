%LANDING_SERVER  Canli otonom inis planlayicisini baslatir (ROS Toolbox gerekir).
%
%   ROS tarafinda drone_mission calisirken MATLAB'da:
%       landing_server            % Ctrl+C ile durur
%   Iniş, /drone_command'a 'otonom_inis' gonderilince baslar:
%       ros2 topic pub --once /drone_command std_msgs/msg/String "{data: otonom_inis}"
%
%   Ayarlar: config.m -> cfg.landing (hiz, N, hedef yukseklik, cozucu).
%   Akis ve topic'ler: help landing.runServer

addpath(fileparts(mfilename('fullpath')));
landing.runServer();
