function [relNed, yawTagNed] = tagToNed(tOpt, qOpt, headingNed, camMount)
%TAGTONED AprilTag olcumunu drone'dan pad'e NED vektorune cevirir.
%
%   [relNed, yawTagNed] = est.tagToNed(tOpt, qOpt, headingNed, camMount)
%
%   tOpt       3x1  /tf camera_link -> landing_pad_link (icerik OPTIK frame'de:
%                   x goruntude sag, y goruntude asagi, z lensten ileri)
%   qOpt       1x4  ayni transformun rotasyonu [w x y z] (bos verilebilir)
%   headingNed      drone heading [rad], PX4: 0 = kuzey, saat yonu pozitif
%   camMount   3x1  kameranin drone referans noktasina gore yeri, govde FLU [m]
%
%   relNed     3x1  drone -> pad vektoru, NED [m] (D pozitif = pad asagida)
%   yawTagNed       tag x ekseninin yonu, NED heading [rad] (qOpt bossa NaN)
%
%   Zincir (gimbal kamerayi nadirde tutar: roll/pitch dengelenir, yaw
%   govdeye kilitli; bu yuzden govdeden dunyaya sadece heading yeter):
%     optik --R_cam_opt--> kamera FLU --Ry(+90)--> yatay govde FLU
%           --FLU->FRD--> yatay govde FRD --Rz(heading)--> NED

R_cam_opt = [0 0 1; -1 0 0; 0 -1 0];      % z_opt = ileri, x_opt = sag, y_opt = asagi
R_body_cam = [0 0 1; 0 1 0; -1 0 0];      % Ry(+90): kameranin ilerisi = govdenin asagisi
R_frd_flu = diag([1 -1 -1]);
c = cos(headingNed);  s = sin(headingNed);
R_ned_frd = [c -s 0; s c 0; 0 0 1];

R_ned_opt = R_ned_frd * R_frd_flu * R_body_cam * R_cam_opt;
relNed = R_ned_opt * tOpt(:) + R_ned_frd * R_frd_flu * camMount(:);

yawTagNed = NaN;
if nargin >= 2 && ~isempty(qOpt)
    w = qOpt(1); x = qOpt(2); y = qOpt(3); z = qOpt(4);
    R_opt_tag = [1-2*(y^2+z^2), 2*(x*y-z*w),   2*(x*z+y*w);
                 2*(x*y+z*w),   1-2*(x^2+z^2), 2*(y*z-x*w);
                 2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x^2+y^2)];
    xTag = R_ned_opt * R_opt_tag(:, 1);   % tag x ekseni, NED
    yawTagNed = atan2(xTag(2), xTag(1));  % kuzeyden doguya
end
end
