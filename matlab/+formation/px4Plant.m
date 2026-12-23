function s = px4Plant(s, cmd, dt, P)
%PX4PLANT PX4 hiz dongusu + drone tepkisi (offboard hiz modunun basit modeli).
%
%   s = formation.px4Plant(s, cmd, dt, P)
%
%   s    durum: p, v, a (gercek ivme), iErr (hiz hatasinin integrali) [3x1]
%   cmd  agent'tan: vel (hiz setpoint'i), acc (ivme ileri beslemesi) [3x1]
%   P    px4VelP, px4VelI (x, y, z kazanclari), px4TiltMax [deg], px4Tau [s]
%
%   PX4 (MulticopterPositionControl, hiz kismi):
%       a_istenen = acc + Kp (vel - v) + Ki * integral(vel - v)
%   yatayda egim siniri (|a_yatay| <= g tan(tiltMax)), dikeyde itki siniri.
%   Drone istenen ivmeyi aninda degil, birinci dereceden gecikmeyle yapar:
%       a' = (a_istenen - a) / tau
%   PX4'un D terimi (0.2) ve itki-egim ayrintilari ihmal edildi.

g = 9.81;
e = cmd.vel - s.v;
s.iErr = min(max(s.iErr + e * dt, -3), 3);                      % integral siniri
aCmd = cmd.acc + P.px4VelP(:) .* e + P.px4VelI(:) .* s.iErr;

aH = norm(aCmd(1:2));  aHmax = g * tand(P.px4TiltMax);
if aH > aHmax, aCmd(1:2) = aCmd(1:2) * (aHmax / aH); end
aCmd(3) = min(max(aCmd(3), -0.8 * g), g);

s.a = s.a + dt * (aCmd - s.a) / P.px4Tau;
s.v = s.v + dt * s.a;
s.p = s.p + dt * s.v;
end
