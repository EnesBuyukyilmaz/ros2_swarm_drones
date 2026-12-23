function guess = shiftGuess(prev, dt, N, tfMin)
%SHIFTGUESS Onceki cozumu dt kadar ileri kaydirip sicak baslangic yapar.
%   prev.t0 = 0 (plan ani). Kalan sure tfMin'in altindaysa bos doner
%   (soguk baslangic kullanilir).

guess = [];
if isempty(prev), return; end
tfNew = prev.tf - dt;
if tfNew <= tfMin || dt < 0, return; end
tq = min(max(dt + tfNew * (0:N) / N, prev.tNodes(1)), prev.tNodes(end));
guess = struct('X', interp1(prev.tNodes', prev.X', tq(:))', ...
               'U', interp1(prev.tNodes', prev.U', tq(:))', ...
               'tf', tfNew);
end
