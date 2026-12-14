function D = shapeOffsets(name, N, s)
%SHAPEOFFSETS Formasyon slotlari, UGV govde frame'inde (x ileri, y sol) [m].
%
%   D = formation.shapeOffsets('V', 5, 5)   % 3 x N, z = 0
%
%   'V'      : uc UGV'nin ustunde, kollar geriye ve yanlara acilir
%   'line'   : UGV'ye dik, yan yana (sola-saga simetrik)
%   'column' : UGV'nin arkasinda tek sira
%   'circle' : UGV merkezli cember, komsular arasi s

D = zeros(3, N);
switch lower(name)
    case 'v'
        for k = 2:N
            a = floor(k / 2);                 % kol uzerindeki sira
            side = 1 - 2 * mod(k, 2);         % 2,4,.. sol (+y); 3,5,.. sag (-y)
            D(1:2, k) = [-a * s; side * a * s];
        end
    case 'line'
        D(2, :) = ((N + 1) / 2 - (1:N)) * s;
    case 'column'
        D(1, :) = -((1:N) - 1) * s;
    case 'circle'
        R = s / (2 * sin(pi / N));
        th = 2 * pi * ((1:N) - 1) / N;
        D(1:2, :) = R * [cos(th); sin(th)];
    otherwise
        error('formation:shape', 'Bilinmeyen sekil: %s', name);
end
end
