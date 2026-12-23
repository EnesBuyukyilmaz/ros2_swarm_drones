function slotOf = assignSlots(P, R)
%ASSIGNSLOTS Hangi drone hangi slota: toplam kare mesafeyi en aza indiren atama.
%
%   slotOf = formation.assignSlots(P, R)
%
%   P  3 x N drone konumlari, R  3 x N slot konumlari (ayni anda, ayni frame)
%   slotOf(i) = drone i'nin slotu. Macar algoritmasi (MATLAB matchpairs).
%   Kare mesafe uzun yollari daha cok cezalandirir; duz cizgi yollarin
%   kesismesini de dogal olarak onler.

N = size(P, 2);
C = zeros(N);
for i = 1:N
    C(i, :) = sum((R - P(:, i)).^2, 1);
end
pairs = matchpairs(C, 1e9);
slotOf = zeros(1, N);
slotOf(pairs(:, 1)) = pairs(:, 2);
end
