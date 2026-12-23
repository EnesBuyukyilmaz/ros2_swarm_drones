function g = buildGraph(N, type, leader)
%BUILDGRAPH Drone'lar arasi iletisim grafi, Laplacian ve lidere gore matrisler.
%
%   g = formation.buildGraph(5, 'wing', 1)    % 'wing' | 'line' | 'ring' | 'complete'
%
%   g.A          komsuluk (i, j'yi goruyorsa 1), yonsuz
%   g.D          derece (kosegende komsu sayisi)
%   g.L          Laplacian = D - A (lider dahil butun drone'lar)
%   g.leader     liderin numarasi
%   g.followers  takipcilerin numaralari
%   g.G          takipciler icin: kosegende 1 = o takipci liderin komsusu
%                (liderin konumunu dogrudan gorur)
%   g.M          takipcilerin matrisi = L'den liderin satiri ve sutunu silinmis hali
%                (= takipcilerin kendi aralarindaki Laplacian + G)
%   g.hops       her drone'un lidere kac adim uzakta oldugu (lider 0)
%   g.parents    her takipcinin formasyon icin dinledigi komsulari: lidere bir adim
%                daha yakin olanlar (liderden cikan yonlu yayilan agac)
%   g.Ap         yonlu dinleme matrisi: Ap(i, j) = 1 -> i, j'yi dinliyor
%   g.edges      E x 2 kenar listesi (cizim icin)

A = zeros(N);
switch lower(type)
    case 'wing'
        % V kanatlari (formation.launch.py ile ayni): takipciler numara sirasiyla slot 2..N;
        % slot 2 ve 3 liderin yaninda, slot k (k >= 4) ayni kanatta slot k-2'nin arkasinda
        order = [leader, setdiff(1:N, leader)];          % order(s) = slot s'teki drone
        for s = 2:N
            if s <= 3, j = order(1); else, j = order(s - 2); end
            A(order(s), j) = 1;  A(j, order(s)) = 1;
        end
    case 'ring'
        for i = 1:N
            j = mod(i, N) + 1;
            A(i, j) = 1;  A(j, i) = 1;
        end
    case 'line'
        for i = 1:N-1
            A(i, i+1) = 1;  A(i+1, i) = 1;
        end
    case 'complete'
        A = ones(N) - eye(N);
    otherwise
        error('formation:graph', 'Bilinmeyen graf: %s', type);
end
g.type = type;
g.A = A;
g.D = diag(sum(A, 2));
g.L = g.D - A;

g.leader = leader;
g.followers = setdiff(1:N, leader);
F = g.followers;
g.G = diag(A(F, leader));
g.M = g.L(F, F);

% lidere uzaklik (adim sayisi): genislik oncelikli arama
g.hops = inf(1, N);
g.hops(leader) = 0;
frontier = leader;
while ~isempty(frontier)
    nxt = [];
    for i = frontier
        for j = find(A(i, :))
            if isinf(g.hops(j))
                g.hops(j) = g.hops(i) + 1;
                nxt(end+1) = j; %#ok<AGROW>
            end
        end
    end
    frontier = nxt;
end

% formasyon icin dinlenen komsular: lidere bir adim daha yakin olanlar
g.parents = cell(1, N);
g.Ap = zeros(N);
for i = F
    g.parents{i} = find(A(i, :) & g.hops == g.hops(i) - 1);
    g.Ap(i, g.parents{i}) = 1;
end

[r, c] = find(triu(A));
g.edges = [r c];
end
