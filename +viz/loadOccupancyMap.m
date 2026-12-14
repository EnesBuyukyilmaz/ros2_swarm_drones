function map = loadOccupancyMap(yamlFile)
%LOADOCCUPANCYMAP map_server formatindaki (.yaml + .pgm) haritayi okur.
%
%   map = viz.loadOccupancyMap('.../maps/baylands_roads.yaml')
%
%   map.free        H x W logical, satir 1 = en kucuk y (alt), yani
%                   image(map.x, map.y, ...) ile 'axis xy' altinda dogru durur
%   map.x, map.y    hucre merkezlerinin map frame koordinatlari [m]
%   map.resolution  [m/hucre],  map.origin  [x y yaw] (sol-alt kose)
%
%   map_server kurali: PGM'in ilk satiri en buyuk y'dir; burada
%   flipud ile map frame'ine cevrilir.

if nargin < 1
    yamlFile = fullfile(getenv('HOME'), 'ros2_swarm_drones_ws', 'src', 'move_drone', ...
                        'maps', 'baylands_roads.yaml');
end

cfg = parseMapYaml(yamlFile);
img = imread(fullfile(fileparts(yamlFile), cfg.image));
img = double(img) / 255;
if cfg.negate, img = 1 - img; end
occ = 1 - img;                                  % map_server: p = (255 - v) / 255

map.free       = flipud(occ < cfg.free_thresh);
map.resolution = cfg.resolution;
map.origin     = cfg.origin;
[H, W]   = size(map.free);
map.x    = cfg.origin(1) + ((1:W) - 0.5) * cfg.resolution;
map.y    = cfg.origin(2) + ((1:H) - 0.5) * cfg.resolution;
end

function cfg = parseMapYaml(file)
% Basit yaml okuyucu: 'key: value' satirlari ve origin icin hem
% '[a, b, c]' hem de alt alta '- a' liste bicimi.
lines = strtrim(splitlines(fileread(file)));
cfg = struct('negate', 0, 'free_thresh', 0.25);
i = 1;
while i <= numel(lines)
    ln = lines{i};
    tok = regexp(ln, '^(\w+):\s*(.*)$', 'tokens', 'once');
    if ~isempty(tok)
        key = tok{1}; val = strtrim(tok{2});
        if strcmp(key, 'origin') && isempty(val)
            vals = [];
            while i < numel(lines) && startsWith(lines{i + 1}, '-')
                i = i + 1;
                vals(end + 1) = str2double(strtrim(lines{i}(2:end))); %#ok<AGROW>
            end
            cfg.origin = vals;
        elseif startsWith(val, '[')
            cfg.(key) = str2double(split(erase(val, {'[', ']'}), ','))';
        elseif ~isnan(str2double(val))
            cfg.(key) = str2double(val);
        else
            cfg.(key) = erase(val, {'"', ''''});
        end
    end
    i = i + 1;
end
end
