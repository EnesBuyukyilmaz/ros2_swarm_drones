classdef Recorder < handle
%RECORDER landing.runServer dongu kaydi.
%   Handle oldugu icin onCleanup kapanisinda (normal bitis ya da Ctrl+C)
%   hala erisilebilir; runServer'in yerel degiskenleri o anda silinmis olur.

    properties
        file
        rows = struct('tState', {}, 'tTag', {}, 'solveMs', {}, 'tf', {}, 'accepted', {}, 'why', {}, ...
                      'drone', {}, 'pad', {}, 'target', {}, 's0', {}, 'offset', {}, 'termPosErr', {}, ...
                      'ugv', {});
        cfg
    end

    methods
        function obj = Recorder(file, cfg)
            obj.file = file;
            obj.cfg = cfg;
        end

        function add(obj, row)
            obj.rows(end+1) = row;
        end

        function save(obj)
            if isempty(obj.rows), return; end
            log = obj.rows;  cfg = obj.cfg; %#ok<PROPLC>
            save(obj.file, 'log', 'cfg');
            fprintf('kayit: %s (%d dongu)\n', obj.file, numel(log));
        end
    end
end
