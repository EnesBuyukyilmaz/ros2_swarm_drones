function snap = loadSnapshot(jsonFile)
%LOADSNAPSHOT tools/record_snapshot.py kaydini okur.
%   snap.plan.P 3 x K (map frame); diger alanlar JSON'daki gibi.

if nargin < 1
    jsonFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'snapshot_latest.json');
end
snap = jsondecode(fileread(jsonFile));
snap.plan.P = snap.plan.poses';
snap.plan = rmfield(snap.plan, 'poses');
end
