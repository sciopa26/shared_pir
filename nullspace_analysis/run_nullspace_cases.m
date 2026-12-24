function run_nullspace_cases(modelFolder, cases, stopTime)
% Null-space check on the current model, kuka_leg_impedance.slx. Saves runs/<case>.mat at 100 Hz.
%   run_nullspace_cases('C:\...\impedance_leg_handover')            all three cases
%   run_nullspace_cases('C:\...\impedance_leg_handover', {'off'})   one case
% off: Kn = 0, Dn = 0.   Kn0: Kn = 0, Dn = 65, damping only.   Kn100: Kn = 100, Dn = 50, the gains of the earlier demo model.
% The normal gains (Kn = 1000, Dn = 65) are already saved in ../passive_analysis/runs/default.mat.
% The model file is never saved, so its settings stay as they were.
if nargin < 2, cases = {'off','Kn0','Kn100'}; end
if nargin < 3, stopTime = 30; end
here = fileparts(mfilename('fullpath'));  if ~isfolder(fullfile(here,'runs')), mkdir(here,'runs'); end
addpath(fullfile(here,'..','passive_analysis'));            % compact_run
old = cd(modelFolder);  back = onCleanup(@() cd(old));
arm = importrobot('KUKA_2024.slx');  arm.DataFormat = 'column';
assignin('base','KUKA_Arm',arm);  assignin('base','Ts',0.001);
M = 'kuka_leg_impedance';
for c = 1:numel(cases)
    switch cases{c}
        case 'off',   Kn = 0;    Dn = 0;
        case 'Kn0',   Kn = 0;    Dn = 65;
        case 'Kn100', Kn = 100;  Dn = 50;
        otherwise, error('Unknown case %s', cases{c});
    end
    if bdIsLoaded(M), close_system(M,0); end                % fresh copy for every case
    load_system(M);
    fprintf('Model values: Kn = %s, Dn = %s, q0 = %s\n', get_param([M '/Kn null space'],'Value'), ...
        get_param([M '/Dn null space'],'Value'), get_param([M '/q0 posture'],'Value'));
    set_param([M '/Kn null space'],'Value',num2str(Kn));
    set_param([M '/Dn null space'],'Value',num2str(Dn));
    log = {'Robot and leg','q'; 'MATLAB Function1','xdot'; 'Joint torques','tau'; 'Trip memory','trip'};
    for k = 1:size(log,1)
        p = get_param([M '/' log{k,1}],'PortHandles');
        set_param(p.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',log{k,2});
    end
    out = sim(M,'StopTime',num2str(stopTime),'SignalLogging','on','SignalLoggingName','logsout','ReturnWorkspaceOutputs','on');
    x = struct('leg_log',out.leg_log,'pose_log',out.pose_log,'ref_log',out.ref_log);
    for k = 1:size(log,1), x.(log{k,2}) = out.logsout.get(log{k,2}).Values; end
    r = compact_run(x, stopTime);  save(fullfile(here,'runs',[cases{c} '.mat']),'r');
    fprintf('Saved %s\n', cases{c});
end
close_system(M,0);
end
