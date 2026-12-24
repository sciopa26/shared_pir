function run_passive_cases(modelFolder, cases, stopTime)
% Runs the passive-leg cases on kuka_leg_impedance.slx and saves them in runs/ at 100 Hz.
%   run_passive_cases('C:\...\impedance_leg_handover')              all five cases
%   run_passive_cases('C:\...\impedance_leg_handover', {'K2000'})   chosen cases
% The model file is never saved, so its settings stay as they were.
if nargin < 2, cases = {'default','spasm_off','K2000','K5000','blocked'}; end
if nargin < 3, stopTime = 30; end
here = fileparts(mfilename('fullpath'));  if ~isfolder(fullfile(here,'runs')), mkdir(here,'runs'); end
old = cd(modelFolder);  back = onCleanup(@() cd(old));
arm = importrobot('KUKA_2024.slx');  arm.DataFormat = 'column';
assignin('base','KUKA_Arm',arm);  assignin('base','Ts',0.001);
M = 'kuka_leg_impedance';
for c = 1:numel(cases)
    if bdIsLoaded(M), close_system(M,0); end                % fresh copy for every case
    load_system(M);
    log = {'Robot and leg','q'; 'MATLAB Function1','xdot'; 'Joint torques','tau'; 'Trip memory','trip'};
    for k = 1:size(log,1)
        p = get_param([M '/' log{k,1}],'PortHandles');
        set_param(p.Outport(1),'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',log{k,2});
    end
    switch cases{c}
        case 'default'
        case 'spasm_off'
            b = find(sfroot,'-isa','Stateflow.EMChart','-regexp','Path',[M '.*KneeSpasm']);
            assert(isscalar(b) && contains(b.Script,'Ts = 10;'), 'Spasm block not found');
            b.Script = strrep(b.Script,'Ts = 10;','Ts = 0;');
        case {'K2000','K5000'}
            set_param([M '/K stiffness'],'Value',strrep('diag([250 250 250 X X X])','X',cases{c}(2:end)));
        case 'blocked'                                      % knee cannot bend past 60 deg
            set_param([M '/Robot and leg/KneeJoint'],'LowerLimitSpecify','on');
        otherwise, error('Unknown case %s', cases{c});
    end
    out = sim(M,'StopTime',num2str(stopTime),'SignalLogging','on','SignalLoggingName','logsout','ReturnWorkspaceOutputs','on');
    x = struct('leg_log',out.leg_log,'pose_log',out.pose_log,'ref_log',out.ref_log);
    for k = 1:size(log,1), x.(log{k,2}) = out.logsout.get(log{k,2}).Values; end
    r = compact_run(x, stopTime);  save(fullfile(here,'runs',[cases{c} '.mat']),'r');
    fprintf('Saved %s\n', cases{c});
end
close_system(M,0);
end
