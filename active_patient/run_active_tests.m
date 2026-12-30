% Runs every patient case with the same robot settings and saves each one in results/.
% A case that is already saved is skipped: delete its .mat file to run it again.

mdl = 'kuka_leg_active';
Ts = 0.001; % as in load_arm_kuka
KUKA_Arm = importrobot('KUKA_2024.slx');
KUKA_Arm.DataFormat = 'column';

%        name          effort [start end]   K (N/m)
cases = {'relaxed',    [0 0],               3000
         'weak',       [0.25 0.25],         3000
         'half',       [0.5 0.5],           3000
         'strong',     [0.75 0.75],         3000
         'tired',      [0.75 0.25],         3000
         'half_soft',  [0.5 0.5],           2000
         'wrong_way',  [-0.25 -0.25],       3000
         'wrong_way_50', [-0.5 -0.5],       3000};

load_system(mdl);

if ~exist('results', 'dir') % Check if results folder exists
    mkdir('results');   % If it doesn't, create it
end

for c = 1:size(cases,1)
    file = fullfile('results', ['active_' cases{c,1} '.mat']);
    
    if exist(file, 'file')  % Check if the file is already saved
        fprintf('%s: already saved, skipped\n', cases{c,1});    % If it is, skip it
        continue
    end

    fprintf('%s: running (%d of %d)...\n', cases{c,1}, c, size(cases,1));
    
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mdl '/Robot and leg/Patient effort'], 'Value', mat2str(cases{c,2}));
    in = in.setBlockParameter([mdl '/K stiffness'], 'Value', sprintf('diag([250 250 250 %d %d %d])', cases{c,3}*[1 1 1]));
    
    out = sim(in);
    save(file, 'out');
end

disp('All done. Next: analyse_active')
