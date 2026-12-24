%% NULL-SPACE VERIFICATION
% We run the same simulation twice:
%   Case A: WITH null-space control    (Kn = 100, Dn = 50)
%   Case B: WITHOUT null-space control (Kn = 0,   Dn = 0)
% and compare the joints and the end-effector error.
%
% HOW TO RUN: put this file in the kuka_impedance_demo folder,
% open that folder in MATLAB and type:  nullspace_verification
%
% The model file is NOT changed (it is closed without saving).

clear; clc;

%% 1) Load the robot
Ts = 0.001;
KUKA_Arm = importrobot('KUKA_2024.slx');
KUKA_Arm.DataFormat = 'column';

%% 2) Open the model
mdl = 'Copy_of_demo2_2024_work';
load_system(mdl);

% Constant14 = Kn and Constant17 = Dn of the active controller
% q0 = preferred posture of the arm
q0 = [0.1745; 0.6423; 0.9756; -1.3718; -0.5271; 1.3998; 2.7122];

% Add a block that records the joint angles q (only in memory)
add_block('simulink/Sinks/To Workspace', [mdl '/q_log'], ...
          'VariableName', 'q_log', 'SaveFormat', 'Timeseries');
add_line(mdl, 'Subsystem5/1', 'q_log/1');

%% 3) Case A: WITH null space
outA = sim(mdl);

%% 4) Case B: WITHOUT null space
set_param([mdl '/Constant14'], 'Value', '0');
set_param([mdl '/Constant17'], 'Value', '0');
outB = sim(mdl);

%% 5) Close the model without saving and save the results
close_system(mdl, 0);
save nullspace_results outA outB

%% 6) Get the data
[tA, qA, errA] = getData(outA);
[tB, qB, errB] = getData(outB);

distA = vecnorm(qA - q0);   % distance from the preferred posture
distB = vecnorm(qB - q0);

%% 7) Print the main numbers
fprintf('\nWITH null space:    max error = %.1f mm, mean distance from q0 = %.2f rad\n', max(errA), mean(distA));
fprintf('WITHOUT null space: max error = %.1f mm, mean distance from q0 = %.2f rad\n\n', max(errB), mean(distB));

%% 8) Plot
blue   = [0.15 0.49 0.88];
orange = [0.96 0.45 0.19];

figure('Color', 'w', 'Position', [100 50 1100 1000]);
tiledlayout(4, 4);

% Distance from the preferred posture
nexttile([1 4]);
plot(tA, distA, 'Color', blue, 'LineWidth', 2); hold on
plot(tB, distB, 'Color', orange, 'LineWidth', 2); grid on
title('Distance from the preferred posture ||q - q_0||'); ylabel('rad');
legend('With null space', 'Without null space', 'Location', 'northeast');

% End-effector error
nexttile([1 4]);
plot(tA, errA, 'Color', blue, 'LineWidth', 2); hold on
plot(tB, errB, 'Color', orange, 'LineWidth', 2); grid on
title('End-effector position error'); ylabel('mm'); xlabel('time (s)');
legend('With null space', 'Without null space', 'Location', 'northeast');

% Each joint
for j = 1:7
    nexttile;
    plot(tA, rad2deg(qA(j,:)), 'Color', blue, 'LineWidth', 1.5); hold on
    plot(tB, rad2deg(qB(j,:)), 'Color', orange, 'LineWidth', 1.5); grid on
    title(['Joint ' num2str(j)]); ylabel('deg'); xlabel('time (s)');
end

% White background (in case MATLAB uses the dark theme)
set(findall(gcf, 'Type', 'axes'), 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
set(findall(gcf, 'Type', 'text'), 'Color', 'k');
set(findall(gcf, 'Type', 'legend'), 'TextColor', 'k', 'Color', 'w');

exportgraphics(gcf, 'nullspace_comparison_EN.png', 'Resolution', 200);
disp('Done! Saved nullspace_results.mat and nullspace_comparison_EN.png');


%% Helper: takes the simulation output and returns time, joints and error
function [t, q, err] = getData(out)
    t = out.q_log.Time;
    q = squeeze(out.q_log.Data);
    if size(q, 1) ~= 7, q = q'; end              % make it 7 x N

    pose = squeeze(out.pose_log.Data);           % actual pose
    ref  = squeeze(out.ref_log.Data);            % reference pose
    if size(pose, 1) ~= 6, pose = pose'; end
    if size(ref, 1)  ~= 6, ref  = ref';  end

    err = 1000 * vecnorm(pose(4:6,:) - ref(4:6,:));   % position error in mm
end