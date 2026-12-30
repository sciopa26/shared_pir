% Our R2024b version of the lecturer's load_arm.m: builds KUKA_Arm (rigidBodyTree) from the exported plant.
Ts = 0.001;
[KUKA_Arm, ArmInfo] = importrobot('KUKA_2024.slx');
showdetails(KUKA_Arm)
KUKA_Arm.DataFormat = 'column';
KUKA_Arm.Gravity

% 1. Check which child of Body08 matches iiwa_link_ee_kuka
T_8_9  = KUKA_Arm.Bodies{9}.Joint.JointToParentTransform
T_8_10 = KUKA_Arm.Bodies{10}.Joint.JointToParentTransform

% 2. Evaluate t = 0 pose (all 7 joints at 90 deg), Euler angles, and Jacobian conditioning
q0 = pi/2 * ones(7,1);
if strcmp(KUKA_Arm.DataFormat, 'row'), q0 = q0'; end

T0 = getTransform(KUKA_Arm, q0, 'Body10', 'Base');
pos0 = T0(1:3, 4)'
eul0_XYZ = rotm2eul(T0(1:3, 1:3), 'XYZ')
cond_J0 = cond(geometricJacobian(KUKA_Arm, q0, 'Body10'))

% 3. Run the model and show the end-effector trajectory against the reference.
% Change mdl to plot another model that logs pose_log and ref_log.
mdl = 'kuka_leg_impedance';
out = sim(mdl);

% 6 x N, rows 1:3 = Euler angles, rows 4:6 = x, y, z
P = squeeze(out.pose_log.Data);  if size(P,1) ~= 6, P = P.'; end
R = squeeze(out.ref_log.Data);   if size(R,1) ~= 6, R = R.'; end
t = out.pose_log.Time;
Ri = interp1(out.ref_log.Time, R.', t).';

figure('Name', 'Trajectory', 'Color', 'w', 'Position', [100 100 1100 550]);
tiledlayout(3, 2, 'TileSpacing', 'compact');

nexttile(1, [3 1]);                       % 3D path
plot3(Ri(4,:), Ri(5,:), Ri(6,:), 'k--', 'LineWidth', 1.5); hold on
plot3(P(4,:), P(5,:), P(6,:), 'r', 'LineWidth', 1.5)
plot3(P(4,1), P(5,1), P(6,1), 'go', 'MarkerFaceColor', 'g')
grid on; axis equal; view(90, 0)          % side view (y-z), drag with Rotate 3D to turn it
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)')
legend('reference', 'actual', 'start', 'Location', 'best'); title('End-effector path')

names = 'xyz';
for k = 1:3                               % each axis over time
    nexttile(2*k);
    plot(t, Ri(3+k,:), 'k--', t, P(3+k,:), 'r', 'LineWidth', 1.2); grid on
    ylabel([names(k) ' (m)'])
end
xlabel('time (s)')

err = 1000*vecnorm(P(4:6,:) - Ri(4:6,:));  % position error in mm
fprintf('Largest position error: %.1f mm\n', max(err))
