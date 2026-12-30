% Table and figures for every results/active_*.mat file. Metrics use the moving part, t = 8 to 28 s.

names = {'relaxed','weak','half','strong','tired','half_soft','wrong_way','wrong_way_50'};
g = 9.80665;    % gravity in m/s^2
mt = 7.5;   % thigh mass in kg
ms = 3.49;  % shank mass in kg
mf = 1.09;  % foot mass in kg 
L = 0.43;   % thigh length in m
ct = 0.172; % centre of mass hip - thigh in m
cs = 0.172; % centre of mass knee - shank in m
fa = 0.45;  % centre of mass knee - foot in m
fn = 0.053; % centre of mass foot - toes in m

t = (0:0.01:30)';  
w = t >= 8 & t <= 28;  % Leg moving: from 8s up to 28
lift = t >= 8 & t <= 18;  % Leg bending: from 8s up to 18
calm = t > 1 & ~(t >= 20 & t <= 21); % No starting and no spasm

% Save it in a file named active_metrics.csv
fid = fopen(fullfile('results','active_metrics.csv'), 'w');
head = 'case,max_error_mm,rms_error_mm,max_angle_error_deg,rms_angle_error_deg,mean_force_N,peak_force_N,peak_force_no_spasm_N,peak_joint_torque_Nm,rms_joint_torque_Nm,robot_lift_work_J,patient_lift_work_J,patient_share_pct';
fprintf(fid, '%s\n', head);

% Print it on the command window
fprintf('%-12s %8s %8s %8s %8s %8s %8s %9s %8s %8s %8s %8s %7s\n', 'case','maxErr','rmsErr','maxAng','rmsAng','meanF','peakF','noSpasm','peakTau','rmsTau','Wrobot','Wpatient','share');
fprintf('%-12s %8s %8s %8s %8s %8s %8s %9s %8s %8s %8s %8s %7s\n', '','mm','mm','deg','deg','N','N','N','N*m','N*m','J','J','%');

F_all = [];
E_all = [];  
shown = {};

for c = 1:numel(names)
    file = fullfile('results', ['active_' names{c} '.mat']);
    if ~exist(file, 'file') 
        continue
    end
    S = load(file);  
    out = S.out;

    % Position error of the hand (mm)
    [tp,k] = unique(out.pose_log.Time);  
    P = rows(out.pose_log, 6);  % P = where the robot hand really is
    P = interp1(tp, P(4:6,k)', t);

    [tr,k] = unique(out.ref_log.Time);   
    R = rows(out.ref_log, 6);   % R = where the robot hand should be according to the planned path
    R = interp1(tr, R(4:6,k)', t);

    err = 1000*sqrt(sum((P-R).^2, 2));

    % Angle error of the hand (deg)
    [tp,k] = unique(out.pose_log.Time);  
    A = rows(out.pose_log, 6);  % A = real angle of the robot hand
    A = interp1(tp, unwrap(A(1:3,k)'), t);

    [tr,k] = unique(out.ref_log.Time);  
    B = rows(out.ref_log, 6);   % B = what the angle of the robot hand should be accordint to the planned path
    B = interp1(tr, unwrap(B(1:3,k)'), t); 

    d = A - B;
    d = atan2(sin(d), cos(d));

    ang = sqrt(sum(d.^2, 2)) * 180/pi;

    % Force between robot and leg (N): cuff spring + damper
    [tl,k] = unique(out.leg_log.Time);   
    G = rows(out.leg_log, 8);   
    G = interp1(tl, G(:,k)', t);

    F = sqrt(sum((10000 * G(:,[3 5 7]) + 200 * G(:,[4 6 8])).^2, 2));

    % Patient torque and robot joint torques (N*m)
    [te,k] = unique(out.effort_log.Time); 
    M = rows(out.effort_log, 2); % M = patient's muscles torque
    M = interp1(te, M(:,k)', t);

    [tt,k] = unique(out.tau_log.Time);    
    T = rows(out.tau_log, 7);   % T = robot's motors torque
    T = interp1(tt, T(:,k)', t);

    % Work: torque the leg needs, minus what the patient and the spasm give = what the robot gives
    q = G(:,1:2);  
    dq = [gradient(q(:,1), 0.01), gradient(q(:,2), 0.01)];

    a = q(:,1);  
    b = q(:,1) + q(:,2);

    tk = g * (ms * cs * cos(b) + mf * (fa * cos(b) - fn * sin(b))); % Torque to hold knee
    th = g * (mt * ct + (ms+mf) * L) * cos(a) + tk; % Torque to hold hip
    
    % Total torque the leg needs = weight + joint stiffness + joint damping
    need = [th + 3 * q(:,1) + 2 * dq(:,1), tk + 2 * (q(:,2) + 20 * pi/180) + dq(:,2)];
    spasm = 10 * sin(pi * (t-20)/0.5).^2 .* (t > 20 & t < 20.5);
    
    % Power
    Prob = sum((need - M - [0*spasm, spasm]).* dq, 2);   
    Ppat = sum(M.* dq, 2);

    % Work
    Wr = trapz(t(lift), Prob(lift));   
    Wp = trapz(t(lift), Ppat(lift));     % Lifting only: over the full cycle, work against gravity cancels out otherwise

    % Highest joint torque for each moment
    Tn = max(abs(T(w,:)), [], 2);

    % All the results in order
    m = [max(err), sqrt(mean(err(w).^2)), max(ang), sqrt(mean(ang(w).^2)), mean(F(w)), max(F(t>1)), max(F(calm)), max(Tn), sqrt(mean(mean(T(w,:).^2))), Wr, Wp, 100 * Wp/(Wp + Wr)];
    
    % Print on screen
    fprintf('%-12s %8.1f %8.1f %8.2f %8.2f %8.1f %8.1f %9.1f %8.1f %8.1f %8.1f %8.1f %7.0f\n', names{c}, m);

    % "Print" on csv file
    fprintf(fid, '%s', names{c});  
    fprintf(fid, ',%.2f', m);  
    fprintf(fid, '\n');

    F_all(:,end + 1) = F;  
    E_all(:,end + 1) = err;  
    shown{end + 1} = strrep(names{c}, '_', ' ');
end

fclose(fid);

sets = {1:7,    'active_comparison'
    [1 2 4],   'active_main'
    [3 5 6 7], 'active_extra'
    [3 6],     'active_soft'
    [1 3 6],    'active_soft_passive'
    [3 5],      'active_tired'
    [1 7 8],     'active_wrong_ways'};

for s = 1:size(sets,1)
    i = sets{s,1};

    figure('Color', 'w', 'Position', [100 100 900 650]);

    % Subplot 1: Force
    subplot(2,1,1); 
    plot(t, F_all(:,i), 'LineWidth', 1.5); 
    grid on
    ylabel('robot force on leg (N)'); legend(shown(i), 'Location', 'eastoutside');

    % Subplot 2: position error
    subplot(2,1,2); 
    plot(t, E_all(:,i), 'LineWidth', 1.5); 
    grid on
    ylabel('position error (mm)'); xlabel('time (s)'); legend(shown(i), 'Location', 'eastoutside');

    if ~isMATLABReleaseOlderThan('R2025a')   % theme only exists from R2025a
        theme(gcf, 'light');
    end
    
    print(gcf, fullfile('results', [sets{s,2} '.png']), '-dpng', '-r200');
end

function D = rows(ts, n)
    % Puts a recording as one row per signal, one column per moment
    D = squeeze(ts.Data);     
    if size(D,1) ~= n         % Check if the signals are in the rows
        D = D';               % Flip the table if that is not the case
    end
end