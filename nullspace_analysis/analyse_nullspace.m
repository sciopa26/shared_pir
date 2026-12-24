function R = analyse_nullspace()
% Compares null-space control on, weak, damping only and off on the current model. Prints the numbers, makes the figure.
% Reads runs/ and ../passive_analysis/runs/default.mat. Needs plain MATLAB only.
here  = fileparts(mfilename('fullpath'));
files = {fullfile(here,'..','passive_analysis','runs','default.mat'), fullfile(here,'runs','Kn100.mat'), fullfile(here,'runs','Kn0.mat'), fullfile(here,'runs','off.mat')};
names = {'on (Kn = 1000, Dn = 65)','weak (Kn = 100, Dn = 50)','damping only (Kn = 0, Dn = 65)','off (Kn = 0, Dn = 0)'};
q0    = [0.44145 0.45043 -0.28549 -1.2251 0.55823 1.4183 1.69]*180/pi;   % block 'q0 posture' in the model
qMax  = [170 120 170 120 170 120 175];                                   % joint limits (deg)
for i = 1:4
    L = load(files{i});  r = L.r;  t = r.q.Time;  s.t = t;
    s.q = r.q.Data*180/pi;  s.dist = vecnorm(s.q - q0, 2, 2);
    s.err = 1000*vecnorm(r.pose_log.Data(:,4:6) - r.ref_log.Data(:,4:6), 2, 2);
    g = r.leg_log.Data;  s.f = vecnorm(10000*g(:,[3 5 7]) + 200*g(:,[4 6 8]), 2, 2);
    s.margin = min(qMax - abs(s.q), [], 2);
    m.err_max = max(s.err);  m.force_max = max(s.f(t > 1));
    m.dist_max = max(s.dist);  m.dist_mean = mean(s.dist);  m.dist_end = s.dist(end);
    m.drift = norm(s.q(end,:) - s.q(t == 8,:));                          % start and end of the same movement
    m.swing = max(s.q(t >= 8,:)) - min(s.q(t >= 8,:));  m.margin = min(qMax - abs(s.q));
    m.tau_max = max(abs(r.tau.Data(t > 1,:)));  m.tripped = any(r.trip.Data < 1e5);
    D(i) = s;  R(i) = m; %#ok<AGROW>
    fprintf('\n--- null space %s ---\n', names{i});
    fprintf('Turned back: %d. Tool position error max %.1f mm. Force on leg max %.1f N\n', m.tripped, m.err_max, m.force_max);
    fprintf('Distance from q0 deg: max %.1f, mean %.1f, at the end %.1f. Change from 8 s to 30 s: %.1f\n', m.dist_max, m.dist_mean, m.dist_end, m.drift);
    fprintf('Joint swing deg:  %s\n', sprintf('%6.1f ', m.swing));
    fprintf('Joint margin deg: %s\n', sprintf('%6.1f ', m.margin));
    fprintf('Peak torque N m:  %s\n', sprintf('%6.1f ', m.tau_max));
end
d = @(k) max(vecnorm(D(k).err - D(1).err, 2, 2));
fprintf('\nLargest difference in tool error from the normal run: weak %.2f mm, damping only %.2f mm, off %.2f mm\n', d(2), d(3), d(4));

col = [37 125 224; 0 184 148; 244 114 48]/255;  ink = [.4 .4 .4];
fg = figure('Color','w','Visible','off','Position',[50 50 900 760]);
tl = tiledlayout(fg,3,1,'TileSpacing','compact','Padding','compact');
title(tl,'Null-space control on the leg model','FontWeight','bold','Color',[.1 .1 .1]);
sig = {'dist','margin','err'};  lab = {'Distance from q_0 (deg)','Smallest joint margin (deg)','Tool position error (mm)'};
sty = {'-','-','--'};  pick = [1 3 4];                                 % the weak case is in the table only
for p = 1:3
    ax = nexttile(tl);  hold(ax,'on');  h = gobjects(1,3);
    for i = 1:3, h(i) = plot(ax,D(pick(i)).t,D(pick(i)).(sig{p}),sty{i},'Color',col(i,:),'LineWidth',2); end
    set(ax,'Color','w','XColor',ink,'YColor',ink,'GridColor',[.85 .85 .85],'GridAlpha',1,'Box','off','FontSize',10,'TickDir','out');
    grid(ax,'on');  xlim(ax,[0 30]);  yl = ylim(ax);  ylim(ax,[0 yl(2)]);  ylabel(ax,lab{p});
    if p == 1, legend(ax,h,names(pick),'Location','northoutside','Orientation','horizontal','Box','off','TextColor',[.1 .1 .1]); end
end
xlabel(ax,'Time (s)');  exportgraphics(fg, fullfile(here,'nullspace_leg_model.png'), 'Resolution', 150);  close(fg);
end
