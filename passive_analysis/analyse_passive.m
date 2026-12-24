function R = analyse_passive()
% Passive (relaxed) leg on the KUKA: tracking, force on the leg, work and joint torques.
% Model: kuka_leg_impedance.slx (23 December). Reads the runs saved in runs/ by run_passive_cases.m.
% Needs plain MATLAB only.
here = fileparts(mfilename('fullpath'));
cases = {'default','spasm_off','K2000','K5000','blocked'};
for i = 1:numel(cases)
    f = fullfile(here,'runs',[cases{i} '.mat']);
    if ~isfile(f), fprintf('%s: no saved run\n', cases{i}); continue, end
    L = load(f);  D.(cases{i}) = signals(L.r);  R.(cases{i}) = metrics(D.(cases{i}));  show(cases{i}, R.(cases{i}));
end
figures(here, D, R);
end

% ==== signals =============================================================
function s = signals(r)
[t, P] = sig(r.pose_log);  s.t = t;                         % tool pose: Euler XYZ (rad), position (m)
ref = on(r.ref_log, t);    g = on(r.leg_log, t);            % g = [hip knee px vx py vy pz vz]
xd  = on(r.xdot, t);       s.tau = on(r.tau, t);  s.q = on(r.q, t)*180/pi;
s.err  = 1000*vecnorm(P(:,4:6) - ref(:,4:6), 2, 2);         % tool position error (mm)
s.hip  = g(:,1)*180/pi;    s.knee = -g(:,2)*180/pi;
Fc = 10000*g(:,[3 5 7]) + 200*g(:,[4 6 8]);                 % strap spring and damper, cuff frame (N)
s.F = zeros(size(Fc));
for n = 1:numel(t), s.F(n,:) = (rot(P(n,1:3))*Fc(n,:).').'; end   % force of the robot on the leg, base frame
s.f = vecnorm(s.F,2,2);
s.power = sum(s.F.*xd(:,4:6), 2);                           % W, without the cuff's small rotation torque
a = g(:,1);  b = a + g(:,2);                                % thigh and shank angle from horizontal
% Energy stored in the leg (J): weight, with mass centres from the model's segment shapes, plus the joint springs.
s.U = 9.81*((7.5*0.1723 + 4.58*0.43)*sin(a) + (3.49*0.172 + 1.09*0.45)*sin(b) + 1.09*0.053*cos(b));
s.U = s.U + 0.5*3*a.^2 + 0.5*2*(g(:,2) + 20*pi/180).^2;
[s.hipD, s.kneeD] = planned(ref(:,5:6));
[tt, x] = sig(r.trip);  k = find(x < 1e5, 1);  s.trip = NaN;  if ~isempty(k), s.trip = tt(k); end
end

function m = metrics(s)
t = s.t;  mv = t >= 8 & t <= 28;  up = t >= 8 & t <= 18;  dn = t >= 18 & t <= 28;
tauMax = [176 176 110 110 110 40 40];                       % N m, still to be checked against a datasheet
qMax   = [170 120 170 120 170 120 175];
m.trip = s.trip;
m.err_max = max(s.err);  m.err_rms = sqrt(trapz(t(mv), s.err(mv).^2)/20);
m.hip_err = max(abs(s.hip(mv)-s.hipD(mv)));  m.knee_err = max(abs(s.knee(mv)-s.kneeD(mv)));
m.force_max = max(s.f(t > 1));  m.force_mean = trapz(t(mv), s.f(mv))/20;
w = t > 19.9 & t < 21;  m.force_spasm = max(s.f(w));
m.work_bend = trapz(t(up), s.power(up));  m.work_straighten = trapz(t(dn), s.power(dn));
m.PE_rise = interp1(t,s.U,18) - interp1(t,s.U,8);
m.power_max = max(abs(s.power(mv)));
m.tau_max = max(abs(s.tau(t > 1,:)));  m.tau_pct = 100*m.tau_max./tauMax;
m.swing = max(s.q(mv,:)) - min(s.q(mv,:));  m.margin = min(qMax - abs(s.q));
end

function show(name, m)
fprintf('\n--- %s ---\n', name);
fprintf('Turned back at: %.2f s (NaN = never)\n', m.trip);
fprintf('Position error: max %.1f mm, rms while moving %.1f mm\n', m.err_max, m.err_rms);
fprintf('Angle error:    hip %.1f deg, knee %.1f deg\n', m.hip_err, m.knee_err);
fprintf('Force on leg:   max %.1f N, mean while moving %.1f N, around the spasm %.1f N\n', m.force_max, m.force_mean, m.force_spasm);
fprintf('Work on leg:    bending %.1f J, straightening %.1f J, energy stored in leg by bending %.1f J, peak power %.1f W\n', m.work_bend, m.work_straighten, m.PE_rise, m.power_max);
fprintf('Peak torque N m:  %s\n', sprintf('%6.1f ', m.tau_max));
fprintf('  %% of limit:     %s\n', sprintf('%6.0f ', m.tau_pct));
fprintf('Joint swing deg:  %s\n', sprintf('%6.1f ', m.swing));
fprintf('Joint margin deg: %s\n', sprintf('%6.0f ', m.margin));
end

% ==== figures =============================================================
function figures(here, D, R)
blue = [37 125 224]/255;  orange = [244 114 48]/255;  aqua = [0 184 148]/255;
s = D.default;  t = s.t;

fg = newfig([900 760]);  tl = layout(fg, 3, 'Passive leg: tracking');
ax = pane(tl, 'Hip angle (deg)');
h1 = plot(ax,t,s.hipD,'Color',orange,'LineWidth',2);  h2 = plot(ax,t,s.hip,'Color',blue,'LineWidth',2);
key(ax,[h1 h2],{'planned','actual'});
ax = pane(tl, 'Knee bend (deg)');  plot(ax,t,s.kneeD,'Color',orange,'LineWidth',2);  plot(ax,t,s.knee,'Color',blue,'LineWidth',2);
ax = pane(tl, 'Tool position error (mm)');  plot(ax,t,s.err,'Color',blue,'LineWidth',2);  ylim(ax,[0 1.2*max(s.err)]);  mark(ax,20.25,'spasm');
xlabel(ax,'Time (s)');  put(fg, here, 'passive_tracking.png');

fg = newfig([900 640]);  tl = layout(fg, 2, 'Passive leg: force and power from the robot');
ax = pane(tl, 'Force on leg (N)');
h1 = plot(ax,t,s.f,'Color',blue,'LineWidth',2);  h2 = plot(ax,t,s.F(:,3),'Color',orange,'LineWidth',2);  h3 = plot(ax,t,s.F(:,2),'Color',aqua,'LineWidth',2);
key(ax,[h1 h2 h3],{'total','vertical (up)','along the bed (+y)'});  ylim(ax,[min(0,1.1*min(min(s.F(:,2:3)))) 1.2*max(s.f)]);  mark(ax,20.25,'spasm');
ax = pane(tl, 'Power into leg (W)');  plot(ax,t,s.power,'Color',blue,'LineWidth',2);  xlabel(ax,'Time (s)');
w = t > 1;  ylim(ax,1.15*[min(s.power(w)) max(s.power(w))]);  put(fg, here, 'passive_force.png');

fg = newfig([760 420]);  ax = axes(fg);  hold(ax,'on');  p = R.default.tau_pct;
barh(ax,1:7,p,0.5,'FaceColor',blue,'EdgeColor','none');
for j = 1:7, text(ax,p(j)+1.5,j,sprintf('%.0f%%',p(j)),'Color',[.1 .1 .1],'FontSize',10); end
style(ax);  ax.YGrid = 'off';
set(ax,'YDir','reverse','YTick',1:7,'YTickLabel',compose('Joint %d',1:7),'XLim',[0 108],'YLim',[0.4 7.6]);
xline(ax,100,'--','limit 100%','Color',[.4 .4 .4],'LineWidth',1.5,'LabelVerticalAlignment','bottom','LabelHorizontalAlignment','left');
xlabel(ax,'Peak torque, % of the joint limit');  title(ax,'Passive leg: joint torque use','Color',[.1 .1 .1]);
put(fg, here, 'passive_torques.png');

if isfield(D,'blocked')
    b = D.blocked;  fg = newfig([900 640]);  tl = layout(fg, 2, 'Knee blocked at 60 deg');
    ax = pane(tl, 'Knee bend (deg)');
    h1 = plot(ax,t,s.knee,'Color',orange,'LineWidth',2);  h2 = plot(ax,b.t,b.knee,'Color',blue,'LineWidth',2);
    key(ax,[h1 h2],{'free knee','blocked knee'});  if ~isnan(b.trip), h = mark(ax,b.trip,'path turns back');  h.LabelHorizontalAlignment = 'left'; end
    ax = pane(tl, 'Force on leg (N)');  plot(ax,t,s.f,'Color',orange,'LineWidth',2);  plot(ax,b.t,b.f,'Color',blue,'LineWidth',2);
    ylim(ax,[0 1.1*max(b.f(b.t > 1))]);  xlabel(ax,'Time (s)');  put(fg, here, 'passive_blocked.png');
end
end

% ==== helpers =============================================================
function [t, d] = sig(s)
t = s.Time(:);  d = double(squeeze(s.Data));  if size(d,1) ~= numel(t), d = d.'; end
[t, k] = unique(t);  d = d(k,:);
end
function d = on(s, t), [a, x] = sig(s);  d = interp1(a, x, t, 'linear', 'extrap'); end
function M = rot(w)                                          % Euler XYZ, as in the model
c = cos(w);  s = sin(w);
M = [1 0 0; 0 c(1) -s(1); 0 s(1) c(1)]*[c(2) 0 s(2); 0 1 0; -s(2) 0 c(2)]*[c(3) -s(3) 0; s(3) c(3) 0; 0 0 1];
end
function [hip, knee] = planned(yz)                           % leg angles that match the planned tool point
m = linspace(0,1,4001).';  a = 75*m*pi/180;  k = (5 + 115*m)*pi/180;  b = a - k;
y = 0.815348 - 0.43*cos(a) - 0.28*cos(b) + 0.058*sin(b);  z = 0.354708 + 0.43*sin(a) + 0.28*sin(b) + 0.058*cos(b);
i = zeros(size(yz,1),1);
for n = 1:numel(i), [~, i(n)] = min((y - yz(n,1)).^2 + (z - yz(n,2)).^2); end
hip = a(i)*180/pi;  knee = k(i)*180/pi;
end
function fg = newfig(sz), fg = figure('Color','w','Visible','off','Position',[50 50 sz]); end
function tl = layout(fg, n, txt)
tl = tiledlayout(fg,n,1,'TileSpacing','compact','Padding','compact');  title(tl,txt,'FontWeight','bold','Color',[.1 .1 .1]);
end
function ax = pane(tl, yl), ax = nexttile(tl);  hold(ax,'on');  style(ax);  xlim(ax,[0 30]);  ylabel(ax,yl); end
function key(ax, h, names), legend(ax,h,names,'Location','northoutside','Orientation','horizontal','Box','off'); end
function h = mark(ax, x, txt)
h = xline(ax,x,'-',txt,'Color',[.5 .5 .5],'LineWidth',1,'LabelOrientation','horizontal','HandleVisibility','off');
end
function style(ax)
set(ax,'Color','w','XColor',[.4 .4 .4],'YColor',[.4 .4 .4],'GridColor',[.85 .85 .85],'GridAlpha',1,'Box','off','FontSize',10,'TickDir','out');
grid(ax,'on');
end
function put(fg, here, name), exportgraphics(fg, fullfile(here,name), 'Resolution', 150);  close(fg); end
