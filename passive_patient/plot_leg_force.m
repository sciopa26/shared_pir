function plot_leg_force(varargin)
% How hard the robot pulls on the leg, and the leg's joint angles.
%   plot_leg_force(out)                 one run
%   plot_leg_force(outRelaxed, outActive)   compare runs
% For analysis only: the controller never sees these signals.
figure('Name','Leg force','Color','w');
ax1 = subplot(2,1,1); hold(ax1,'on'); grid(ax1,'on'); ylabel(ax1,'robot force on leg (N)');
ax2 = subplot(2,1,2); hold(ax2,'on'); grid(ax2,'on'); ylabel(ax2,'knee bend (deg)'); xlabel(ax2,'time (s)');
names = cell(1,nargin);
for i = 1:nargin
    out = varargin{i};
    G = squeeze(out.leg_log.Data);  if size(G,1) ~= 8, G = G.'; end   % [hip knee px vx py vy pz vz]
    [t,k] = unique(out.leg_log.Time);  G = G(:,k);
    F = vecnorm(10000*G([3 5 7],:) + 200*G([4 6 8],:));               % strap spring + damper
    w = t >= 8 & t <= 28;
    fprintf('run %d: peak force %.0f N, mean force while moving %.1f N\n', i, max(F(t > 1)), trapz(t(w),F(w))/(max(t(w))-min(t(w))));
    plot(ax1,t,F,'LineWidth',1.2);  plot(ax2,t,-G(2,:)*180/pi,'LineWidth',1.2);
    names{i} = sprintf('run %d',i);
end
legend(ax1,names,'Location','northoutside','Orientation','horizontal');
end
