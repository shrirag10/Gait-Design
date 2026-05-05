% export_figures.m
% Run this script to generate all simulation figures and save them as PNG.
% Run from the EECE7398_project_unfinished/EECE7398_project_unfinished directory.
%
% Output PNGs are saved to:
%   ../../figures/   (i.e., next to Final_Project_Report.tex)
%
% Usage:  >> export_figures

%------------------------------------------------------------------------%
% Setup
set_path

outdir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'figures');
if ~exist(outdir, 'dir'), mkdir(outdir); end

%------------------------------------------------------------------------%
% Optimizer output (optimal f vector)
f = [-0.3394, -0.8601, 0.4203, 0.6749, 0.6999, 1.3172, 1.4137, 1.3724];

% Reconstruct Bezier coefficients (must match sim_and_plot_full_dynamics.m exactly)
alpha2 = [-f(5)+2*f(3), -f(4)+2*f(3), f(3:5)];
alpha3 = [-f(8)+2*f(6), -f(7)+2*f(6), f(6:8)];
a = [alpha2, alpha3];

q1_minus  = f(1);
dq1_minus = f(2);
x_max = q1_minus;
x_min = -q1_minus;
delq  = x_max - x_min;

%------------------------------------------------------------------------%
% Build initial condition via impact map + manifold projection
q2_minus  = alpha2(5);
q3_minus  = alpha3(5);
dq2_minus = 4*(alpha2(5)-alpha2(4))*dq1_minus/delq;
dq3_minus = 4*(alpha3(5)-alpha3(4))*dq1_minus/delq;
x_minus   = [q1_minus, q2_minus, q3_minus, dq1_minus, dq2_minus, dq3_minus];

[x_plus0, ~] = func_impact_map(x_minus);

q1_plus  = x_plus0(1);
dq1_plus = x_plus0(4);
x_plus0(2) = bezier(0, 4, alpha2);
x_plus0(3) = bezier(0, 4, alpha3);
x_plus0(5) = d_ds_bezier(0, 4, alpha2) * dq1_plus / delq;
x_plus0(6) = d_ds_bezier(0, 4, alpha3) * dq1_plus / delq;

s_params = [q1_plus, x_max];

%------------------------------------------------------------------------%
% Run 30-step full dynamics simulation
fprintf('Running 30-step full dynamics simulation...\n');
[t_tot, x_tot] = run_sim(x_plus0, a, s_params);
fprintf('Simulation complete.\n');

%------------------------------------------------------------------------%
%% Figure 1 — Phase portrait q1 vs dq1

fig1 = figure('Visible','off','Position',[100 100 560 420]);
plot(x_tot(:,1), x_tot(:,4), 'b', 'LineWidth', 1.2);
grid on;
title('Phase Portrait: $q_1$ vs $\dot{q}_1$','Interpreter','latex','FontSize',13);
xlabel('$q_1$ (rad)','Interpreter','latex','FontSize',12);
ylabel('$\dot{q}_1$ (rad/s)','Interpreter','latex','FontSize',12);
saveas(fig1, fullfile(outdir, 'phase_portrait.png'));
fprintf('Saved phase_portrait.png\n');

%------------------------------------------------------------------------%
%% Figure 2 — Joint angles and velocities (2-subplot)

% Reconstruct continuous time axis
ind0 = find(t_tot == 0);
ind0(end+1) = length(t_tot)+1;
t_cont = [];
for i = 1:length(ind0)-1
    if isempty(t_cont), t_end = 0; else, t_end = t_cont(end); end
    t_cont = [t_cont; t_end + t_tot(ind0(i):ind0(i+1)-1)];
end

fig2 = figure('Visible','off','Position',[100 100 700 560]);

subplot(2,1,1)
plot(t_cont, x_tot(:,1),'LineWidth',1.2), hold on
plot(t_cont, x_tot(:,2),'LineWidth',1.2)
plot(t_cont, x_tot(:,3),'LineWidth',1.2)
hold off; grid on;
title('Joint Angles','FontSize',12);
xlabel('Time (s)','FontSize',11);
ylabel('Angle (rad)','FontSize',11);
legend('$q_1$','$q_2$','$q_3$','Interpreter','latex','Location','best');

subplot(2,1,2)
plot(t_cont, x_tot(:,4),'LineWidth',1.2), hold on
plot(t_cont, x_tot(:,5),'LineWidth',1.2)
plot(t_cont, x_tot(:,6),'LineWidth',1.2)
hold off; grid on;
title('Joint Velocities','FontSize',12);
xlabel('Time (s)','FontSize',11);
ylabel('Angular Velocity (rad/s)','FontSize',11);
legend('$\dot{q}_1$','$\dot{q}_2$','$\dot{q}_3$','Interpreter','latex','Location','best');

saveas(fig2, fullfile(outdir, 'joint_trajectories.png'));
fprintf('Saved joint_trajectories.png\n');

%------------------------------------------------------------------------%
%% Figure 3 — Zero dynamics phase portrait (5 steps)

f_zd = [-0.3394, -0.8601, 0.4203, 0.6749, 0.6999, 1.3172, 1.4137, 1.3724];
z_tot = [];
for i = 1:5
    [~, z_sol] = sim_zero_dynamics(f_zd);
    f_zd(1:2) = z_sol(end,:);
    z_tot = [z_tot; z_sol];
end

fig3 = figure('Visible','off','Position',[100 100 560 420]);
plot(z_tot(1,1), z_tot(1,2), 'rx', 'MarkerSize', 10, 'LineWidth', 2), hold on
plot(z_tot(:,1), z_tot(:,2), 'b', 'LineWidth', 1.2);
hold off; grid on;
title('Zero Dynamics Phase Portrait: $q_1$ vs $\dot{q}_1$','Interpreter','latex','FontSize',13);
xlabel('$q_1$ (rad)','Interpreter','latex','FontSize',12);
ylabel('$\dot{q}_1$ (rad/s)','Interpreter','latex','FontSize',12);
legend('Start','Trajectory','Location','best');
saveas(fig3, fullfile(outdir, 'zd_phase_portrait.png'));
fprintf('Saved zd_phase_portrait.png\n');

%------------------------------------------------------------------------%
%% Figure 4 — Walking simulation snapshots (mirrors animate_results.m)
% Samples 3 frames from step 1 + 3 frames from step 2 so the leg-swap
% at impact is visible.  The origin shifts by P2 at each step boundary,
% exactly as animate_results.m does with L_step.
%
% Color convention (matches animate_results.m):
%   stance leg  -> red   dashed line, red   'o' circles, red   '.' foot
%   swing  leg  -> green dashed line, green 'o' circles, green '.' foot
%   torso/hip   -> black dashed line, black 'o' circles

[r,m,Mh,Mt,l,g] = func_model_params;
params = [r,m,Mh,Mt,l,g];

ind0_w = find(t_tot == 0);
ind0_w(end+1) = length(t_tot)+1;

% Step 1 and step 2 index ranges
step1_idx = ind0_w(1) : ind0_w(2)-1;
step2_idx = ind0_w(2) : ind0_w(3)-1;

% Step length = swing-foot x at end of step 1
[~,~,~,~,~,P2_s1] = func_compute_pMh_pMt_pm1_pm2_pcm_P2( ...
    x_tot(step1_idx(end),1:3), x_tot(step1_idx(end),4:6), params);
step_len = abs(P2_s1(1));

% 3 frames per step, evenly spaced
n_per = 3;
snap1 = round(linspace(1, length(step1_idx), n_per));
snap2 = round(linspace(1, length(step2_idx), n_per));

% Build frame list: [global_index, L_step_x]
%   L_step_x = 0 for step-1 frames, step_len for step-2 frames
frame_idx  = [step1_idx(snap1),  step2_idx(snap2)];
L_step_x   = [zeros(1,n_per),    repmat(step_len, 1, n_per)];
n_snap     = length(frame_idx);

% Wide figure matching animate_results.m proportions
fig4 = figure('Visible','off','Position',[50 200 1400 500]);
ah4  = axes('Parent',fig4,'Box','on','XGrid','off','YGrid','off', ...
            'DataAspectRatio',[1 1 1]);
hold(ah4,'on');
xlabel(ah4,'[m]');
ylabel(ah4,'[m]');

for k = 1:n_snap
    fi  = frame_idx(k);
    q   = x_tot(fi, 1:3);
    dq  = x_tot(fi, 4:6);
    ox  = (k-1) * step_len * 0.55;   % evenly space frames left-to-right
    Lx  = L_step_x(k);               % which step's ground origin

    [pMh,pMt,pm1,pm2,~,P2] = func_compute_pMh_pMt_pm1_pm2_pcm_P2(q,dq,params);

    % Ground origin for this frame
    Ox = ox;   Oy = 0;

    % Stance foot dot (at ground origin)
    line(ah4, [Ox, Ox], [Oy, Oy], 'Color','r', 'Marker','.', 'MarkerSize',14);
    % Swing foot dot
    line(ah4, Ox+[P2(1),P2(1)], Oy+[P2(2),P2(2)], ...
        'Color','g', 'Marker','.', 'MarkerSize',14);

    % Stance leg (stance foot -> hip)
    line(ah4, Ox+[0,pMh(1)],       Oy+[0,pMh(2)],       'Color','r','LineStyle','--');
    % Swing leg (hip -> swing foot)
    line(ah4, Ox+[pMh(1),P2(1)],   Oy+[pMh(2),P2(2)],   'Color','g','LineStyle','--');
    % Torso (hip -> torso mass)
    line(ah4, Ox+[pMh(1),pMt(1)],  Oy+[pMh(2),pMt(2)],  'Color','k','LineStyle','--');

    % Point masses
    line(ah4, Ox+[pm1(1),pm1(1)], Oy+[pm1(2),pm1(2)], 'Color','r','Marker','o');
    line(ah4, Ox+[pm2(1),pm2(1)], Oy+[pm2(2),pm2(2)], 'Color','g','Marker','o');
    line(ah4, Ox+[pMh(1),pMh(1)], Oy+[pMh(2),pMh(2)], 'Color','k','Marker','o');
    line(ah4, Ox+[pMt(1),pMt(1)], Oy+[pMt(2),pMt(2)], 'Color','k','Marker','o');

    % Step divider label
    if k == n_per
        xline(ah4, ox + 0.5*step_len*0.55, '--', 'Color',[0.5 0.5 0.5], 'LineWidth',0.8);
        text(ah4, ox + 0.3*step_len*0.55, 1.85, 'impact', ...
            'FontSize',7,'Color',[0.4 0.4 0.4],'HorizontalAlignment','center');
    end
end

xlim(ah4, [-0.3,  (n_snap-1)*step_len*0.55 + step_len*0.4]);
ylim(ah4, [-0.3, 2]);
hold(ah4,'off');

saveas(fig4, fullfile(outdir, 'walking_snapshots.png'));
fprintf('Saved walking_snapshots.png\n');

%------------------------------------------------------------------------%
%% Figure 5 — Zero dynamics phase portrait from sim_and_plot_ZD.m
% Exactly replicates the plot produced by sim_and_plot_ZD.m:
%   - 5 consecutive zero-dynamics steps
%   - 'x' marks the very first point
%   - single call to sim_zero_dynamics per step, using f(1:2) as warm-start

f_zd5 = [-0.3394, -0.8601, 0.4203, 0.6749, 0.6999, 1.3172, 1.4137, 1.3724];
z_tot5 = [];
for i = 1:5
    [~, z_sol5] = sim_zero_dynamics(f_zd5);
    f_zd5(1:2) = z_sol5(end,:);
    z_tot5 = [z_tot5; z_sol5];
end

fig5 = figure('Visible','off','Position',[100 100 560 420]);
plot(z_tot5(1,1), z_tot5(1,2), 'x', ...
    'MarkerSize',12,'LineWidth',2,'Color',[0.85 0.15 0.15]), hold on
plot(z_tot5(:,1), z_tot5(:,2), 'b', 'LineWidth', 1.3);
hold off; grid on;
title('Phase portrait of $q_1$ vs $\dot{q}_1$ (Zero Dynamics, 5 steps)', ...
    'Interpreter','latex','FontSize',13);
xlabel('$q_1$ (rads)','Interpreter','latex','FontSize',12);
ylabel('$\dot{q}_1$ (rads/s)','Interpreter','latex','FontSize',12);
legend({'Start','Trajectory'},'Location','best','FontSize',10);
saveas(fig5, fullfile(outdir, 'zd_phase_portrait_5step.png'));
fprintf('Saved zd_phase_portrait_5step.png\n');

fprintf('\nAll figures saved to: %s\n', outdir);

%------------------------------------------------------------------------%
%% Local simulation function (mirrors sim_and_plot_full_dynamics.m)
function [t_tot, x_tot] = run_sim(x_plus0, a, s_params)

q1_min = s_params(1);
q1_max = s_params(2);
ti = 0; tf = 5;
options = odeset('Event', @event_fn, 'AbsTol', 1e-4, 'RelTol', 1e-4);
n = 30;
t_tot = []; x_tot = [];

for i = 1:n
    [t, x_sol] = ode45(@(t,x) func_full_dynamics(t, x, a, s_params), [ti, tf], x_plus0, options);
    [x_plus, ~] = func_impact_map(x_sol(end,:));

    alpha2_loc = a(1:5); alpha3_loc = a(6:10);
    dq1_new = x_plus(4);
    delq_loc = q1_max - q1_min;
    x_plus(2) = bezier(0, 4, alpha2_loc);
    x_plus(3) = bezier(0, 4, alpha3_loc);
    x_plus(5) = d_ds_bezier(0, 4, alpha2_loc) * dq1_new / delq_loc;
    x_plus(6) = d_ds_bezier(0, 4, alpha3_loc) * dq1_new / delq_loc;

    x_plus0 = x_plus(end,:);

    if isempty(t_tot), t_end = 0; end
    t_tot = [t_tot; t_end + t];
    x_tot = [x_tot; x_sol];
    fprintf('  Step %d/30\n', i);
end

    function [lim, terminal, direction] = event_fn(~, x)
        q = x(1:3);
        s = func_gait_timing(q(1), q1_min, q1_max);
        if s >= 1, s = 1; end
        lim = s - 1;
        terminal = 1;
        direction = [];
    end
end
