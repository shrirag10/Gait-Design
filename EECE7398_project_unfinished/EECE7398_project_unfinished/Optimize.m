% Optimize intial conditions for ZD states and Bezier coeffs using fmincon
%
% Zero dynamics simulator takes pre-impact condition so that should be I.C.
% for fmincon as well

%------------------------------------------------------------------------%

%[q1, dq1] pre impact conditions - should be negative for both
z_minus = [-0.2481, -2.0];

% Bezier coefficients
alpha = [0.4525, 0.7482, 0.5500];             %for q2 - alpha 3rd - 5th
gamma = [1.2906, 1.3564, 1.2224];          %for q3 - alpha 3rd - 5th


%   f0 = [q10, dq10, alpha(3-5)_q2, alpha(3-5)_q3]
%       q10: pre-impact inital angle for q1
%       dq10: pre-impact inital velocity for dq1
%       alpha(3-5)_q2:
%                   3rd to 5th Bezier coefficient for q2
%       alpha(3-5)_q3:
%                   3rd to 5th Bezier coefficient for q3
%
f0 = [z_minus, alpha, gamma];   %parameters that need to be optimized

%------------------------------------------------------------------------%

% Lower and upper bounds for optimizer - [q1 q1_dot, alpha q2, alpha q3]
%
% epsilon for angles
eps = 0.15;
% epsilon for velocity
eps_v = 1.5;
lb = [z_minus(1)-eps, z_minus(2)-eps_v, alpha-eps, gamma-eps];
ub = [z_minus(1)+eps, z_minus(2)+eps_v, alpha+eps, gamma+eps];

%------------------------------------------------------------------------%

%%%% Run optimizer

% Options:
opts = optimoptions('fmincon','Algorithm','interior-point',...
                    'MaxIterations',1000,...
                    'StepTolerance',1e-6,...
                    'FunctionTolerance',1e-2);
opts.Display = 'iter';


% using only bounds and nonlinear contraints
%
% Outputs: f - optimized parameters [qt, dqt, qt_LR_max, alphaR, alphaL]
%          J - Cost to minimize
%
[f, J] = fmincon(@(f) pass_cost_ZD(f), f0, [],[],[],[], lb,ub, @confuneq,opts);

% Compute final step stats from the optimized f
[~, z_sol_final] = sim_zero_dynamics(f);
n_ode_pts = size(z_sol_final, 1);
z_i_final = f(1:2);
z_f_final = z_sol_final(end,:);

% Physical step length in meters (horizontal distance between foot placements)
%
% At pre-impact:  stance foot is at origin (0,0)
%                 hip position:       pMh_x = r * sin(q1)
%                 swing foot tip:     P2_x  = r*sin(q1) + r*sin(q1 - q2)
%
% step_length = | P2_x - 0 |
%
[r_val, ~, ~, ~, ~, ~] = func_model_params;
alpha2_full = [-f(5)+2*f(3), -f(4)+2*f(3), f(3:5)];  % reconstruct full alpha2
q1_end = z_sol_final(end, 1);   % pre-impact q1 (from ZD solution)
q2_end = alpha2_full(5);        % q2 at s=1 = last Bezier coefficient alpha2(M)
step_length_m = abs(r_val*sin(q1_end) + r_val*sin(q1_end - q2_end));

disp('solution found!');
fprintf('\n==========================================\n');
fprintf('Final Optimized Cost J (avg/step) = %.6f\n',  J);
fprintf('Step Length (physical)            = %.4f m\n', step_length_m);
fprintf('Step Length (ODE integration pts) = %d\n',     n_ode_pts);
fprintf('Periodicity Error:   dq1  = %.2e  |  ddq1 = %.2e\n', ...
        abs(z_i_final(1) - z_f_final(1)), abs(z_i_final(2) - z_f_final(2)));
fprintf('==========================================\n');

f

% Function only exists to pass cost as a scalar output for fmincon, actual
% cost calculation happends in func_cost_ZD
%
function J = pass_cost_ZD(y)

[J, ~] = func_cost_ZD(y);

end

%------------------------------------------------------------------------%

% Simulate a single step of zero dynamics and get cost
%
% Inputs: [z_plus, a, s_params]
%       z_plus: [q1, dq1] post impact condition
%       a: [alpha2, alpha3] Bezier coefficients for q2 and q3
%       s_params: [q1_min, q1_max]
%
% Outputs: [J, z_sol]
%       J: Cost
%       z_sol: solution to zero dynamics ODE45
%
function [J, z_sol] = func_cost_ZD(f)

%%%% Simulate

% Simulation of a single step of ZD to using preimpact conditions
%   applies impact first then simulates zero dynamics
%
% Inputs: f = [q10, dq10, alpha(3-5)_q2, alpha(3-5)_q3]
%       q10: pre-impact inital angle for q1
%       dq10: pre-impact inital velocity for dq1
%       alpha(3-5)_q2:
%                   3rd to 5th Bezier coefficient for q2
%       alpha(3-5)_q3:
%                   3rd to 5th Bezier coefficient for q3
%
% Outputs:
%       t_sol - time (s) of zero dynamics
%       z_sol - [q1, dq1] post impact dynamics
%
[t_sol, z_sol] = sim_zero_dynamics(f);

%%%% Compute cost

% Variables needed to compute control action
q1_min = -f(1);
q1_max = f(1);

s_params = [q1_min, q1_max];

alpha2 = [-f(5)+2*f(3), -f(4)+2*f(3), f(3:5)];
alpha3 = [-f(8)+2*f(6), -f(7)+2*f(6), f(6:8)];

a = [alpha2, alpha3];

J = 0;
for i = 1:length(t_sol)
    % Post compute control action
    %
    % Inputs: [z, a, s_params]
    %       z: [q1, dq1]
    %       a: [alpha2, alpha3] - 1st to 5th Bezier coefficient for q2 and q3
    %       s_params: [q1_min, q1_max]
    %
    % Output:
    %       u: control action
    %
    u = func_compute_control_action(z_sol(i,:),a,s_params);
    
    % Cost = sum of norms of control action
    J = J + norm(u)^2;
end

% Normalize by number of ODE steps → average cost per timestep
% This prevents J from artificially growing with ODE step count
n_steps = length(t_sol);
J = J / n_steps;

% Print cost J at each function evaluation
fprintf('  [Cost Eval] J = %.6f   (ODE steps = %d)\n', J, n_steps);

end

%------------------------------------------------------------------------%

% Nonlinear constraint for optimizer
%
% Inputs: f: [q1, dq1, alpha2(3:5), alpha3(3:5)]
%
% Output: [c, ceq]
%       c: nonlinear inequality contraint
%       ceq: nonlinear equality contraint
%
function [c,ceq] = confuneq(f)

z_i = f(1:2);       %Pre-impact states

% Simulation of a single step of ZD to using preimpact conditions
%   applies impact first then simulates zero dynamics
%
% Inputs: f = [q10, dq10, alpha(3-5)_q2, alpha(3-5)_q3]
%       q10: pre-impact inital angle for q1
%       dq10: pre-impact inital velocity for dq1
%       alpha(3-5)_q2:
%                   3rd to 5th Bezier coefficient for q2
%       alpha(3-5)_q3:
%                   3rd to 5th Bezier coefficient for q3
%
% Outputs:
%       t_sol - time (s) of zero dynamics
%       z_sol - [q1, dq1] post impact dynamics
%
[~, z_sol] = sim_zero_dynamics(f);

z_f = z_sol(end,:);     %final values after swing phase and right before the next impact

% Print step length (number of ODE45 time points in one swing phase)
step_length = size(z_sol, 1);
fprintf('  [Constraint] Step Length (ODE pts) = %d  |  z_i=[%.4f, %.4f]  z_f=[%.4f, %.4f]\n', ...
        step_length, z_i(1), z_i(2), z_f(1), z_f(2));

% Nonlinear inequality constraints
c = [];
% Nonlinear equality constraints
ceq = [norm(z_i(1) - z_f(1)); norm(z_i(2) - z_f(2))]; 
% Force pre-impact condition and final solution of ODE45 to be the same

end

