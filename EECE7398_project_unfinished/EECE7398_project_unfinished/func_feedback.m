
% Compute control action using feedback linearization
%
% Inputs:
%       x: states
%           q1
%           q2
%           q3
%           dq1
%           dq2
%           dq3
%       alpha: Bezier coefficients for q2 and q3
%           alpha2 (1st to 5th coefficients)
%           alpha3 (1st to 5th coefficients)
%       s_params: for gait timing
%           q1_min
%           delq
%
% Outputs:
%       u: control action
%
function u = func_feedback(x,alpha,s_params)
% gains
% Gains tuned so closed-loop ωn ≈ 5 rad/s (ζ=1, critically damped)
% kp = ωn² = 25,  kd = 2·ζ·ωn = 10
% Keeping ωn close to pendulum freq (√g/r ≈ 3.1 rad/s) prevents ODE stiffness
kp1 = 5000;
kp2 = 5000;
kd1 = 250;
kd2 = 250;

% Seperating inputs
q = x(1:3);
dq = x(4:6);

% Get model parameters
[r,m,Mh,Mt,l,g] = func_model_params;
params = [r,m,Mh,Mt,l,g];

% Seperate Bezier coefficients
alpha2 = alpha(1:5);
alpha3 = alpha(6:10);

% Seperate s_params
q1_min = s_params(1);
q1_max = s_params(2);
delq = q1_max - q1_min;

% Gait timing variable
% Inputs:
%       q1
%       q1_min
%       delq
s = func_gait_timing(q(1), q1_min, q1_max);
% Clamp s to [0,1] — same as func_zero_dynamics.m
% Without clamping, Bezier extrapolates wildly when q1 drifts outside gait range
if s >= 1;  s = 1;  end
if s <= 0;  s = 0;  end

% Building output function
%       y = h(x) = Hq - hd

% Get D,C,G,B matrices
% Inputs:
%       q = [q1, q2, q3]
%       dq = [dq1, dq2, dq3]
%       params = [r,m,Mh,Mt,l,g]
[D,C,G,B] = func_compute_D_C_G_B(q,dq,params);

% Defining fx and gx
% Control-affine form:  dx/dt = fx + gx*u
% fx: drift vector field  (unforced dynamics)  [dq; D\(-C*dq - G)]
% gx: input vector field  (how u enters)        [0_{3x2}; D\B]
fx = [dq; D\(-C*dq - G)];
gx = [zeros(3,2); D\B];

% find y
% Desired joint trajectories from Bezier polynomials evaluated at current s
b2 = bezier(s, 4, alpha2);   % desired q2
b3 = bezier(s, 4, alpha3);   % desired q3
h = [q(2) - b2; q(3) - b3];         
y = h;

% Calculating y_dot
% Jacobian of h w.r.t. full state x = [q1,q2,q3,dq1,dq2,dq3]  (2x6)
% h1 = q2 - b2(s):  dh1/dq2=1, dh1/dq1 = -db2/ds * ds/dq1 = -(db2/ds)/delq
% h2 = q3 - b3(s):  dh2/dq3=1, dh2/dq1 = -db3/ds * ds/dq1 = -(db3/ds)/delq
% velocity states [dq1,dq2,dq3] do not appear in h directly -> last 3 cols = 0
dh_dx = [0, 1, 0, 0, 0, 0; ...   % row 1: h1 = q2-b2(s)
         0, 0, 1, 0, 0, 0];      % row 2: h2 = q3-b3(s)
dh_dx(1,1) = -d_ds_bezier(s, 4, alpha2) / delq;   % chain rule: dh1/dq1
dh_dx(2,1) = -d_ds_bezier(s, 4, alpha3) / delq;   % chain rule: dh2/dq1
% First Lie derivative: ydot = Lfh = dh/dx * fx
Lfh = dh_dx * fx;
dy = Lfh;

%%%% PD controller
Kp = [kp1,0; 0,kp2];
Kd = [kd1,0; 0,kd2];
% Virtual PD control input: drives y->0 and dy->0 exponentially
% v = yddot_desired = -Kp*y - Kd*ydot
v = -Kp*y - Kd*dy;

%%%% Feedback linerization:
dLfh = func_compute_dLfh([s,delq],dq(1),[alpha2,alpha3]);
% Second Lie derivatives (from pre-computed symbolic Jacobian dLfh)
% L2fh   = d(Lfh)/dx * fx   ->  yddotfree (unforced 2nd derivative of output)
% LgLfh  = d(Lfh)/dx * gx   ->  how u appears in yddot (decoupling matrix)
L2fh  = dLfh * fx;    % 2x1
LgLfh = dLfh * gx;   % 2x2

% Feedback linearization: set yddot = v  =>  L2fh + LgLfh*u = v
% Solve for u:  u = LgLfh \ (v - L2fh)
%
% Singularity guard: if LgLfh is near-singular (det ≈ 0), the backslash
% produces Inf/NaN which overflows the ODE. Fall back to passive (u=0).
if abs(det(LgLfh)) < 1e-6
    u = [0; 0];   % passive fallback - let robot coast through singular config
else
    u = LgLfh \ (v - L2fh);
end

end