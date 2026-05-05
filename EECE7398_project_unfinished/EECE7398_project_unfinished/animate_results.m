%
% Input:
%       t: time(s) for the corresponding gait in x
%       x: [q1, q2, q3, dq1, dq2, dq3]
%
% angles are in radians, velocities are in rad/s
%

function animate_results(t,x)

% Time is always 0 at the begining of an ODE45 solution, so it is the most
% consistent way to seperate phases and steps
%
% Find index when time = 0:
ind0 = find(t == 0);
% Number of steps taken:
n = length(ind0);

% Add extra element to index to help with changing origin after each step
ind0(length(ind0)+1) = length(t)+1;

% Get model paramters
[r,m,Mh,Mt,l,g] = func_model_params;
params = [r,m,Mh,Mt,l,g];

%%% Estimate x axis limits for animation window
delta = 0.5;
%%% Estimate xlim using swing-foot at END of step 1 (true step length)
if n >= 2
    idx_end1 = ind0(2) - 1;   % last frame of step 1 (just before impact)
else
    idx_end1 = length(t);
end
[~,~,~,~,~, P2_end1] = func_compute_pMh_pMt_pm1_pm2_pcm_P2(x(idx_end1,1:3),x(idx_end1,4:6),params);
step_len = abs(P2_end1(1));    % physical step length in x [m]
xlim_min = -delta;
xlim_max = (n + 1) * step_len + delta;   % +1 step as right margin

% Wide figure so full walk is visible
fh = figure('Name','3 link biped model in the sagittal plane',...
    'Renderer','opengl',...
    'GraphicsSmoothing','on',...
    'Position',[50 200 1400 500]);
ah = axes('Box','on','XGrid','off','YGrid','off',...
    'DataAspectRatio',[1,1,1],'Parent',fh);
xlabel(ah,'[m]');
ylabel(ah,'[m]');
xlim(ah,[xlim_min, xlim_max]);
ylim(ah,[-0.3 2]);

hold(ah,'off'); % To animate

% Track which step we're in (1-indexed) so we can flip stance/swing roles
current_step = 1;
L_step = [0; 0];  % world position of current stance foot

for i = 1:length(t)
    
    q  = x(i,1:3);
    dq = x(i,4:6);
    
    [pMh,pMt,pm1,pm2,~, P2] = func_compute_pMh_pMt_pm1_pm2_pcm_P2(q,dq,params);
    
    % Detect start of a new step (time resets to 0)
    if current_step <= n && i == ind0(current_step + 1)
        % Swing foot of the last frame of the previous step → new stance foot
        j = i - 1;
        [~,~,~,~,~, P2_prev] = func_compute_pMh_pMt_pm1_pm2_pcm_P2(x(j,1:3),x(j,4:6),params);
        L_step = L_step + P2_prev;
        current_step = current_step + 1;
    end
    
    % After impact, legs swap roles every step.
    % Odd steps:  q1-leg = stance (red),  q1+q2-leg = swing (green)
    % Even steps: q1-leg = swing  (green), q1+q2-leg = stance (red)
    % This makes the alternating gait visually apparent.
    if mod(current_step, 2) == 1
        stance_color = [0.85 0.1 0.1];   % red
        swing_color  = [0.1 0.65 0.1];   % green
    else
        stance_color = [0.1 0.65 0.1];   % green
        swing_color  = [0.85 0.1 0.1];   % red
    end
    
    % Clear figure
    cla(ah);
    
    % Light ground line
    line(ah, [xlim_min, xlim_max], [0,0], 'Color',[0.75 0.75 0.75],'LineWidth',0.8);
    
    % Stance foot dot (world ground contact)
    line(ah, L_step(1), L_step(2), ...
        'Color', stance_color, 'Marker','.','MarkerSize',16)
    % Swing foot dot
    line(ah, L_step(1)+P2(1), L_step(2)+P2(2), ...
        'Color', swing_color,  'Marker','.','MarkerSize',16)
    
    % Stance leg: ground contact → hip
    line(ah, L_step(1)+[0,pMh(1)], L_step(2)+[0,pMh(2)], ...
        'Color', stance_color, 'LineStyle','--')
    % Torso: hip → torso tip
    line(ah, L_step(1)+[pMh(1),pMt(1)], L_step(2)+[pMh(2),pMt(2)], ...
        'Color','k','LineStyle','--')
    % Swing leg: hip → swing foot
    line(ah, L_step(1)+[pMh(1),P2(1)], L_step(2)+[pMh(2),P2(2)], ...
        'Color', swing_color, 'LineStyle','--')
    
    % Point masses
    line(ah, L_step(1)+pm1(1), L_step(2)+pm1(2), 'Color', stance_color, 'Marker','o')
    line(ah, L_step(1)+pm2(1), L_step(2)+pm2(2), 'Color', swing_color,  'Marker','o')
    line(ah, L_step(1)+pMh(1), L_step(2)+pMh(2), 'Color','k','Marker','o')
    line(ah, L_step(1)+pMt(1), L_step(2)+pMt(2), 'Color','k','Marker','o')
    
    drawnow limitrate
end

end