
%% RUN_COMPARE_HOSM.m

mdl = 'UAV_Formation_MF_R2025a';

P0 = evalin('base','P');

load_system(mdl);

%% CASE 1: WITH HOSM

P_with = P0;

% Enable HOSM for all 3 UAVs
P_with.useHOSM = [1 1 1];

in1 = Simulink.SimulationInput(mdl);
in1 = in1.setVariable('P',P_with);

outWith = sim(in1);

%% CASE 2: WITHOUT HOSM

P_without = P0;

% Disable HOSM for all 3 UAVs
P_without.useHOSM = [0 0 0];

in2 = Simulink.SimulationInput(mdl);
in2 = in2.setVariable('P',P_without);

outWithout = sim(in2);

% %% SAVE RESULTS
% 
% save('COMPARE_HOSM_RESULTS.mat', ...
%     'outWith','outWithout', ...
%     'P_with','P_without');

%% PLOT COMPARISON

PLOT_COMPARE_HOSM(outWith,outWithout);

function PLOT_COMPARE_HOSM(outWith,outWithout)
% Compare 3D trajectories with/without HOSM
% Compatible with MATLAB R2025a

%% 1. Read simulation data
Xwith = outWith.get('uav_X');
Xwithout = outWithout.get('uav_X');

assert(isa(Xwith,'timeseries') && ...
       isa(Xwithout,'timeseries'), ...
       'uav_X must be a timeseries.');

A = squeeze(Xwith.Data);
B = squeeze(Xwithout.Data);

tw = Xwith.Time(:);
tn = Xwithout.Time(:);

% Correct orientation if necessary
if size(A,1) ~= numel(tw)
    A = A.';
end
if size(B,1) ~= numel(tn)
    B = B.';
end

assert(size(A,2)==36 && size(B,2)==36, ...
    'Expected 36 UAV state columns.');

%% 2. Create figure
fig = figure('Name','Compare HOSM Trajectories', ...
    'Color','w','WindowStyle','docked');

ax = axes('Parent',fig);
hold(ax,'on');
grid(ax,'on');
box(ax,'on');

set(ax,'Color','w', ...
    'XColor','k','YColor','k','ZColor','k', ...
    'GridAlpha',0.25, ...
    'FontSize',11);

%% 3. Colors
cLeader = [1 0 0];
cF1 = [0 0.8 0];
cF2 = [0 0 1];

%% 4. Leader trajectory
h1 = plot3(ax, ...
    A(:,1),A(:,2),A(:,3), ...
    '-','Color',cLeader,'LineWidth',2);

%% 5. Follower 1 - with estimation
h2 = plot3(ax, ...
    A(:,13),A(:,14),A(:,15), ...
    '-','Color',cF1,'LineWidth',2);

%% 6. Follower 2 - with estimation
h3 = plot3(ax, ...
    A(:,25),A(:,26),A(:,27), ...
    '-','Color',cF2,'LineWidth',2);

%% 7. Follower 1 - without estimation
h4 = plot3(ax, ...
    B(:,13),B(:,14),B(:,15), ...
    '--','Color',cF1,'LineWidth',1.8);

%% 8. Follower 2 - without estimation
h5 = plot3(ax, ...
    B(:,25),B(:,26),B(:,27), ...
    '--','Color',cF2,'LineWidth',1.8);

%% 9. Axes
xlabel(ax,'x_E (m)','FontSize',12);
ylabel(ax,'y_E (m)','FontSize',12);
zlabel(ax,'z_E (m)','FontSize',12);

title(ax,'3D UAV Formation: With vs Without HOSM');

axis(ax,'equal');
view(ax,35,25);

%% 10. Legend
legend(ax,[h1 h2 h3 h4 h5], ...
    {'Leader', ...
     'Follower 1 (with estimation)', ...
     'Follower 2 (with estimation)', ...
     'Follower 1 (without estimation)', ...
     'Follower 2 (without estimation)'}, ...
     'Location','northeast', ...
     'Color','w', ...
     'TextColor','k', ...
     'AutoUpdate','off');

rotate3d(fig,'on');

end
