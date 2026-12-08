
%% REGENERATE PHASE 8 FIGURES
% Uses the original 5-degree MATLAB-Simulink validation dataset.
% Original data and PNG files are not modified.

clear; clc; close all;

projectRoot = ...
    '/home/sahil/Documents/Multibody_CartPole/XY_Spherical_Pendulum';

cd(projectRoot);

dataFile = fullfile(projectRoot, ...
    'Phase_8_Validation', ...
    'phase_8_three_model_validation.mat');

outputDir = fullfile(projectRoot, ...
    'Phase_8_Validation', 'Improved_Figures');

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

S = load(dataFile);
v = S.validation;

t = v.time;
M = v.matlab_states;
T = v.simulink_states;

% State ordering:
% [x y X Y Z dx dy dX dY dZ]

thetaM = atan2d( ...
    hypot(M(:,3)-M(:,1), M(:,4)-M(:,2)), M(:,5));

thetaT = atan2d( ...
    hypot(T(:,3)-T(:,1), T(:,4)-T(:,2)), T(:,5));

%% Common plotting style

fontName = 'Arial';
fontSize = 12;

blue = [0.00 0.35 0.70];
orange = [0.90 0.35 0.10];
green = [0.10 0.55 0.35];

%% FIGURE 1: PENDULUM STABILIZATION

f1 = figure('Color','w','Position',[100 100 1000 600]);

plot(t, thetaM, 'Color',blue,'LineWidth',2.3);
hold on;
plot(t, thetaT, '--','Color',orange,'LineWidth',1.8);

grid on;
box on;

xlabel('Time (s)');
ylabel('Inclination (deg)');
title('LQR Stabilization of the Inverted Spherical Pendulum');

legend('MATLAB','Simulink', ...
    'Location','northeast');

set(gca,'FontName',fontName,'FontSize',fontSize, ...
    'LineWidth',1.1,'GridAlpha',0.22);

exportgraphics(f1,fullfile(outputDir, ...
    'Phase_8_Pendulum_Stabilization.png'), ...
    'Resolution',300);

savefig(f1,fullfile(outputDir, ...
    'Phase_8_Pendulum_Stabilization.fig'));

%% FIGURE 2: CART X-Y TRAJECTORY

f2 = figure('Color','w','Position',[150 120 850 700]);

plot(M(:,1),M(:,2),'-','Color',blue,'LineWidth',2.3);
hold on;
plot(T(:,1),T(:,2),'--','Color',orange,'LineWidth',1.8);

plot(0,0,'ko','MarkerFaceColor',green,'MarkerSize',7);

grid on;
box on;
axis equal;

xlabel('Cart X Position (m)');
ylabel('Cart Y Position (m)');
title('Cart X-Y Trajectory During LQR Stabilization');

legend('MATLAB','Simulink','Initial Position', ...
    'Location','best');

set(gca,'FontName',fontName,'FontSize',fontSize, ...
    'LineWidth',1.1,'GridAlpha',0.22);

exportgraphics(f2,fullfile(outputDir, ...
    'Phase_8_Cart_XY_Trajectory.png'), ...
    'Resolution',300);

savefig(f2,fullfile(outputDir, ...
    'Phase_8_Cart_XY_Trajectory.fig'));

%% FIGURE 3: CONTROL FORCES

f3 = figure('Color','w','Position',[180 140 1000 650]);

tiledlayout(2,1,'TileSpacing','compact','Padding','compact');

nexttile;
plot(t,v.matlab_control_force(:,1), ...
    'Color',blue,'LineWidth',2.1);
hold on;
plot(t,v.simulink_control_force(:,1), ...
    '--','Color',orange,'LineWidth',1.7);
ylabel('F_x (N)');
title('X-Axis Control Force');
legend('MATLAB','Simulink','Location','best');
grid on;
box on;

nexttile;
plot(t,v.matlab_control_force(:,2), ...
    'Color',blue,'LineWidth',2.1);
hold on;
plot(t,v.simulink_control_force(:,2), ...
    '--','Color',orange,'LineWidth',1.7);
xlabel('Time (s)');
ylabel('F_y (N)');
title('Y-Axis Control Force');
legend('MATLAB','Simulink','Location','best');
grid on;
box on;

set(findall(f3,'Type','axes'), ...
    'FontName',fontName,'FontSize',fontSize, ...
    'LineWidth',1.1,'GridAlpha',0.22);

sgtitle('LQR Control Forces in the X and Y Directions', ...
    'FontWeight','bold');

exportgraphics(f3,fullfile(outputDir, ...
    'Phase_8_Control_Forces.png'), ...
    'Resolution',300);

savefig(f3,fullfile(outputDir, ...
    'Phase_8_Control_Forces.fig'));

fprintf('\n====================================\n');
fprintf('PHASE 8 FIGURES REGENERATED\n');
fprintf('====================================\n');
fprintf('Output folder:\n%s\n',outputDir);
fprintf('Resolution: 300 DPI\n');
fprintf('Files generated: 3 PNG + 3 FIG\n');
