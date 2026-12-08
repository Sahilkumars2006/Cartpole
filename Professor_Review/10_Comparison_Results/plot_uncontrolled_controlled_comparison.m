
%% UNCONTROLLED VS CONTROLLED CARTESIAN SIMULATION
% 3D X-Y Cart with Inverted Spherical Pendulum
% Improved presentation-quality comparison plots

clear;
clc;
close all;

fprintf('\n============================================\n');
fprintf(' UNCONTROLLED VS CONTROLLED COMPARISON\n');
fprintf('============================================\n');

%% 1. Locate project directory

projectRoot = ...
    '/home/sahil/Documents/Multibody_CartPole/XY_Spherical_Pendulum';

uncontrolledFile = fullfile(projectRoot, ...
    'Results', 'MATLAB', ...
    'cartesian_simulation_results.mat');

controlledFile = fullfile(projectRoot, ...
    'Results', 'MATLAB', ...
    'controlled_simulation_results.mat');

% Save improved figures separately
outputDir = fullfile(projectRoot, ...
    'Professor_Review', 'Improved_Figures');

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

assert(isfile(uncontrolledFile), ...
    'Uncontrolled result file not found: %s', uncontrolledFile);

assert(isfile(controlledFile), ...
    'Controlled result file not found: %s', controlledFile);

%% 2. Load simulation results

U = load(uncontrolledFile);
C = load(controlledFile);

U = U.results;
C = C.results;

fprintf('\nSimulation result files loaded successfully.\n');

%% 3. Extract simulation data

timeU = U.time(:);
timeC = C.time(:);

thetaU = rad2deg(U.theta(:));
thetaC = rad2deg(C.theta(:));

cartU = U.cart_position;
cartC = C.cart_position;

forceC = C.control_force;

%% 4. Verify data dimensions

assert(size(cartU,2) == 2 && size(cartC,2) == 2, ...
    'Cart position arrays must have two columns.');

assert(size(forceC,2) == 2, ...
    'Control force array must have two columns.');

assert(length(timeU) == length(thetaU) && ...
       length(timeC) == length(thetaC), ...
    'Time and inclination dimensions do not match.');

assert(size(cartU,1) == length(timeU) && ...
       size(cartC,1) == length(timeC), ...
    'Cart position and time dimensions do not match.');

assert(size(forceC,1) == length(timeC), ...
    'Control force and time dimensions do not match.');

fprintf('Simulation data verified successfully.\n');

%% 5. Define consistent visual style

% Color definitions
blue   = [0.00 0.35 0.70];
orange = [0.90 0.40 0.10];
green  = [0.10 0.55 0.35];
red    = [0.75 0.15 0.15];
dark   = [0.15 0.15 0.15];
grey   = [0.55 0.55 0.55];

% Plot settings
fontName = 'Arial';
axisFontSize = 12;
labelFontSize = 13;
titleFontSize = 14;
lineWidth = 2.3;
forceLimit = 30;

timeLimit = max([timeU(end), timeC(end)]);

%% 6. Create comparison figure

fig = figure( ...
    'Name', 'Improved Uncontrolled vs Controlled Comparison', ...
    'Color', 'w', ...
    'Position', [60 60 1600 1000]);

tl = tiledlayout(fig, 2, 2, ...
    'TileSpacing', 'loose', ...
    'Padding', 'compact');

mainTitle = title(tl, ...
    '3D X-Y Cart with Inverted Spherical Pendulum', ...
    'FontSize', 21, ...
    'FontWeight', 'bold', ...
    'FontName', fontName);

mainTitle.Color = [0.05 0.05 0.05];

%% PANEL 1: Pendulum inclination

ax1 = nexttile(tl,1);

plot(ax1, timeU, thetaU, ...
    'Color', red, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'Uncontrolled');

hold(ax1,'on');

plot(ax1, timeC, thetaC, ...
    '--', ...
    'Color', blue, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'LQR Controlled');

xlabel(ax1, 'Time (s)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

ylabel(ax1, 'Inclination (degrees)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

title(ax1, 'Pendulum Stabilization', ...
    'FontSize', titleFontSize, 'FontWeight', 'bold');

legend(ax1, 'Location', 'best', ...
    'FontSize', 11, 'Box', 'on');

grid(ax1,'on');
box(ax1,'on');
xlim(ax1,[0 timeLimit]);

%% PANEL 2: Cart X-Y displacement

ax2 = nexttile(tl,2);

% X displacement
plot(ax2, timeU, cartU(:,1), ...
    '-', ...
    'Color', blue, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'X - Uncontrolled');

hold(ax2,'on');

plot(ax2, timeC, cartC(:,1), ...
    '--', ...
    'Color', blue, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'X - Controlled');

% Y displacement
plot(ax2, timeU, cartU(:,2), ...
    '-', ...
    'Color', orange, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'Y - Uncontrolled');

plot(ax2, timeC, cartC(:,2), ...
    '--', ...
    'Color', orange, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'Y - Controlled');

xlabel(ax2, 'Time (s)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

ylabel(ax2, 'Displacement (m)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

title(ax2, 'Cart X-Y Displacement', ...
    'FontSize', titleFontSize, 'FontWeight', 'bold');

legend(ax2, 'Location', 'best', ...
    'FontSize', 10, 'NumColumns', 2, 'Box', 'on');

grid(ax2,'on');
box(ax2,'on');
xlim(ax2,[0 timeLimit]);

%% PANEL 3: LQR control forces

ax3 = nexttile(tl,3);

plot(ax3, timeC, forceC(:,1), ...
    'Color', blue, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'F_x');

hold(ax3,'on');

plot(ax3, timeC, forceC(:,2), ...
    'Color', orange, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'F_y');

yline(ax3, forceLimit, '--', ...
    'Color', dark, ...
    'LineWidth', 1.5, ...
    'DisplayName', '+30 N limit');

yline(ax3, -forceLimit, '--', ...
    'Color', dark, ...
    'LineWidth', 1.5, ...
    'DisplayName', '-30 N limit');

xlabel(ax3, 'Time (s)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

ylabel(ax3, 'Control force (N)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

title(ax3, 'LQR Control Forces', ...
    'FontSize', titleFontSize, 'FontWeight', 'bold');

legend(ax3, 'Location', 'best', ...
    'FontSize', 10, 'Box', 'on');

grid(ax3,'on');
box(ax3,'on');
xlim(ax3,[0 timeLimit]);

%% PANEL 4: Cart trajectory

ax4 = nexttile(tl,4);

plot(ax4, cartU(:,1), cartU(:,2), ...
    'Color', red, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'Uncontrolled');

hold(ax4,'on');

plot(ax4, cartC(:,1), cartC(:,2), ...
    '--', ...
    'Color', blue, ...
    'LineWidth', lineWidth, ...
    'DisplayName', 'LQR Controlled');

plot(ax4, cartU(1,1), cartU(1,2), ...
    'ko', ...
    'MarkerSize', 8, ...
    'MarkerFaceColor', 'k', ...
    'DisplayName', 'Initial position');

plot(ax4, cartC(end,1), cartC(end,2), ...
    's', ...
    'Color', green, ...
    'MarkerSize', 8, ...
    'MarkerFaceColor', green, ...
    'DisplayName', 'Controlled final position');

xlabel(ax4, 'Cart X position (m)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

ylabel(ax4, 'Cart Y position (m)', ...
    'FontSize', labelFontSize, 'FontWeight', 'bold');

title(ax4, 'Cart Trajectory in X-Y Plane', ...
    'FontSize', titleFontSize, 'FontWeight', 'bold');

legend(ax4, 'Location', 'best', ...
    'FontSize', 9, 'Box', 'on');

grid(ax4,'on');
box(ax4,'on');
axis(ax4,'equal');


%% 7. Add zoomed view of final controlled trajectory

drawnow;

% Select the final 20% of the controlled simulation
finalStart = max(1, round(0.80 * size(cartC,1)));

finalX = cartC(finalStart:end,1);
finalY = cartC(finalStart:end,2);

% Determine zoom limits around the final trajectory
xRange = max(finalX) - min(finalX);
yRange = max(finalY) - min(finalY);

xMargin = max(0.20*xRange, 1e-6);
yMargin = max(0.20*yRange, 1e-6);

% Position inset in the upper-right portion of the panel
insetPosition = ax4.Position;

insetPosition(1) = insetPosition(1) + ...
    0.60 * insetPosition(3);

insetPosition(2) = insetPosition(2) + ...
    0.53 * insetPosition(4);

insetPosition(3) = 0.32 * insetPosition(3);
insetPosition(4) = 0.32 * insetPosition(4);

axInset = axes('Parent', fig, ...
    'Position', insetPosition, ...
    'Color', 'white');

plot(axInset, finalX, finalY, ...
    'Color', blue, ...
    'LineWidth', 1.8);

hold(axInset,'on');

plot(axInset, finalX(1), finalY(1), ...
    'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 4);

plot(axInset, finalX(end), finalY(end), ...
    's', 'Color', green, ...
    'MarkerFaceColor', green, 'MarkerSize', 5);

xlim(axInset, ...
    [min(finalX)-xMargin, max(finalX)+xMargin]);

ylim(axInset, ...
    [min(finalY)-yMargin, max(finalY)+yMargin]);

title(axInset, 'Final 20%: Controlled Motion', ...
    'FontSize', 8, ...
    'FontWeight', 'bold', ...
    'Color', 'black');

set(axInset, ...
    'FontName', fontName, ...
    'FontSize', 8, ...
    'LineWidth', 0.9, ...
    'XColor', 'black', ...
    'YColor', 'black');

grid(axInset,'on');
box(axInset,'on');
axis(axInset,'equal');

%% 8. Apply consistent formatting to main axes

mainAxes = [ax1 ax2 ax3 ax4];

set(mainAxes, ...
    'FontName', fontName, ...
    'FontSize', axisFontSize, ...
    'LineWidth', 1.2, ...
    'GridAlpha', 0.18, ...
    'MinorGridAlpha', 0.10, ...
    'XMinorGrid', 'on', ...
    'YMinorGrid', 'on', ...
    'Layer', 'top');

%% 9. Save improved comparison figures

pngFile = fullfile(outputDir, ...
    'Improved_Uncontrolled_Controlled_Comparison.png');

figFile = fullfile(outputDir, ...
    'Improved_Uncontrolled_Controlled_Comparison.fig');

exportgraphics(fig, pngFile, ...
    'Resolution', 300);

savefig(fig, figFile);

%% 10. Display numerical comparison

fprintf('\n============================================\n');
fprintf(' NUMERICAL COMPARISON RESULTS\n');
fprintf('============================================\n');

fprintf('Uncontrolled duration: %.2f s\n', timeU(end));
fprintf('Controlled duration:   %.2f s\n', timeC(end));

fprintf('\nPendulum inclination:\n');

fprintf('Initial: %.4f degrees\n', thetaU(1));
fprintf('Uncontrolled final: %.4f degrees\n', thetaU(end));
fprintf('Controlled final:   %.4f degrees\n', thetaC(end));

fprintf('\nControl forces:\n');

fprintf('Maximum |Fx|: %.4f N\n', max(abs(forceC(:,1))));
fprintf('Maximum |Fy|: %.4f N\n', max(abs(forceC(:,2))));

fprintf('\nConstraint errors:\n');

fprintf('Uncontrolled: %.6e m\n', U.max_rod_error);
fprintf('Controlled:   %.6e m\n', C.max_rod_error);

fprintf('\nEnergy balance errors:\n');

fprintf('Uncontrolled: %.6e J\n', U.max_energy_error);
fprintf('Controlled:   %.6e J\n', C.max_energy_error);

fprintf('\n============================================\n');
fprintf(' IMPROVED FIGURES SAVED SUCCESSFULLY\n');
fprintf('============================================\n');

fprintf('\nOutput directory:\n%s\n', outputDir);

fprintf('\nGenerated files:\n');
fprintf('1. Improved_Uncontrolled_Controlled_Comparison.png\n');
fprintf('2. Improved_Uncontrolled_Controlled_Comparison.fig\n');

fprintf('\n============================================\n');
