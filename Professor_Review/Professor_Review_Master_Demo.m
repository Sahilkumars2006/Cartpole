
%% ============================================================
%  PROFESSOR REVIEW - MASTER DEMONSTRATION
%  3D X-Y CART WITH INVERTED SPHERICAL PENDULUM
%
%  Guided presentation using previously validated results.
%  Does NOT rerun or overwrite the original simulations.
%% ============================================================

clc;

projectRoot = ...
    '/home/sahil/Documents/Multibody_CartPole/XY_Spherical_Pendulum';

reviewRoot = fullfile(projectRoot, 'Professor_Review');

fprintf('\n====================================================\n');
fprintf('  3D X-Y CART - PROFESSOR REVIEW DEMONSTRATION\n');
fprintf('====================================================\n');

assert(isfolder(reviewRoot), ...
    'Professor Review folder not found.');

fprintf('\nProject: 3D X-Y Cart with Inverted Spherical Pendulum\n');
fprintf('Demonstration mode: Presentation using saved results\n');

input('\nPress ENTER to begin the demonstration...');

%% 1. PHYSICAL SYSTEM

fprintf('\n\n===== 1. PHYSICAL SYSTEM =====\n');

edit(fullfile(reviewRoot, ...
    '01_Physical_System', 'system_description.md'));

input('Explain the physical system. Press ENTER to continue...');

%% 2. MATHEMATICAL MODEL

fprintf('\n\n===== 2. MATHEMATICAL MODEL =====\n');

edit(fullfile(reviewRoot, ...
    '02_Mathematical_Model', 'derivation.md'));

input('Explain the mathematical formulation. Press ENTER to continue...');

%% 3. SIMSCAPE MULTIBODY MODEL

fprintf('\n\n===== 3. SIMSCAPE MODEL =====\n');

simscapeFile = fullfile(reviewRoot, ...
    '03_Simscape_Model', ...
    'sm_inverted_spherical_pendulum.slx');

assert(isfile(simscapeFile), 'Simscape model not found.');

open_system(simscapeFile);

input('Explain the Simscape model. Press ENTER to continue...');

%% 4. UNCONTROLLED SYSTEM

fprintf('\n\n===== 4. UNCONTROLLED SIMULATION =====\n');

folder = fullfile(reviewRoot, '04_Uncontrolled_Simulation');

figure('Name', 'Uncontrolled Pendulum Response');
imshow(imread(fullfile(folder, ...
    'Phase_9_Stability_Inclination.png')));
title('Uncontrolled Pendulum Response');

input('Discuss uncontrolled motion. Press ENTER to continue...');

figure('Name', 'Energy Behaviour');
imshow(imread(fullfile(folder, ...
    'Phase_9_Energy_Components.png')));
title('Energy Components');

input('Discuss energy behaviour. Press ENTER to continue...');

%% 5. LQR CONTROLLER

fprintf('\n\n===== 5. LQR CONTROLLER DESIGN =====\n');

controllerFolder = fullfile(reviewRoot, '05_LQR_Controller');

edit(fullfile(controllerFolder, 'control_design.m'));

input('Explain LQR design and feedback. Press ENTER to continue...');

%% 6. CONTROLLED SYSTEM

fprintf('\n\n===== 6. CONTROLLED SIMULATION =====\n');

folder = fullfile(reviewRoot, '06_Controlled_Simulation');

figure('Name', 'Controlled Pendulum Stabilization');
imshow(imread(fullfile(folder, ...
    'Phase_8_Pendulum_Stabilization.png')));
title('LQR Pendulum Stabilization');

figure('Name', 'Cart X-Y Trajectory');
imshow(imread(fullfile(folder, ...
    'Phase_8_Cart_XY_Trajectory.png')));
title('Cart X-Y Motion');

figure('Name', 'Control Forces');
imshow(imread(fullfile(folder, ...
    'Phase_8_Control_Forces.png')));
title('LQR Control Forces');

input('Explain stabilization and control forces. Press ENTER...');

%% 7. MODEL VALIDATION

fprintf('\n\n===== 7. MODEL VALIDATION =====\n');

validationFolder = fullfile(reviewRoot, ...
    '07_Model_Validation');

edit(fullfile(validationFolder, ...
    'compare_matlab_simscape.m'));

input('Explain model validation. Press ENTER to continue...');

verificationFile = fullfile(validationFolder, ...
    'verification_results.mat');

verificationData = load(verificationFile);

fprintf('\nMathematical verification results loaded.\n');
disp(fieldnames(verificationData));

%% 8. ADVANCED ANALYSIS

fprintf('\n\n===== 8. ADVANCED ANALYSIS =====\n');

folder = fullfile(reviewRoot, '08_Advanced_Analysis');

figure('Name', 'Global Sensitivity');
imshow(imread(fullfile(folder, ...
    'Phase_9_20_Global_Sensitivity_Overview.png')));
title('Global Sensitivity Analysis');

figure('Name', 'Stabilization Boundary');
imshow(imread(fullfile(folder, ...
    'Phase_10_21_RefinedStabilizationBoundary.png')));
title('Stabilization Boundary');

figure('Name', 'Final Control Validation');
imshow(imread(fullfile(folder, ...
    'Phase_10_25_Final_Control_Validation.png')));
title('Final Control Validation');

input('Explain sensitivity and robustness. Press ENTER...');

%% 9. INTERACTIVE DEMONSTRATION

fprintf('\n\n===== 9. INTERACTIVE DEMONSTRATION =====\n');

demoFile = fullfile(reviewRoot, ...
    '09_Interactive_Demonstration', ...
    'XY_Spherical_Pendulum_Demo.m');

edit(demoFile);

fprintf('\nInteractive demonstration file opened.\n');
fprintf('Run the demo function from the MATLAB Editor when ready.\n');

input('After completing the interactive demo, press ENTER...');

%% 10. UNCONTROLLED VS CONTROLLED COMPARISON

fprintf('\n\n===== 10. FINAL COMPARISON =====\n');

comparisonFolder = fullfile(reviewRoot, ...
    '10_Comparison_Results');

comparisonFigure = fullfile(comparisonFolder, ...
    'Uncontrolled_Controlled_Comparison.fig');

openfig(comparisonFigure);

input('Discuss the comparison plots. Press ENTER for animation...');

videoFile = fullfile(comparisonFolder, ...
    'Uncontrolled_vs_Controlled_3D_Animation.avi');

assert(isfile(videoFile), 'Comparison animation not found.');

implay(videoFile);

fprintf('\n3D comparison animation opened.\n');

%% COMPLETION

fprintf('\n====================================================\n');
fprintf('  PROFESSOR REVIEW DEMONSTRATION COMPLETED\n');
fprintf('====================================================\n');

fprintf('\nKey results:\n');
fprintf('Uncontrolled final inclination: 83.8006 degrees\n');
fprintf('Controlled final inclination:   Approximately 0 degrees\n');
fprintf('Maximum X force:                 7.5035 N\n');
fprintf('Maximum Y force:                 4.3321 N\n');
fprintf('Controller:                      Two-input LQR\n');

fprintf('\nAll demonstration stages completed.\n');
fprintf('====================================================\n');
