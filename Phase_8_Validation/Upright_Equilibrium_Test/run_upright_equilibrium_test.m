
%% UPRIGHT EQUILIBRIUM VERIFICATION
% 3D X-Y Cart with an Inverted Spherical Pendulum
%
% Purpose:
% Verify that the Cartesian constrained model preserves the
% exact upright equilibrium under zero initial conditions.
%
% Existing project files and baseline results are not modified.

clear;
clc;
close all;

fprintf('\n============================================\n');
fprintf(' UPRIGHT EQUILIBRIUM VERIFICATION\n');
fprintf('============================================\n');

%% 1. Locate project folders

scriptDir = fileparts(mfilename('fullpath'));
validationDir = fileparts(scriptDir);
projectDir = fileparts(validationDir);

phase4Dir = fullfile(projectDir, ...
    'Phase_4_MATLAB_Simulation');

phase10Dir = fullfile(projectDir, ...
    'Phase_10_Control');

addpath(genpath(phase4Dir));

%% 2. Load physical parameters

p = system_parameters();

% Load the existing validated LQR controller.

controllerFile = fullfile(phase10Dir, ...
    'controller_data.mat');

if ~isfile(controllerFile)
    error(['Controller data not found. Run the existing ', ...
           'Phase_10_Control/control_design.m first.']);
end

loadedData = load(controllerFile,'controller');

controller = loadedData.controller;
K = controller.K;

% Use the force limit from the existing controller.

p.maximum_force = controller.maximum_force;

fprintf('\n--- SYSTEM PARAMETERS ---\n');

fprintf('Cart mass:       %.3f kg\n',p.M);
fprintf('Bob mass:        %.3f kg\n',p.m);
fprintf('Rod length:      %.3f m\n',p.L);
fprintf('Gravity:         %.3f m/s^2\n',p.g);
fprintf('Maximum force:   %.3f N/component\n', ...
    p.maximum_force);

%% 3. Define exact upright Cartesian initial conditions

% Plant state:
% z = [x; y; X; Y; Z; dx; dy; dX; dY; dZ]

% Cart starts at the origin.
% Bob starts directly above the cart.
% All translational velocities are zero.

z0 = [ ...
    0;
    0;
    0;
    0;
    p.L;
    0;
    0;
    0;
    0;
    0];

fprintf('\n--- INITIAL CONDITIONS ---\n');

fprintf('Cart X position: %.6f m\n',z0(1));
fprintf('Cart Y position: %.6f m\n',z0(2));

fprintf('Bob X position:  %.6f m\n',z0(3));
fprintf('Bob Y position:  %.6f m\n',z0(4));
fprintf('Bob Z position:  %.6f m\n',z0(5));

fprintf('Initial velocity components: zero\n');
fprintf('Initial inclination: 0 degrees\n');

%% 4. Simulation settings

timeVector = p.t_start:p.sample_time:p.t_end;

if timeVector(end) < p.t_end
    timeVector = [timeVector,p.t_end];
end

options = odeset( ...
    'RelTol',p.relative_tolerance, ...
    'AbsTol',p.absolute_tolerance, ...
    'MaxStep',p.sample_time);

%% 5. Run nonlinear controlled Cartesian simulation

fprintf('\nStarting upright equilibrium simulation...\n');

tic;

[time,state] = ode45( ...
    @(t,z) controlled_cartesian_equations_of_motion( ...
    t,z,p,K), ...
    timeVector,z0,options);

simulationTime = toc;

fprintf('Simulation completed in %.6f seconds.\n', ...
    simulationTime);

%% 6. Extract cart and bob positions

cartPosition = state(:,1:2);
bobPosition = state(:,3:5);

cartVelocity = state(:,6:7);
bobVelocity = state(:,8:10);

relativePosition = bobPosition - ...
    [cartPosition,zeros(size(cartPosition,1),1)];

%% 7. Calculate inclination

% Inclination is measured from the upward vertical.
% Azimuth is not evaluated because it is undefined
% for an exactly upright pendulum.

cosTheta = relativePosition(:,3)/p.L;

cosTheta = max(-1,min(1,cosTheta));

theta = acos(cosTheta);

thetaDegrees = rad2deg(theta);

%% 8. Calculate control forces

controlForce = zeros(length(time),2);

for k = 1:length(time)

    [~,force] = ...
        controlled_cartesian_equations_of_motion( ...
        time(k),state(k,:)',p,K);

    controlForce(k,:) = force';

end

Fx = controlForce(:,1);
Fy = controlForce(:,2);

%% 9. Verify rod-length constraint

rodLength = sqrt(sum(relativePosition.^2,2));

rodLengthError = rodLength-p.L;

maxRodError = max(abs(rodLengthError));

%% 10. Calculate equilibrium deviations

stateDeviation = state-z0';

maxStateDeviation = max(max(abs(stateDeviation)));

maxCartDisplacement = max(sqrt(sum(cartPosition.^2,2)));

maxBobHorizontalDisplacement = max(sqrt( ...
    relativePosition(:,1).^2 + ...
    relativePosition(:,2).^2));

maxInclination = max(abs(thetaDegrees));

maxFx = max(abs(Fx));
maxFy = max(abs(Fy));

%% 11. Simulation completion and verification

simulationCompleted = ...
    abs(time(end)-p.t_end) <= 1e-8;

equilibriumPreserved = ...
    maxStateDeviation <= 1e-8 && ...
    maxFx <= 1e-8 && ...
    maxFy <= 1e-8;

constraintSatisfied = maxRodError <= 1e-8;

%% 12. Print numerical results

fprintf('\n============================================\n');
fprintf(' UPRIGHT EQUILIBRIUM RESULTS\n');
fprintf('============================================\n');

fprintf('Simulation duration: %.4f s\n',time(end));
fprintf('Number of samples:   %d\n',length(time));

fprintf('\n--- EQUILIBRIUM DEVIATION ---\n');

fprintf('Maximum state deviation: %.6e\n', ...
    maxStateDeviation);

fprintf('Maximum cart displacement: %.6e m\n', ...
    maxCartDisplacement);

fprintf('Maximum bob horizontal displacement: %.6e m\n', ...
    maxBobHorizontalDisplacement);

fprintf('Maximum inclination: %.6e degrees\n', ...
    maxInclination);

fprintf('\n--- CONTROL EFFORT ---\n');

fprintf('Maximum |Fx|: %.6e N\n',maxFx);
fprintf('Maximum |Fy|: %.6e N\n',maxFy);

fprintf('\n--- ROD CONSTRAINT ---\n');

fprintf('Initial rod length: %.12f m\n',rodLength(1));
fprintf('Final rod length:   %.12f m\n',rodLength(end));

fprintf('Maximum rod length error: %.6e m\n', ...
    maxRodError);

fprintf('\n--- VERIFICATION STATUS ---\n');

fprintf('Simulation completed: %s\n', ...
    string(simulationCompleted));

fprintf('Equilibrium preserved: %s\n', ...
    string(equilibriumPreserved));

fprintf('Rod constraint satisfied: %s\n', ...
    string(constraintSatisfied));

%% 13. Create output directory

resultsDir = scriptDir;

%% 14. Plot state response

fig1 = figure( ...
    'Name','Upright Equilibrium State Response', ...
    'Color','w', ...
    'Position',[100 100 1100 800]);

tiledlayout(3,1,'TileSpacing','compact', ...
    'Padding','compact');

% Cart positions

nexttile;

plot(time,cartPosition(:,1),'LineWidth',2);
hold on;

plot(time,cartPosition(:,2),'--','LineWidth',2);

ylabel('Position (m)');
xlabel('Time (s)');

title('Cart X-Y Position');

legend('Cart X','Cart Y','Location','best');

grid on;
box on;

% Pendulum inclination

nexttile;

plot(time,thetaDegrees,'LineWidth',2);

ylabel('Inclination (deg)');
xlabel('Time (s)');

title('Pendulum Inclination');

grid on;
box on;

% Bob vertical position

nexttile;

plot(time,bobPosition(:,3),'LineWidth',2);
hold on;

yline(p.L,'k--','Initial height');

ylabel('Bob Z position (m)');
xlabel('Time (s)');

title('Bob Vertical Position');

grid on;
box on;

sgtitle('Upright Equilibrium: State Response', ...
    'FontWeight','bold');

exportgraphics(fig1, ...
    fullfile(resultsDir,'upright_equilibrium_states.png'), ...
    'Resolution',300);

%% 15. Plot LQR control forces

fig2 = figure( ...
    'Name','Upright Equilibrium Control Forces', ...
    'Color','w', ...
    'Position',[150 150 1100 650]);

tiledlayout(2,1,'TileSpacing','compact', ...
    'Padding','compact');

nexttile;

plot(time,Fx,'LineWidth',2);

yline(0,'k--');

ylabel('F_x (N)');
xlabel('Time (s)');

title('X-Axis LQR Control Force');

grid on;
box on;

nexttile;

plot(time,Fy,'LineWidth',2);

yline(0,'k--');

ylabel('F_y (N)');
xlabel('Time (s)');

title('Y-Axis LQR Control Force');

grid on;
box on;

sgtitle('LQR Control Effort at Upright Equilibrium', ...
    'FontWeight','bold');

exportgraphics(fig2, ...
    fullfile(resultsDir,'upright_equilibrium_control_forces.png'), ...
    'Resolution',300);

%% 16. Save numerical results

results.time = time;
results.states = state;

results.cart_position = cartPosition;
results.bob_position = bobPosition;

results.cart_velocity = cartVelocity;
results.bob_velocity = bobVelocity;

results.relative_position = relativePosition;

results.theta = theta;
results.theta_degrees = thetaDegrees;

results.control_force = controlForce;

results.rod_length = rodLength;
results.rod_length_error = rodLengthError;

results.max_state_deviation = maxStateDeviation;
results.max_cart_displacement = maxCartDisplacement;
results.max_bob_horizontal_displacement = ...
    maxBobHorizontalDisplacement;

results.max_inclination_degrees = maxInclination;

results.max_Fx = maxFx;
results.max_Fy = maxFy;

results.max_rod_error = maxRodError;

results.simulation_completed = simulationCompleted;
results.equilibrium_preserved = equilibriumPreserved;
results.constraint_satisfied = constraintSatisfied;

results.parameters = p;
results.controller = controller;

results.simulation_time = simulationTime;

save(fullfile(resultsDir, ...
    'upright_equilibrium_results.mat'),'results');

%% 17. Save verification summary

summaryFile = fullfile(resultsDir, ...
    'upright_equilibrium_verification.txt');

fid = fopen(summaryFile,'w');

if fid == -1
    error('Could not create verification summary file.');
end

fprintf(fid,'UPRIGHT EQUILIBRIUM VERIFICATION\n');
fprintf(fid,'============================================\n\n');

fprintf(fid,'Simulation duration: %.6f s\n',time(end));

fprintf(fid,'Maximum state deviation: %.12e\n', ...
    maxStateDeviation);

fprintf(fid,'Maximum cart displacement: %.12e m\n', ...
    maxCartDisplacement);

fprintf(fid,'Maximum bob horizontal displacement: %.12e m\n', ...
    maxBobHorizontalDisplacement);

fprintf(fid,'Maximum inclination: %.12e degrees\n', ...
    maxInclination);

fprintf(fid,'Maximum |Fx|: %.12e N\n',maxFx);
fprintf(fid,'Maximum |Fy|: %.12e N\n',maxFy);

fprintf(fid,'Maximum rod length error: %.12e m\n', ...
    maxRodError);

fprintf(fid,'Simulation completed: %s\n', ...
    string(simulationCompleted));

fprintf(fid,'Equilibrium preserved: %s\n', ...
    string(equilibriumPreserved));

fprintf(fid,'Rod constraint satisfied: %s\n', ...
    string(constraintSatisfied));

fclose(fid);

%% 18. Final status

fprintf('\n============================================\n');

if simulationCompleted && equilibriumPreserved && ...
        constraintSatisfied

    fprintf('UPRIGHT EQUILIBRIUM TEST: PASS\n');

else

    fprintf('UPRIGHT EQUILIBRIUM TEST: CHECK RESULTS\n');

end

fprintf('\nFiles saved in:\n%s\n',resultsDir);

fprintf('\n============================================\n');
