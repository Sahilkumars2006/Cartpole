
%% 3D ANIMATION: UNCONTROLLED VS LQR CONTROLLED
% Mathematical Modelling, Simulation and Analysis of a
% 3D X-Y Cart with an Inverted Spherical Pendulum
%
% Uses saved Cartesian simulation results.
% Generates synchronized side-by-side 3D animation.
% Original simulation results are not modified.

clear;
clc;
close all;

fprintf('\n============================================\n');
fprintf(' 3D CART-PENDULUM COMPARISON ANIMATION\n');
fprintf('============================================\n');

%% 1. PROJECT PATHS

projectRoot = ...
    '/home/sahil/Documents/Multibody_CartPole/XY_Spherical_Pendulum';

uncontrolledFile = fullfile(projectRoot, ...
    'Results', 'MATLAB', ...
    'cartesian_simulation_results.mat');

controlledFile = fullfile(projectRoot, ...
    'Results', 'MATLAB', ...
    'controlled_simulation_results.mat');

outputDir = fullfile(projectRoot, ...
    'Professor_Review', ...
    '10_Comparison_Results');

if ~exist(outputDir, 'dir')
    mkdir(outputDir);
end

assert(isfile(uncontrolledFile), ...
    'Uncontrolled results file not found.');

assert(isfile(controlledFile), ...
    'Controlled results file not found.');

%% 2. LOAD SIMULATION RESULTS

tempU = load(uncontrolledFile);
tempC = load(controlledFile);

U = tempU.results;
C = tempC.results;

timeU = U.time;
timeC = C.time;

cartU = U.cart_position;
cartC = C.cart_position;

bobU = U.bob_position;
bobC = C.bob_position;

thetaU = rad2deg(U.theta);
thetaC = rad2deg(C.theta);

assert(numel(timeU) == numel(timeC), ...
    'Time arrays have different lengths.');

assert(size(cartU,2) == 2 && size(cartC,2) == 2, ...
    'Cart position arrays must have two columns.');

assert(size(bobU,2) == 3 && size(bobC,2) == 3, ...
    'Bob position arrays must have three columns.');

fprintf('Simulation data loaded successfully.\n');

%% 3. ANIMATION CONFIGURATION

cartLength = 0.70;
cartWidth = 0.50;

cartBottom = -0.16;
cartTop = 0.00;

frameRate = 50;

% Select every second simulation sample.
frameIndices = unique([1:2:numel(timeU), numel(timeU)]);

totalFrames = numel(frameIndices);

videoFile = fullfile(outputDir, ...
    'Uncontrolled_vs_Controlled_3D_Animation.avi');

snapshotFile = fullfile(outputDir, ...
    '3D_Comparison_Initial_Frame.png');

%% 4. COMMON AXIS LIMITS

allX = [cartU(:,1); cartC(:,1); bobU(:,1); bobC(:,1)];
allY = [cartU(:,2); cartC(:,2); bobU(:,2); bobC(:,2)];
allZ = [bobU(:,3); bobC(:,3)];

xPadding = 0.35;
yPadding = 0.35;

xLimits = [min(allX)-xPadding, max(allX)+xPadding];
yLimits = [min(allY)-yPadding, max(allY)+yPadding];

zLimits = [min(-0.25,min(allZ)-0.2), ...
           max(1.2,max(allZ)+0.2)];

%% 5. CREATE FIGURE

fig = figure( ...
    'Name', 'Uncontrolled vs Controlled 3D Pendulum', ...
    'Color', 'w', ...
    'Position', [80 100 1500 750], ...
    'Resize', 'off', ...
    'MenuBar', 'none', ...
    'ToolBar', 'none');

tl = tiledlayout(fig,1,2, ...
    'TileSpacing','compact', ...
    'Padding','compact');

title(tl, ...
    '3D X-Y Cart with Inverted Spherical Pendulum', ...
    'FontSize',19, ...
    'FontWeight','bold');

faces = [
    1 2 3 4
    5 6 7 8
    1 2 6 5
    2 3 7 6
    3 4 8 7
    4 1 5 8
];

%% 6. UNCONTROLLED SYSTEM PANEL

ax1 = nexttile;
hold(ax1,'on');

hCartU = patch(ax1, ...
    'Vertices',cartVertices(cartU(1,1),cartU(1,2), ...
    cartLength,cartWidth,cartBottom,cartTop), ...
    'Faces',faces, ...
    'FaceColor',[0.25 0.55 0.85], ...
    'EdgeColor','k', ...
    'LineWidth',1.2);

hTrailU = animatedline(ax1, ...
    'Color',[0.1 0.35 0.8], ...
    'LineWidth',1.5);

hRodU = plot3(ax1, ...
    [cartU(1,1),bobU(1,1)], ...
    [cartU(1,2),bobU(1,2)], ...
    [0,bobU(1,3)], ...
    'Color',[0.1 0.1 0.1], ...
    'LineWidth',4);

hBobU = plot3(ax1, ...
    bobU(1,1),bobU(1,2),bobU(1,3), ...
    'o', ...
    'MarkerSize',13, ...
    'MarkerFaceColor',[0.9 0.25 0.2], ...
    'MarkerEdgeColor','k');

hPivotU = plot3(ax1, ...
    cartU(1,1),cartU(1,2),0, ...
    'ko', ...
    'MarkerFaceColor','k', ...
    'MarkerSize',6);

title(ax1,'UNCONTROLLED SYSTEM', ...
    'FontSize',14,'FontWeight','bold');

xlabel(ax1,'X position (m)');
ylabel(ax1,'Y position (m)');
zlabel(ax1,'Z position (m)');

xlim(ax1,xLimits);
ylim(ax1,yLimits);
zlim(ax1,zLimits);

grid(ax1,'on');
box(ax1,'on');
axis(ax1,'equal');
view(ax1,35,24);

legend(ax1,[hCartU hRodU hBobU], ...
    {'Cart','Pendulum rod','Bob'}, ...
    'Location','best');

%% 7. CONTROLLED SYSTEM PANEL

ax2 = nexttile;
hold(ax2,'on');

hCartC = patch(ax2, ...
    'Vertices',cartVertices(cartC(1,1),cartC(1,2), ...
    cartLength,cartWidth,cartBottom,cartTop), ...
    'Faces',faces, ...
    'FaceColor',[0.25 0.70 0.45], ...
    'EdgeColor','k', ...
    'LineWidth',1.2);

hTrailC = animatedline(ax2, ...
    'Color',[0.1 0.6 0.25], ...
    'LineWidth',1.5);

hRodC = plot3(ax2, ...
    [cartC(1,1),bobC(1,1)], ...
    [cartC(1,2),bobC(1,2)], ...
    [0,bobC(1,3)], ...
    'Color',[0.1 0.1 0.1], ...
    'LineWidth',4);

hBobC = plot3(ax2, ...
    bobC(1,1),bobC(1,2),bobC(1,3), ...
    'o', ...
    'MarkerSize',13, ...
    'MarkerFaceColor',[0.95 0.55 0.1], ...
    'MarkerEdgeColor','k');

hPivotC = plot3(ax2, ...
    cartC(1,1),cartC(1,2),0, ...
    'ko', ...
    'MarkerFaceColor','k', ...
    'MarkerSize',6);

title(ax2,'LQR CONTROLLED SYSTEM', ...
    'FontSize',14,'FontWeight','bold');

xlabel(ax2,'X position (m)');
ylabel(ax2,'Y position (m)');
zlabel(ax2,'Z position (m)');

xlim(ax2,xLimits);
ylim(ax2,yLimits);
zlim(ax2,zLimits);

grid(ax2,'on');
box(ax2,'on');
axis(ax2,'equal');
view(ax2,35,24);

legend(ax2,[hCartC hRodC hBobC], ...
    {'Cart','Pendulum rod','Bob'}, ...
    'Location','best');

%% 8. INITIAL FRAME AND FIXED DIMENSIONS

drawnow;

% Capture initial frame before opening video writer.
initialFrame = getframe(fig);

fixedHeight = size(initialFrame.cdata,1);
fixedWidth = size(initialFrame.cdata,2);

fprintf('\nFixed video frame dimensions: %d x %d\n', ...
    fixedHeight,fixedWidth);

exportgraphics(fig,snapshotFile, ...
    'Resolution',250);

%% 9. INITIALIZE VIDEO WRITER

writer = VideoWriter(videoFile,'Motion JPEG AVI');

writer.FrameRate = frameRate;
writer.Quality = 95;

open(writer);

try

    % Write initial frame.
    writeVideo(writer,initialFrame.cdata);

    fprintf('\nStarting synchronized animation...\n');
    fprintf('Total video frames: %d\n',totalFrames);

    %% 10. ANIMATION LOOP

    for k = 1:totalFrames

        i = frameIndices(k);

        %% Uncontrolled coordinates

        xu = cartU(i,1);
        yu = cartU(i,2);

        Xbu = bobU(i,1);
        Ybu = bobU(i,2);
        Zbu = bobU(i,3);

        %% Controlled coordinates

        xc = cartC(i,1);
        yc = cartC(i,2);

        Xbc = bobC(i,1);
        Ybc = bobC(i,2);
        Zbc = bobC(i,3);

        %% Update uncontrolled cart

        set(hCartU,'Vertices', ...
            cartVertices(xu,yu,cartLength,cartWidth, ...
            cartBottom,cartTop));

        %% Update uncontrolled rod

        set(hRodU, ...
            'XData',[xu Xbu], ...
            'YData',[yu Ybu], ...
            'ZData',[0 Zbu]);

        %% Update uncontrolled bob

        set(hBobU, ...
            'XData',Xbu, ...
            'YData',Ybu, ...
            'ZData',Zbu);

        set(hPivotU, ...
            'XData',xu, ...
            'YData',yu);

        addpoints(hTrailU,xu,yu,cartTop);

        %% Update controlled cart

        set(hCartC,'Vertices', ...
            cartVertices(xc,yc,cartLength,cartWidth, ...
            cartBottom,cartTop));

        %% Update controlled rod

        set(hRodC, ...
            'XData',[xc Xbc], ...
            'YData',[yc Ybc], ...
            'ZData',[0 Zbc]);

        %% Update controlled bob

        set(hBobC, ...
            'XData',Xbc, ...
            'YData',Ybc, ...
            'ZData',Zbc);

        set(hPivotC, ...
            'XData',xc, ...
            'YData',yc);

        addpoints(hTrailC,xc,yc,cartTop);

        %% Update titles

        title(ax1,sprintf( ...
            'UNCONTROLLED | Time: %.2f s | Tilt: %.2f deg', ...
            timeU(i),thetaU(i)), ...
            'FontSize',12,'FontWeight','bold');

        title(ax2,sprintf( ...
            'LQR CONTROLLED | Time: %.2f s | Tilt: %.2f deg', ...
            timeC(i),thetaC(i)), ...
            'FontSize',12,'FontWeight','bold');

        %% Render frame

        drawnow;

        frame = getframe(fig);
        frameData = frame.cdata;

        % Normalize dimensions to the initial video frame.
        currentHeight = size(frameData,1);
        currentWidth = size(frameData,2);

        fixedFrame = zeros( ...
            fixedHeight,fixedWidth,3,'uint8');

        copyHeight = min(fixedHeight,currentHeight);
        copyWidth = min(fixedWidth,currentWidth);

        fixedFrame(1:copyHeight,1:copyWidth,:) = ...
            frameData(1:copyHeight,1:copyWidth,:);

        % Write fixed-size frame.
        writeVideo(writer,fixedFrame);

        %% Progress display

        if mod(k,50)==0 || k==totalFrames

            fprintf('Rendered %d / %d frames\n', ...
                k,totalFrames);

        end

    end

catch ME

    close(writer);
    rethrow(ME);

end

%% 11. CLOSE VIDEO WRITER

close(writer);

%% 12. FINAL REPORT

fprintf('\n============================================\n');
fprintf(' 3D ANIMATION COMPLETED SUCCESSFULLY\n');
fprintf('============================================\n');

fprintf('\nVideo file:\n%s\n',videoFile);

fprintf('\nInitial frame:\n%s\n',snapshotFile);

fprintf('\nSimulation duration: %.2f seconds\n',timeU(end));

fprintf('Video frame rate: %d FPS\n',frameRate);

fprintf('Number of frames: %d\n',totalFrames);

fprintf('\nUncontrolled final inclination: %.4f deg\n', ...
    thetaU(end));

fprintf('Controlled final inclination: %.4f deg\n', ...
    thetaC(end));

fprintf('\n============================================\n');

%% 13. LOCAL FUNCTION: CART GEOMETRY

function vertices = cartVertices(cx,cy,Lx,Ly,zBottom,zTop)

    hx = Lx/2;
    hy = Ly/2;

    vertices = [
        cx-hx cy-hy zBottom
        cx+hx cy-hy zBottom
        cx+hx cy+hy zBottom
        cx-hx cy+hy zBottom
        cx-hx cy-hy zTop
        cx+hx cy-hy zTop
        cx+hx cy+hy zTop
        cx-hx cy+hy zTop
    ];

end
