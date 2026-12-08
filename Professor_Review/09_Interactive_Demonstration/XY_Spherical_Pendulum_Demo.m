qfunction XY_Spherical_Pendulum_Demo()
% INTERACTIVE_CARTPOLE  Keyboard-controlled 3D X-Y cart with an inverted spherical pendulum.
%
% Same constrained Cartesian model, Baumgarte stabilisation (alpha = beta = 10),
% force limit (30 N per axis) and 2x8 LQR gain as the project's MATLAB model.
% Needs base MATLAB only. Does not modify any existing project file.
%
% Run:  XY_Spherical_Pendulum_Demo
%
% KEYS (click the figure once if keys do nothing)
%   Arrow keys         LQR on : move the target position of the cart
%                      LQR off: push the cart with 12 N while held
%   Shift + arrow      kick the bob sideways at 0.7 m/s
%   W A S D            hold to push the bob itself with a 0.5 N force (+Y -X -Y +X)
%   G                  random gusts on the bob on / off (the bob never rests exactly upright)
%   C                  controller on / off   (try balancing by hand with it off)
%   F                  30 N force limit on / off
%   V                  slow motion (0.25x) on / off
%   Space              pause / resume
%   R                  reset
%   1 2 3 4 5          start tilt 5, 15, 25, 35, 46.6 deg, then reset
%   Q or Esc           quit

    %% Parameters (same as system_parameters.m and control_design.m)
    P = struct('M', 2.0, 'm', 0.5, 'L', 1.0, 'g', 9.81, 'Fmax', 30);
    K = load_gain();

    H_STEP   = 0.002;    % integration step (s)
    WINDOW   = 12;       % seconds shown in the traces
    PUSH     = 12;       % manual push force (N)
    REF_RATE = 0.8;      % target speed while an arrow is held (m/s)
    KICK     = 0.7;      % bob velocity kick (m/s)
    BOB_F    = 0.5;      % force on the bob while W/A/S/D is held (N)
    GUST_SIGMA = 0.3;    % gust strength, std of the random force on the bob (N)
    GUST_TAU   = 0.5;    % gust correlation time (s)
    PRESETS  = [5 15 25 35 46.6];

    %% State shared by the nested functions
    tilt0 = 25;  az0 = 30;
    mode_lqr = true;  limit_on = true;  slow = false;  paused = false;
    keys = [0 0 0 0];                 % [right left up down]  arrows
    bkeys = [0 0 0 0];                % [right left up down]  D A W S, force on the bob
    gust = [0 0];  gust_on = false;
    ref = [0 0];  manual = [0 0];
    z = zeros(10, 1);  t = 0;
    hist = zeros(0, 6);               % [t tilt x y Fx Fy]
    trail = zeros(0, 4);              % bob trail  [X Y Z t]
    ctrail = zeros(0, 3);             % cart trail [x y t]
    calm = 0;  Fnow = [0 0];  diverged = false;  quit_now = false;

    %% Figure and graphics
    fig = figure('Name', '3D Cart-Pole Interactive', 'NumberTitle', 'off', 'Color', 'w', ...
        'Position', [60 50 1300 740], 'KeyPressFcn', @on_key, 'KeyReleaseFcn', @on_key_up, ...
        'CloseRequestFcn', @on_close);

    ax3 = axes('Parent', fig, 'Position', [0.04 0.07 0.55 0.86]); hold(ax3, 'on'); grid(ax3, 'on');
    daspect(ax3, [1 1 1]); view(ax3, [-22 22]);
    xlabel(ax3, 'X (m)'); ylabel(ax3, 'Y (m)'); zlabel(ax3, 'Z (m)');
    hs = 0.15; z0 = -0.09;
    V0 = [-hs -hs z0; hs -hs z0; hs hs z0; -hs hs z0; -hs -hs 0; hs -hs 0; hs hs 0; -hs hs 0];
    Fc = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    teal = [0.04 0.55 0.50];  orange = [0.85 0.38 0.05];
    hCart  = patch(ax3, 'Vertices', V0, 'Faces', Fc, 'FaceColor', [0.30 0.35 0.37], 'EdgeColor', 'k');
    hRod   = plot3(ax3, [0 0], [0 0], [0 1], 'k-', 'LineWidth', 3);
    hBob   = plot3(ax3, 0, 0, 1, 'o', 'MarkerSize', 16, 'MarkerFaceColor', teal, 'MarkerEdgeColor', 'k');
    hBobSh = plot3(ax3, 0, 0, 0, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.8 0.8 0.8], 'MarkerEdgeColor', [0.6 0.6 0.6]);
    hTrail = plot3(ax3, nan, nan, nan, '-', 'Color', [0.45 0.78 0.75], 'LineWidth', 1.5);
    hRef   = plot3(ax3, nan, nan, nan, '--', 'Color', teal, 'LineWidth', 1.5);
    hForce = plot3(ax3, [0 0], [0 0], [0 0], '-', 'Color', orange, 'LineWidth', 3);
    plot3(ax3, [0 1], [0 0], [0 0], 'k-'); plot3(ax3, [0 0], [0 1], [0 0], 'k-');
    text(ax3, 1.05, 0, 0, 'X'); text(ax3, 0, 1.05, 0, 'Y');

    ax2 = axes('Parent', fig, 'Position', [0.64 0.62 0.33 0.31]); hold(ax2, 'on'); grid(ax2, 'on');
    axis(ax2, [-3 3 -3 3]); daspect(ax2, [1 1 1]); title(ax2, 'Plan view (looking down)'); xlabel(ax2, 'X (m)'); ylabel(ax2, 'Y (m)');
    hpTrail = plot(ax2, nan, nan, '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.5);
    hpRef   = plot(ax2, nan, nan, '--', 'Color', teal, 'LineWidth', 1.5);
    hpCart  = patch(ax2, 'XData', [-hs hs hs -hs], 'YData', [-hs -hs hs hs], 'FaceColor', [0.30 0.35 0.37]);
    hpRod   = plot(ax2, [0 0], [0 0], 'k-', 'LineWidth', 2);
    hpBob   = plot(ax2, 0, 0, 'o', 'MarkerSize', 9, 'MarkerFaceColor', teal, 'MarkerEdgeColor', 'k');

    axT = axes('Parent', fig, 'Position', [0.67 0.42 0.30 0.13]); hold(axT, 'on'); grid(axT, 'on'); ylabel(axT, 'Tilt (deg)');
    axC = axes('Parent', fig, 'Position', [0.67 0.25 0.30 0.13]); hold(axC, 'on'); grid(axC, 'on'); ylabel(axC, 'Cart (m)');
    axF = axes('Parent', fig, 'Position', [0.67 0.08 0.30 0.13]); hold(axF, 'on'); grid(axF, 'on'); ylabel(axF, 'Force (N)'); xlabel(axF, 'Time (s)');
    hT  = plot(axT, nan, nan, '-', 'Color', teal, 'LineWidth', 1.5);
    hCx = plot(axC, nan, nan, '-', 'Color', 'k', 'LineWidth', 1.5);
    hCy = plot(axC, nan, nan, '--', 'Color', 'k', 'LineWidth', 1.5);
    hFx = plot(axF, nan, nan, '-', 'Color', orange, 'LineWidth', 1.5);
    hFy = plot(axF, nan, nan, '--', 'Color', orange, 'LineWidth', 1.5);
    hLimU = plot(axF, [0 1], [P.Fmax P.Fmax], 'r:');
    hLimL = plot(axF, [0 1], [-P.Fmax -P.Fmax], 'r:');
    legend(axC, [hCx hCy], {'x', 'y'}, 'Location', 'northwest', 'Box', 'off');
    legend(axF, [hFx hFy], {'Fx', 'Fy'}, 'Location', 'northwest', 'Box', 'off');

    hStat = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.04 0.95 0.55 0.04], ...
        'HorizontalAlignment', 'left', 'BackgroundColor', 'w', 'FontName', 'Consolas', 'FontSize', 10);
    hBan = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.12 0.012 0.40 0.04], ...
        'BackgroundColor', [1 0.9 0.9], 'ForegroundColor', [0.7 0.1 0.1], 'FontSize', 11, 'Visible', 'off');
    uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.62 0.005 0.37 0.04], ...
        'HorizontalAlignment', 'left', 'BackgroundColor', 'w', 'ForegroundColor', [0.35 0.35 0.35], 'FontSize', 8, ...
        'String', 'Arrows: target / push | WASD: push bob | G: gusts | Shift+Arrow: kick | C: controller | F: limit | V: slow | Space: pause | R: reset | 1-5: tilt | Q: quit');

    fprintf('\n3D CART-POLE INTERACTIVE\n');
    fprintf('Arrows move target (LQR on) or push the cart (LQR off). Shift+Arrow kicks the bob.\n');
    fprintf('W A S D push the bob itself | G random gusts on the bob\n');
    fprintf('C controller | F force limit | V slow motion | Space pause | R reset | 1-5 start tilt | Q quit\n\n');
    reset_sim();

    %% Main loop
    clk = tic;  last = 0;
    while ishandle(fig) && ~quit_now
        now_t = toc(clk);  dt = min(0.05, now_t - last);  last = now_t;
        if ~paused && ~diverged
            if slow, dt = dt * 0.25; end
            advance(dt);
        end
        render();
        drawnow;
    end

    if ishandle(fig)
        set(fig, 'CloseRequestFcn', '');
        delete(fig);
    end

    %% ---------------- nested helpers ----------------
    function reset_sim()
        z = initial_state(tilt0, az0, P);
        t = 0;  ref = [0 0];  manual = [0 0];
        hist = zeros(0, 6);  trail = zeros(0, 4);  ctrail = zeros(0, 3);
        calm = 0;  diverged = false;  Fnow = [0 0];  gust = [0 0];
        keys = [0 0 0 0];  bkeys = [0 0 0 0];
        paused = false;  slow = false;  mode_lqr = true;  limit_on = true;
        gust_on = false;  quit_now = false;
        if ishandle(hBan), set(hBan, 'Visible', 'off'); end
    end

    function advance(dt)
        d = [keys(1) - keys(2), keys(3) - keys(4)];
        if mode_lqr
            ref = max(-4, min(4, ref + d * REF_RATE * dt));  manual = [0 0];
        else
            manual = d * PUSH;
        end
        if gust_on      % smooth random force on the bob (Ornstein-Uhlenbeck)
            gust = gust * (1 - dt / GUST_TAU) + GUST_SIGMA * sqrt(2 * dt / GUST_TAU) * randn(1, 2);
        else
            gust = [0 0];
        end
        Fb = [bkeys(1) - bkeys(2), bkeys(3) - bkeys(4)] * BOB_F + gust;    % horizontal force on the bob
        n = max(1, ceil(dt / H_STEP));  h = dt / n;
        f = @(zz) cart_deriv(zz, control_force(zz, mode_lqr, ref, manual, limit_on, P, K), Fb, P);
        for i = 1:n
            k1 = f(z);  k2 = f(z + h/2 * k1);  k3 = f(z + h/2 * k2);  k4 = f(z + h * k3);
            z = z + h/6 * (k1 + 2*k2 + 2*k3 + k4);
        end
        t = t + dt;
        if any(~isfinite(z)) || abs(z(1)) > 60 || abs(z(2)) > 60
            diverged = true;  return;
        end
        Fnow = control_force(z, mode_lqr, ref, manual, limit_on, P, K)';
        tl = tilt_deg(z);
        hist(end+1, :) = [t tl z(1) z(2) Fnow(1) Fnow(2)];            %#ok<AGROW>
        hist(hist(:, 1) < t - WINDOW, :) = [];
        trail(end+1, :) = [z(3) z(4) z(5) t];                          %#ok<AGROW>
        trail(trail(:, 4) < t - 2.5, :) = [];
        ctrail(end+1, :) = [z(1) z(2) t];                              %#ok<AGROW>
        ctrail(ctrail(:, 3) < t - 6, :) = [];
        if tl < 1 && hypot(z(6), z(7)) < 0.15, calm = calm + dt; else, calm = 0; end
    end

    function render()
        cx = z(1);  cy = z(2);
        set(hCart, 'Vertices', V0 + [cx cy 0]);
        set(hRod, 'XData', [cx z(3)], 'YData', [cy z(4)], 'ZData', [0 z(5)]);
        set(hBob, 'XData', z(3), 'YData', z(4), 'ZData', z(5));
        set(hBobSh, 'XData', z(3), 'YData', z(4), 'ZData', 0);
        if ~isempty(trail), set(hTrail, 'XData', trail(:, 1), 'YData', trail(:, 2), 'ZData', trail(:, 3)); end
        a = linspace(0, 2*pi, 40);
        set(hRef, 'XData', ref(1) + 0.2*cos(a), 'YData', ref(2) + 0.2*sin(a), 'ZData', zeros(size(a)));
        set(hForce, 'XData', [cx cx + 0.012*Fnow(1)], 'YData', [cy cy + 0.012*Fnow(2)], 'ZData', [-0.045 -0.045]);
        xlim(ax3, cx + [-2.4 2.4]);  ylim(ax3, cy + [-2.4 2.4]);  zlim(ax3, [-0.15 1.3]);

        set(hpTrail, 'XData', ctrail(:, 1), 'YData', ctrail(:, 2));
        set(hpRef, 'XData', ref(1) + 0.2*cos(a), 'YData', ref(2) + 0.2*sin(a));
        set(hpCart, 'XData', cx + [-hs hs hs -hs], 'YData', cy + [-hs -hs hs hs]);
        set(hpRod, 'XData', [cx z(3)], 'YData', [cy z(4)]);
        set(hpBob, 'XData', z(3), 'YData', z(4));

        if ~isempty(hist)
            set(hT, 'XData', hist(:, 1), 'YData', hist(:, 2));
            set(hCx, 'XData', hist(:, 1), 'YData', hist(:, 3));  set(hCy, 'XData', hist(:, 1), 'YData', hist(:, 4));
            set(hFx, 'XData', hist(:, 1), 'YData', hist(:, 5));  set(hFy, 'XData', hist(:, 1), 'YData', hist(:, 6));
            tl = [max(0, t - WINDOW), max(WINDOW, t)];
            xlim(axT, tl); xlim(axC, tl); xlim(axF, tl);
            ylim(axT, [0 max(10, ceil(max(hist(:, 2)) / 10) * 10)]);
            m = max(1, ceil(2 * max(max(abs(hist(:, 3:4)))) ) / 2);  ylim(axC, [-m m]);
            ylim(axF, [-35 35]);
            set(hLimU, 'XData', tl);  set(hLimL, 'XData', tl);
        end

        tl_now = tilt_deg(z);
        flags = '';
        if mode_lqr, flags = [flags 'LQR ON']; else, flags = [flags 'CONTROLLER OFF']; end
        if limit_on, flags = [flags ' | limit 30 N']; else, flags = [flags ' | NO LIMIT']; end
        if gust_on, flags = [flags ' | GUSTS']; end
        if any(bkeys), flags = [flags ' | BOB PUSH']; end
        if slow, flags = [flags ' | 0.25x']; end
        if paused, flags = [flags ' | PAUSED']; end
        if calm > 1, flags = [flags ' | BALANCED']; end
        set(hStat, 'String', sprintf('t=%5.2f s  tilt=%5.1f%s  cart=(%5.2f,%5.2f) m  F=(%5.1f,%5.1f) N  target=(%4.2f,%4.2f)  [%s]', ...
            t, tl_now, char(176), z(1), z(2), Fnow(1), Fnow(2), ref(1), ref(2), flags));
        if diverged
            set(hBan, 'String', 'The cart ran away. Press R to reset.', 'Visible', 'on');
        elseif tl_now > 75
            if mode_lqr, s = 'The pendulum fell beyond what the controller can recover. Press R to reset.';
            else, s = 'The pendulum fell. Press R to reset, or C to turn the controller on.'; end
            set(hBan, 'String', s, 'Visible', 'on');
        else
            set(hBan, 'Visible', 'off');
        end
    end

    function on_key(~, e)
        shift = any(strcmp(e.Modifier, 'shift'));
        switch e.Key
            case {'rightarrow', 'leftarrow', 'uparrow', 'downarrow'}
                dir = [strcmp(e.Key, 'rightarrow') - strcmp(e.Key, 'leftarrow'), strcmp(e.Key, 'uparrow') - strcmp(e.Key, 'downarrow')];
                if shift
                    kick_bob(dir);
                else
                    keys(1) = keys(1) + (dir(1) > 0);  keys(2) = keys(2) + (dir(1) < 0);
                    keys(3) = keys(3) + (dir(2) > 0);  keys(4) = keys(4) + (dir(2) < 0);
                    keys = min(keys, 1);
                end
            case 'd', bkeys(1) = 1;
            case 'a', bkeys(2) = 1;
            case 'w', bkeys(3) = 1;
            case 's', bkeys(4) = 1;
            case 'g'
                gust_on = ~gust_on;
            case 'space'
                paused = ~paused;
            case 'c'
                mode_lqr = ~mode_lqr;
                if mode_lqr, ref = max(-4, min(4, z(1:2)')); end
            case 'f'
                limit_on = ~limit_on;
            case 'v'
                slow = ~slow;
            case 'r'
                reset_sim();
            case {'q', 'escape'}
                quit_now = true;
                if ishandle(fig), delete(fig); end
                return;
            otherwise
                ch = e.Character;
                if ~isempty(ch) && any(ch == '12345')
                    tilt0 = PRESETS(str2double(ch));  reset_sim();
                end
        end
    end

    function on_key_up(~, e)
        switch e.Key
            case 'rightarrow', keys(1) = 0;
            case 'leftarrow',  keys(2) = 0;
            case 'uparrow',    keys(3) = 0;
            case 'downarrow',  keys(4) = 0;
            case 'd', bkeys(1) = 0;
            case 'a', bkeys(2) = 0;
            case 'w', bkeys(3) = 0;
            case 's', bkeys(4) = 0;
        end
    end

    function on_close(~, ~)
        quit_now = true;
        if ishandle(fig)
            set(fig, 'CloseRequestFcn', '');
            delete(fig);
        end
    end

    function kick_bob(dir)
        z(8) = z(8) + KICK * dir(1);
        z(9) = z(9) + KICK * dir(2);
        if abs(z(5)) > 0.05      % keep the bob velocity consistent with the rod constraint
            z(10) = -((z(3) - z(1)) * (z(8) - z(6)) + (z(4) - z(2)) * (z(9) - z(7))) / z(5);
        end
    end
end

%% ---------------- local functions ----------------
function K = load_gain()
% Use the project's saved gain if the file can be found, otherwise the same values.
    here = fileparts(mfilename('fullpath'));
    cands = {fullfile(here, 'controller_data.mat'), ...
             fullfile(here, '..', 'Phase_10_Control', 'controller_data.mat'), ...
             fullfile(here, 'Phase_10_Control', 'controller_data.mat')};
    for i = 1:numel(cands)
        if isfile(cands{i})
            S = load(cands{i}, 'controller');
            K = S.controller.K;
            fprintf('Loaded LQR gain from %s\n', cands{i});
            return;
        end
    end
    K = [-4.472135954999414 0 -99.41119797384161 0 -8.501618943888159 0 -29.08695955499697 0; ...
         0 -4.472135954999501 0 -99.41119797384283 0 -8.501618943888319 0 -29.08695955499727];
    fprintf('controller_data.mat not found, using the built-in copy of the same gain.\n');
end

function z = initial_state(tilt_deg0, az_deg0, P)
% z = [x; y; X; Y; Z; dx; dy; dX; dY; dZ]
    th = deg2rad(tilt_deg0);  ph = deg2rad(az_deg0);
    z = [0; 0; P.L*sin(th)*cos(ph); P.L*sin(th)*sin(ph); P.L*cos(th); 0; 0; 0; 0; 0];
end

function a = tilt_deg(z)
    r = [z(3) - z(1), z(4) - z(2), z(5)];
    a = acos(max(-1, min(1, z(5) / norm(r)))) * 180 / pi;
end

function F = control_force(z, mode_lqr, ref, manual, limit_on, P, K)
% Two-axis LQR with state s = [x y xi eta dx dy dxi deta]; target shifts the cart position.
    if ~mode_lqr
        F = manual(:);  return;
    end
    s = [z(1) - ref(1); z(2) - ref(2); z(3) - z(1); z(4) - z(2); z(6); z(7); z(8) - z(6); z(9) - z(7)];
    F = -K * s;
    if limit_on, F = max(-P.Fmax, min(P.Fmax, F)); end
end

function dz = cart_deriv(z, F, Fb, P)
% Constrained Cartesian dynamics (same as controlled_cartesian_equations_of_motion.m),
% with an optional horizontal force Fb = [Fbx Fby] acting directly on the bob.
    rx = z(3) - z(1);  ry = z(4) - z(2);  rz = z(5);
    v = z(6:10);
    J = [-rx, -ry, rx, ry, rz];
    c = 0.5 * (rx^2 + ry^2 + rz^2 - P.L^2);
    vr2 = (z(8) - z(6))^2 + (z(9) - z(7))^2 + z(10)^2;
    ca = -vr2 - 2*10*(J*v) - 10^2 * c;                 % Baumgarte, alpha = beta = 10
    Ai = [1/P.M; 1/P.M; 1/P.m; 1/P.m; 1/P.m];
    Q = [F(1); F(2); Fb(1); Fb(2); -P.m * P.g];
    lam = (ca - J * (Ai .* Q)) / (J * (Ai .* J'));
    dz = [v; Ai .* (Q + J' * lam)];
end