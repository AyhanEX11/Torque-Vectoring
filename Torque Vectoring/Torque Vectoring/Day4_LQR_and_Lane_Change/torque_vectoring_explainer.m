function torque_vectoring_explainer(save_video, fps)
% TORQUE_VECTORING_EXPLAINER  Animated explanation of the whole project.
%
%   torque_vectoring_explainer            % play and save torque_vectoring_explainer.mp4
%   torque_vectoring_explainer(false)     % play only, do not save
%   torque_vectoring_explainer(true, 15)  % save at 15 frames per second
%
% Scenes (about 45 s at 30 fps):
%   0. Title
%   1. The problem: same steering, the car without TV turns 24.8 % less
%   2. How it works: outer wheels +T, inner wheels -T -> yaw moment Mz
%   3. Double lane change, dry road 80 km/h: TV off / PI / LQR+FF
%   4. Double lane change, wet road 60 km/h: stability
%   5. Summary
%
% Run it from the Day4_LQR_and_Lane_Change folder (it uses the simulation
% functions there). In MATLAB the video is written with VideoWriter.
% In GNU Octave PNG frames are written to ./frames instead; join them with
%   ffmpeg -framerate 30 -i frames/f%05d.png -pix_fmt yuv420p out.mp4

if nargin < 1, save_video = true; end
if nargin < 2, fps = 30; end
isOct = exist('OCTAVE_VERSION', 'builtin') > 0;

COL.off = [0.48 0.48 0.48];
COL.pi  = [0.88 0.48 0.00];
COL.lqr = [0.12 0.44 0.71];
COL.pos = [0.09 0.64 0.58];
COL.neg = [0.88 0.48 0.00];
COL.txt = [0.08 0.13 0.22];

% ------------------------------------------------------------ simulations
fprintf('Running simulations (about a minute)...\n');
p = params();
vx = 20; d0 = deg2rad(2);
o = struct('delta_fun', @(t) d0 * (t >= 0.5), 'cs', []);
S.off = simulate(p, vx, 5.0, o);
o.cs = lqr_init(p, 0.01);
S.lqr = simulate(p, vx, 5.0, o);
S.rref = yaw_reference(p, vx, d0);

roads = {'dry', 1.0, 80; 'wet', 0.4, 60};
for i = 1:2
    pp = p; pp.mu = roads{i, 2}; v = roads{i, 3} / 3.6;
    css = {[], pid_init(30000, 300000, 0), lqr_init(pp, 0.01)};
    for k = 1:3
        D.(roads{i, 1}){k} = simulate(pp, v, 130 / v, struct('driver', true, 'cs', css{k}));
    end
end

% ------------------------------------------------------------ video setup
fig = figure('Color', 'w', 'Position', [40 40 1280 720], 'MenuBar', 'none', ...
             'ToolBar', 'none', 'Name', 'Torque vectoring explained', 'NumberTitle', 'off');
V.mode = 'none'; V.fps = fps; V.isOct = isOct;
if save_video
    if isOct
        V.mode = 'png'; V.dir = 'frames';
        if ~exist(V.dir, 'dir'), mkdir(V.dir); end
    else
        V.mode = 'mp4';
        V.vw = VideoWriter('torque_vectoring_explainer.mp4', 'MPEG-4');
        V.vw.FrameRate = fps; V.vw.Quality = 95;
        open(V.vw);
    end
end
setappdata(fig, 'frameNo', 0);

% ------------------------------------------------------------ scenes
scene_title(fig, V, COL);
scene_problem(fig, V, COL, S, p);
scene_how(fig, V, COL, S, p);
K.dry = scene_dlc(fig, V, COL, D.dry, p, '3 · Double lane change, dry road (80 km/h)', ...
    'A driver model swerves around an obstacle. With TV the car follows the path more closely.', 'path');
K.wet = scene_dlc(fig, V, COL, D.wet, p, '4 · Double lane change, wet road \mu = 0.4 (60 km/h)', ...
    'On a slippery road the tyres are near their limit: TV mainly keeps the car stable.', 'beta');
scene_summary(fig, V, COL, S, K);

if strcmp(V.mode, 'mp4')
    close(V.vw);
    fprintf('Saved torque_vectoring_explainer.mp4\n');
elseif strcmp(V.mode, 'png')
    fprintf('Saved %d frames to ./frames\n', getappdata(fig, 'frameNo'));
end
end

% =====================================================================
function scene_title(fig, V, COL)
clf(fig); ov = overlay(fig);
text(ov, 0.5, 0.66, 'Torque Vectoring', 'FontSize', 44, 'FontWeight', 'bold', ...
     'Color', COL.txt, 'HorizontalAlignment', 'center');
text(ov, 0.5, 0.56, 'for a four-wheel independently driven electric vehicle', 'FontSize', 20, ...
     'Color', COL.txt, 'HorizontalAlignment', 'center');
items = {'1  The problem', '2  How it works', '3  Lane change, dry', '4  Lane change, wet'};
for i = 1:4
    text(ov, 0.14 + (i-1) * 0.21, 0.36, items{i}, 'FontSize', 17, 'Color', COL.lqr, ...
         'FontWeight', 'bold', 'HorizontalAlignment', 'left');
end
grab(fig, V, round(3 * V.fps));
end

% =====================================================================
function scene_problem(fig, V, COL, S, p)
clf(fig); ov = overlay(fig);
header(ov, '1 · The problem: cars naturally understeer', COL);
cap = caption(ov, '', COL);

ax = axes('Parent', fig, 'Position', [0.04 0.12 0.56 0.74]); hold(ax, 'on'); box(ax, 'on');
set(ax, 'DataAspectRatio', [1 1 1], 'XLim', [-5 95], 'YLim', [-8 52], 'FontSize', 11);
grid(ax, 'on'); xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]');
tr.off = plot(ax, NaN, NaN, '-', 'Color', COL.off, 'LineWidth', 2.5);
tr.lqr = plot(ax, NaN, NaN, '-', 'Color', COL.lqr, 'LineWidth', 2.5);
c.off = car_create(ax, COL.off, false);
c.lqr = car_create(ax, COL.lqr, true);
text(ax, 2, 48, 'Cars drawn 2.5\times larger', 'FontSize', 10, 'Color', [0.4 0.4 0.4]);
lg = legend(ax, [tr.off tr.lqr], {'TV off', 'With TV (LQR+FF)'}, 'Location', 'southeast');
set(lg, 'FontSize', 12);

ar = axes('Parent', fig, 'Position', [0.67 0.53 0.30 0.30]); hold(ar, 'on'); box(ar, 'on'); grid(ar, 'on');
plot(ar, [0.5 5], rad2deg(S.rref) * [1 1], 'k:', 'LineWidth', 1.5);
y.off = plot(ar, NaN, NaN, '-', 'Color', COL.off, 'LineWidth', 2);
y.lqr = plot(ar, NaN, NaN, '-', 'Color', COL.lqr, 'LineWidth', 2);
set(ar, 'XLim', [0 5], 'YLim', [0 17], 'FontSize', 11);
title(ar, 'Yaw rate (dotted = target)', 'FontSize', 13); xlabel(ar, 't [s]'); ylabel(ar, 'r [deg/s]');
ytext = text(ar, 2.6, 6, '', 'FontSize', 13, 'FontWeight', 'bold', 'Color', COL.off);

at = axes('Parent', fig, 'Position', [0.67 0.12 0.30 0.28]); hold(at, 'on'); box(at, 'on'); grid(at, 'on');
bars = torque_bars(at, COL);
title(at, 'Wheel torques with TV [Nm]', 'FontSize', 13);

nF = round(5.0 * V.fps); err = (S.off.r(end) - S.rref) / S.rref * 100;
for f = 1:nF
    t = (f - 1) / V.fps;
    a = sample(S.off, t); b = sample(S.lqr, t);
    set(tr.off, 'XData', S.off.X(1:a.i), 'YData', S.off.Y(1:a.i));
    set(tr.lqr, 'XData', S.lqr.X(1:b.i), 'YData', S.lqr.Y(1:b.i));
    car_update(c.off, a, p, 2.5, 0, COL);
    car_update(c.lqr, b, p, 2.5, 1/250, COL);
    set(y.off, 'XData', S.off.t(1:a.i), 'YData', rad2deg(S.off.r(1:a.i)));
    set(y.lqr, 'XData', S.lqr.t(1:b.i), 'YData', rad2deg(S.lqr.r(1:b.i)));
    torque_bars_update(bars, b.T, COL);
    if t < 0.5
        set(cap, 'String', 'Both cars drive straight at 72 km/h. Now the driver steers 2 degrees to the left...');
    else
        set(cap, 'String', sprintf('Same steering. Without TV the car turns %.1f %% less and runs wide. With TV it follows the target.', abs(err)));
        if t > 1.5, set(ytext, 'String', sprintf('%.1f %%', err)); end
    end
    grab(fig, V, 1);
end
grab(fig, V, round(2 * V.fps));
end

% =====================================================================
function scene_how(fig, V, COL, S, p)
names = {'FL', 'FR', 'RL', 'RR'};
clf(fig); ov = overlay(fig);
header(ov, '2 · How it works: steering with wheel torque', COL);
caption(ov, 'Turning left: outer (right) wheels get +T, inner (left) wheels get -T. The difference creates the yaw moment M_z.', COL);

ax = axes('Parent', fig, 'Position', [0.03 0.10 0.50 0.78]); hold(ax, 'on');
set(ax, 'DataAspectRatio', [1 1 1], 'XLim', [-4.6 4.6], 'YLim', [-4.2 4.6], 'Visible', 'off');
c = car_create(ax, COL.lqr, true);
arc = plot(ax, NaN, NaN, '-', 'Color', COL.txt, 'LineWidth', 3);
arcHead = patch(ax, 'XData', NaN, 'YData', NaN, 'FaceColor', COL.txt, 'EdgeColor', 'none');
mzText = text(ax, 0, -3.75, '', 'FontSize', 15, 'FontWeight', 'bold', 'Color', COL.txt, 'HorizontalAlignment', 'center');
wx = [p.lf p.lf -p.lr -p.lr]; wy = [1 -1 1 -1] * p.tw / 2;
for i = 1:4   % car points up (psi = 90 deg): local x -> screen y, local y -> screen -x
    tt(i) = text(ax, -wy(i) * 3.6, wx(i), '', 'FontSize', 13, 'FontWeight', 'bold', ...
                 'HorizontalAlignment', 'center'); %#ok<AGROW>
end
text(ax, -3.9, 4.3, 'inner side', 'FontSize', 12, 'Color', COL.neg, 'FontWeight', 'bold');
text(ax, 2.6, 4.3, 'outer side', 'FontSize', 12, 'Color', COL.pos, 'FontWeight', 'bold');

ar = axes('Parent', fig, 'Position', [0.60 0.55 0.37 0.30]); hold(ar, 'on'); box(ar, 'on'); grid(ar, 'on');
plot(ar, [0.5 3], rad2deg(S.rref) * [1 1], 'k:', 'LineWidth', 1.5);
yl = plot(ar, NaN, NaN, '-', 'Color', COL.lqr, 'LineWidth', 2);
set(ar, 'XLim', [0 3], 'YLim', [0 17], 'FontSize', 11);
title(ar, 'Yaw rate reaches the target', 'FontSize', 13); ylabel(ar, 'r [deg/s]');
am = axes('Parent', fig, 'Position', [0.60 0.13 0.37 0.30]); hold(am, 'on'); box(am, 'on'); grid(am, 'on');
ml = plot(am, NaN, NaN, '-', 'Color', COL.txt, 'LineWidth', 2);
set(am, 'XLim', [0 3], 'YLim', [-0.5 3.5], 'FontSize', 11);
title(am, 'Yaw moment from the controller', 'FontSize', 13); xlabel(am, 't [s]'); ylabel(am, 'M_z [kNm]');

slow = 0.5; nF = round(3.0 / slow * V.fps);
for f = 1:nF
    t = (f - 1) / V.fps * slow;
    b = sample(S.lqr, t);
    b.X = 0; b.Y = -0.3; b.psi = pi / 2;
    car_update(c, b, p, 1.0, 1/170, COL);
    for i = 1:4
        set(tt(i), 'String', sprintf('%s  %+.0f Nm', names{i}, b.T(i)), 'Color', ifelse(b.T(i) >= 0, COL.pos, COL.neg));
    end
    span = max(min(b.Mz / 3000, 1), -1) * 200;              % degrees of arc
    if abs(span) > 3
        th = deg2rad(linspace(90, 90 + span, 40)); R = 1.15;
        ax_ = R * cos(th); ay_ = R * sin(th) - 0.3;
        set(arc, 'XData', ax_, 'YData', ay_);
        tdir = [-sin(th(end)) cos(th(end))] * sign(span); nrm = [cos(th(end)) sin(th(end))];
        tip = [ax_(end) ay_(end)] + 0.28 * tdir;
        set(arcHead, 'XData', [tip(1), ax_(end) + 0.17 * nrm(1), ax_(end) - 0.17 * nrm(1)], ...
                     'YData', [tip(2), ay_(end) + 0.17 * nrm(2), ay_(end) - 0.17 * nrm(2)]);
    else
        set(arc, 'XData', NaN, 'YData', NaN); set(arcHead, 'XData', NaN, 'YData', NaN);
    end
    set(mzText, 'String', sprintf('M_z = %.2f kNm', b.Mz / 1000));
    set(yl, 'XData', S.lqr.t(1:b.i), 'YData', rad2deg(S.lqr.r(1:b.i)));
    set(ml, 'XData', S.lqr.t(1:b.i), 'YData', S.lqr.Mz_cmd(1:b.i) / 1000);
    grab(fig, V, 1);
end
grab(fig, V, round(2 * V.fps));
end

% =====================================================================
function K = scene_dlc(fig, V, COL, L, p, ttl, txt, focus)
clf(fig); ov = overlay(fig);
header(ov, ttl, COL);
cap = caption(ov, txt, COL);
names = {'TV off', 'PI', 'LQR+FF'}; cols = {COL.off, COL.pi, COL.lqr};
Xs = 0:0.5:130;

for k = 1:3
    ax(k) = axes('Parent', fig, 'Position', [0.07 0.73 - (k-1) * 0.155 0.90 0.14]); %#ok<AGROW>
    hold(ax(k), 'on');
    set(ax(k), 'DataAspectRatio', [1 1 1], 'XLim', [-2 132], 'YLim', [-2.4 6.4], ...
        'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.95 0.96 0.97]);
    yc = dlc_path(Xs);
    plot(ax(k), Xs, yc, ':', 'Color', [0.3 0.3 0.3], 'LineWidth', 1);
    xc = 0:6:130; ycn = dlc_path(xc);
    plot(ax(k), xc, ycn + 1.5, '.', 'Color', [0.95 0.55 0.1], 'MarkerSize', 9);
    plot(ax(k), xc, ycn - 1.5, '.', 'Color', [0.95 0.55 0.1], 'MarkerSize', 9);
    tr(k) = plot(ax(k), NaN, NaN, '-', 'Color', cols{k}, 'LineWidth', 2.2); %#ok<AGROW>
    cr(k) = car_create(ax(k), cols{k}, false); %#ok<AGROW>
    text(ax(k), 1, 5.0, names{k}, 'FontSize', 13, 'FontWeight', 'bold', 'Color', cols{k});
    rd(k) = text(ax(k), 131, 5.0, '', 'FontSize', 11, 'Color', COL.txt, 'HorizontalAlignment', 'right'); %#ok<AGROW>
    e{k} = dlc_path(L{k}.X) - L{k}.Y; %#ok<AGROW>
end

ae = axes('Parent', fig, 'Position', [0.07 0.11 0.40 0.21]); hold(ae, 'on'); box(ae, 'on'); grid(ae, 'on');
ab = axes('Parent', fig, 'Position', [0.57 0.11 0.40 0.21]); hold(ab, 'on'); box(ab, 'on'); grid(ab, 'on');
for k = 1:3
    le(k) = plot(ae, NaN, NaN, '-', 'Color', cols{k}, 'LineWidth', 2); %#ok<AGROW>
    lb(k) = plot(ab, NaN, NaN, '-', 'Color', cols{k}, 'LineWidth', 2); %#ok<AGROW>
end
Tend = max(cellfun(@(l) l.t(end), L));
bmax = max(cellfun(@(l) max(abs(rad2deg(l.beta))), L));
set(ae, 'XLim', [0 130], 'YLim', [0 1.25 * max(cellfun(@(x) max(abs(x)), e))], 'FontSize', 10);
set(ab, 'XLim', [0 Tend], 'YLim', [-1.2 1.2] * bmax, 'FontSize', 10);
title(ae, '|Path error| [m]', 'FontSize', 12); xlabel(ae, 'X [m]');
title(ab, 'Sideslip angle \beta [deg]', 'FontSize', 12); xlabel(ab, 't [s]');

slow = 0.75; nF = round(Tend / slow * V.fps);
for f = 1:nF
    t = (f - 1) / V.fps * slow;
    for k = 1:3
        s = sample(L{k}, t);
        set(tr(k), 'XData', L{k}.X(1:s.i), 'YData', L{k}.Y(1:s.i));
        car_update(cr(k), s, p, 1.0, 0, COL);
        set(le(k), 'XData', L{k}.X(1:s.i), 'YData', abs(e{k}(1:s.i)));
        set(lb(k), 'XData', L{k}.t(1:s.i), 'YData', rad2deg(L{k}.beta(1:s.i)));
        set(rd(k), 'String', sprintf('max path error %.2f m    max |\\beta| %.2f deg', ...
            max(abs(e{k}(1:s.i))), max(abs(rad2deg(L{k}.beta(1:s.i))))));
    end
    grab(fig, V, 1);
end
for k = 1:3
    K.err(k) = max(abs(e{k})); K.beta(k) = max(abs(rad2deg(L{k}.beta)));
end
if strcmp(focus, 'path')
    set(cap, 'String', sprintf('Peak path error: %.2f m (TV off)  ->  %.2f m (PI)  ->  %.2f m (LQR+FF), %.0f %% smaller', ...
        K.err, 100 * (1 - K.err(3) / K.err(1))));
else
    set(cap, 'String', sprintf('Peak sideslip: %.2f deg (TV off)  ->  %.2f deg (PI)  ->  %.2f deg (LQR+FF), up to %.0f %% smaller', ...
        K.beta, 100 * (1 - min(K.beta(2:3)) / K.beta(1))));
end
grab(fig, V, round(3 * V.fps));
end

% =====================================================================
function scene_summary(fig, V, COL, S, K)
clf(fig); ov = overlay(fig);
header(ov, 'Summary', COL);
err = (S.off.r(end) - S.rref) / S.rref * 100;
lines = {
    sprintf('Understeer removed: yaw-rate error %.1f %%  ->  %.1f %%', err, (S.lqr.r(end) - S.rref) / S.rref * 100)
    sprintf('Dry lane change: path error %.0f %% smaller with LQR+FF', 100 * (1 - K.dry.err(3) / K.dry.err(1)))
    sprintf('Wet lane change: sideslip up to %.0f %% smaller', 100 * (1 - min(K.wet.beta(2:3)) / K.wet.beta(1)))
    'Electric vehicles make torque vectoring a software function'};
for i = 1:4
    text(ov, 0.12, 0.72 - (i-1) * 0.13, sprintf('%d', i), 'FontSize', 26, 'FontWeight', 'bold', 'Color', COL.pos);
    text(ov, 0.17, 0.72 - (i-1) * 0.13, lines{i}, 'FontSize', 21, 'Color', COL.txt);
end
grab(fig, V, round(4 * V.fps));
end

% =====================================================================  helpers
function ov = overlay(fig)
ov = axes('Parent', fig, 'Position', [0 0 1 1], 'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1]);
hold(ov, 'on');
end

function h = header(ov, s, COL)
h = text(ov, 0.04, 0.945, s, 'FontSize', 22, 'FontWeight', 'bold', 'Color', COL.txt);
end

function h = caption(ov, s, COL)
h = text(ov, 0.04, 0.035, s, 'FontSize', 14, 'Color', COL.txt);
end

function s = sample(lg, t)
t = min(max(t, lg.t(1)), lg.t(end));
s.i = max(1, find(lg.t <= t, 1, 'last'));
s.X = interp1(lg.t, lg.X, t); s.Y = interp1(lg.t, lg.Y, t); s.psi = interp1(lg.t, lg.psi, t);
s.T = interp1(lg.t, lg.T, t); s.Mz = interp1(lg.t, lg.Mz_cmd, t);
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end

function h = car_create(ax, col, arrows)
h.body = patch(ax, 'XData', NaN, 'YData', NaN, 'FaceColor', col, 'EdgeColor', 'none');
h.glass = patch(ax, 'XData', NaN, 'YData', NaN, 'FaceColor', min(col * 0.6 + 0.4, 1), 'EdgeColor', 'none');
for i = 1:4
    h.wheel(i) = patch(ax, 'XData', NaN, 'YData', NaN, 'FaceColor', [0.1 0.1 0.12], 'EdgeColor', 'none');
end
h.arrows = arrows;
if arrows
    for i = 1:4
        h.shaft(i) = plot(ax, NaN, NaN, '-', 'LineWidth', 3.5);
        h.head(i) = patch(ax, 'XData', NaN, 'YData', NaN, 'FaceColor', [0 0 0], 'EdgeColor', 'none');
    end
end
end

function car_update(h, s, p, scale, k_arrow, COL)
R = [cos(s.psi) -sin(s.psi); sin(s.psi) cos(s.psi)];
tf = @(P) scale * R * P + [s.X; s.Y];
fr = p.lf + 0.85; re = -p.lr - 0.85; hw = 0.9;
B = tf([re fr fr re; -hw -hw hw hw]);
set(h.body, 'XData', B(1,:), 'YData', B(2,:));
G = tf([p.lf-0.95 p.lf-0.35 p.lf-0.35 p.lf-0.95; -0.72 -0.72 0.72 0.72]);
set(h.glass, 'XData', G(1,:), 'YData', G(2,:));
wx = [p.lf p.lf -p.lr -p.lr]; wy = [1 -1 1 -1] * p.tw / 2;
for i = 1:4
    W = tf([wx(i)-0.33 wx(i)+0.33 wx(i)+0.33 wx(i)-0.33; wy(i)-0.12 wy(i)-0.12 wy(i)+0.12 wy(i)+0.12]);
    set(h.wheel(i), 'XData', W(1,:), 'YData', W(2,:));
end
if h.arrows
    for i = 1:4
        Lr = k_arrow * s.T(i); ya = wy(i) + sign(wy(i)) * 0.5;
        if s.T(i) >= 0, c = COL.pos; else, c = COL.neg; end
        if abs(Lr) < 0.12
            set(h.shaft(i), 'XData', NaN, 'YData', NaN); set(h.head(i), 'XData', NaN, 'YData', NaN);
            continue
        end
        tip = wx(i) + Lr; base = tip - sign(Lr) * 0.35;
        A = tf([wx(i) base; ya ya]);
        Hd = tf([tip base base; ya ya - 0.22 ya + 0.22]);
        set(h.shaft(i), 'XData', A(1,:), 'YData', A(2,:), 'Color', c);
        set(h.head(i), 'XData', Hd(1,:), 'YData', Hd(2,:), 'FaceColor', c);
    end
end
end

function b = torque_bars(ax, COL)
names = {'FL', 'FR', 'RL', 'RR'};
for i = 1:4
    b(i) = patch(ax, 'XData', [i-0.35 i+0.35 i+0.35 i-0.35], 'YData', [0 0 1 1], 'FaceColor', COL.pos, 'EdgeColor', 'none'); %#ok<AGROW>
end
plot(ax, [0.4 4.6], [0 0], 'k-', 'LineWidth', 1);
set(ax, 'XLim', [0.4 4.6], 'YLim', [-450 450], 'XTick', 1:4, 'XTickLabel', names, 'FontSize', 11);
end

function torque_bars_update(b, T, COL)
for i = 1:4
    if T(i) >= 0, c = COL.pos; else, c = COL.neg; end
    set(b(i), 'YData', [0 0 T(i) T(i)], 'FaceColor', c);
end
end

function grab(fig, V, nrep)
drawnow;
n0 = getappdata(fig, 'frameNo');
switch V.mode
    case 'mp4'
        fr = getframe(fig);
        for r = 1:nrep, writeVideo(V.vw, fr); end
    case 'png'
        f1 = fullfile(V.dir, sprintf('f%05d.png', n0 + 1));
        fr = getframe(fig); imwrite(fr.cdata, f1);
        for r = 2:nrep, copyfile(f1, fullfile(V.dir, sprintf('f%05d.png', n0 + r))); end
    otherwise
        pause(1 / V.fps);
end
setappdata(fig, 'frameNo', n0 + nrep);
end
