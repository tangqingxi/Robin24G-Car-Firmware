function out = plot_baro_bhl200(csvPath, pngPath)
%PLOT_BARO_BHL200 200 Hz BHL 高度/单路垂速离线回放
%
% 用 BHL CSV 的原始 HB（hb_cm）按压力样本实际时间戳回放：
%   1. 每 5 ms 控制拍用最近 HB 推进 5/10/20 Hz 三路高度低通；
%   2. 三档高度分别选一路做差分，各跑一遍同一垂速低通（每遍重新初始化）；
%   3. 高度图叠原始 HB + 三档滤波 + K3 0.05305165 Hz 基准；
%   4. 垂速图叠三档高度对应的估计垂速；
%   5. 输出抬放跟随延迟和静置波动表。
%
% 用法：
%   plot_baro_bhl200
%   plot_baro_bhl200('data/logs/baro_bhl_20261207_150547.csv')
%   plot_baro_bhl200(csv, 'data/logs/out.png')
%
% 只用基础 MATLAB；不修改原始 CSV。所有注释为中文。

repoRoot = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(csvPath)
    csvPath = fullfile(repoRoot, 'data', 'logs', ...
                       'baro_bhl_20261207_150547.csv');
end
if nargin < 2 || isempty(pngPath)
    [csvDir, csvBase] = fileparts(csvPath);
    pngPath = fullfile(csvDir, [csvBase '_bhl200_compare.png']);
end

tbl = readtable(csvPath, 'Delimiter', ',', ...
                'VariableNamingRule', 'preserve');
rel = double(get_var(tbl, 'rel_s'));
hb = double(get_var(tbl, 'hb_cm'));
valid = logical(get_var(tbl, 'valid'));
gap = logical(get_var(tbl, 'gap'));
valid(isnan(valid)) = false;
gap(isnan(gap)) = false;

% pressure_tick 在 24 MHz 下会回绕；监视器已展开成单调 rel_s（秒）。
% 这里直接按 rel_s 建 5 ms 网格，原始 HB 仍用样本实际 rel_s 画。
STEP_S = 0.005;
Q16 = 65536;
alphaH = [9509 17546 29877] / Q16;       % 5/10/20 Hz @ 200 Hz
alphaK3 = 109 / Q16;                     % K3 0.05305165 Hz @ 200 Hz
% 垂速低通 0.07957747 Hz → τ=2000 ms；5 ms 时 α=5/2005。
alphaV = 163 / Q16;

% 原始 HB 按压力样本实际时间戳；valid=0 留空，gap 断线但保留样本。
rawX = rel;
rawY = hb;
rawY(~valid) = NaN;
[rawX, rawY] = break_gaps(rawX, rawY, gap);

% 5 ms 网格从首个压力样本开始；样本之间保持最近 HB。
n = numel(rel);
tGrid = rel(1):STEP_S:rel(end);
gridRel = tGrid(:);
hbGrid = nan(numel(tGrid), 1);
validGrid = false(numel(tGrid), 1);
newSample = false(numel(tGrid), 1);
k = 0;
for gi = 1:numel(tGrid)
    while k < n && rel(k + 1) <= tGrid(gi)
        k = k + 1;
        newSample(gi) = true;
    end
    if k >= 1
        hbGrid(gi) = hb(k);
        validGrid(gi) = valid(k);
    end
end

% 三路高度 + K3 基准，200 Hz 每 5 ms 推进一次。
[hAll, k3, aligned] = run_heights(hbGrid, validGrid, newSample, ...
                                  alphaH, alphaK3);
% 三档高度各跑一遍单份垂速低通，每遍重新初始化。
vzAll = nan(numel(tGrid), 3);
for ch = 1:3
    vzAll(:, ch) = run_one_vz(hAll(:, ch), validGrid, newSample, ...
                              alphaV, aligned);
end

% 指标：抬放跟随延迟 + 静置波动。
steadyWin = [60 78; 96 108; 145 160];
edgeWin = [43 57; 82 92; 132 142];
names = {'5 Hz', '10 Hz', '20 Hz'};
delay = nan(1, 3);
stdv = nan(1, 3);
rawStdW = nan(1, size(steadyWin, 1));
stdvW = nan(3, size(steadyWin, 1));
for w = 1:size(steadyWin, 1)
    m = gridRel >= steadyWin(w, 1) & gridRel <= steadyWin(w, 2);
    rawStdW(w) = std(hbGrid(m & validGrid), 'omitnan');
    for ch = 1:3
        stdvW(ch, w) = std(hAll(m, ch), 'omitnan');
    end
end
for ch = 1:3
    stdv(ch) = mean(stdvW(ch, :), 'omitnan');
    d = nan(1, size(edgeWin, 1));
    for w = 1:size(edgeWin, 1)
        d(w) = lag_ms(gridRel, hbGrid, hAll(:, ch), validGrid, edgeWin(w, :));
    end
    delay(ch) = mean(d, 'omitnan');
end
rawMeanStd = mean(rawStdW, 'omitnan');
k3Delay = mean(arrayfun(@(w) lag_ms(gridRel, hbGrid, k3, validGrid, ...
                                    edgeWin(w, :)), 1:size(edgeWin, 1)));
k3StdW = nan(1, size(steadyWin, 1));
for w = 1:size(steadyWin, 1)
    m = gridRel >= steadyWin(w, 1) & gridRel <= steadyWin(w, 2);
    k3StdW(w) = std(k3(m), 'omitnan');
end
k3Std = mean(k3StdW, 'omitnan');

fprintf('\nBHL200 离线回放：%s\n', csvPath);
fprintf('高度低通 200 Hz Q16：5=%d 10=%d 20=%d；垂速 τ=2000 ms α=163/65536\n', ...
        9509, 17546, 29877);
fprintf('通道   抬放平均延迟(ms)   静置高度波动(cm)   相对原始下降\n');
fprintf('原始             -              %.2f              -\n', ...
        rawMeanStd);
for ch = 1:3
    fprintf('%-5s        %6.1f            %6.2f            %5.1f%%\n', ...
            names{ch}, delay(ch), stdv(ch), ...
            100 * (1 - stdv(ch) / rawMeanStd));
end
fprintf('K3基准      %6.1f            %6.2f            %5.1f%%\n', ...
        k3Delay, k3Std, 100 * (1 - k3Std / rawMeanStd));

% 首选：在延迟可接受的前提下优先波动最小；这里给出 5/10/20 中
% 静置波动最小、且延迟不超过 2 倍最快档的一档。
[~, bestNoise] = min(stdv);
fastest = min(delay);
best = bestNoise;
if delay(bestNoise) > max(2 * fastest, 120)
    [~, best] = min(abs(delay - max(2 * fastest, 120)));
end
fprintf('离线首选：%s（延迟 %.1f ms，静置波动 %.2f cm）；', ...
        names{best}, delay(best), stdv(best));
fprintf('三档均远快于 K3 0.05305 Hz，最终以板上实测为准。\n');

% 画图：上高度，下垂速；原始 HB 用实际样本时间戳，滤波用 5 ms 网格。
fig = figure('Color', 'w', 'Position', [80 60 1500 900]);
ax1 = subplot(2, 1, 1);
hold(ax1, 'on');
% 快线先画，5 Hz 和原始 HB 后画，避免被 20 Hz 噪声线盖住。
hH = gobjects(1, 3);
colors = [0.000 0.447 0.741; 0.850 0.325 0.098; 0.466 0.674 0.188];
styles = {'-', '--', '-.'};
hK3 = plot(ax1, gridRel, k3, ':', 'Color', [0 0 0], 'LineWidth', 1.0);
for ch = 3:-1:1
    hH(ch) = plot(ax1, gridRel, hAll(:, ch), styles{ch}, ...
                  'Color', colors(ch, :), 'LineWidth', 1.2);
end
hRaw = plot(ax1, rawX, rawY, '-', 'Color', [0.55 0.55 0.55], ...
            'LineWidth', 0.75);
grid(ax1, 'on');
xlabel(ax1, '板端相对时间 rel\_s (s)');
ylabel(ax1, '高度 (cm，向上为正)');
title(ax1, '200 Hz 高度低通回放：原始 HB / 5,10,20 Hz / K3 基准');
legend(ax1, [hRaw hH hK3], ...
       [{'HB 原始（实际样本时间）'}, ...
        {'5 Hz（200 Hz）', '10 Hz（200 Hz）', '20 Hz（200 Hz）'}, ...
        {'K3 0.05305 Hz'}], 'Location', 'best');
set(ax1, 'FontName', 'Microsoft YaHei');
xlim(ax1, [min(rel) max(rel)]);

ax2 = subplot(2, 1, 2);
hold(ax2, 'on');
hV = gobjects(1, 3);
for ch = 3:-1:1
    hV(ch) = plot(ax2, gridRel, vzAll(:, ch), styles{ch}, ...
                  'Color', colors(ch, :), 'LineWidth', 1.2);
end
grid(ax2, 'on');
xlabel(ax2, '板端相对时间 rel\_s (s)');
ylabel(ax2, '垂速 (cm/s，向上为正)');
title(ax2, '单份垂速低通（0.07957747 Hz）：三档高度分别回放');
legend(ax2, hV, {'5 Hz 高度 → vz', '10 Hz 高度 → vz', ...
                 '20 Hz 高度 → vz'}, 'Location', 'best');
set(ax2, 'FontName', 'Microsoft YaHei');
xlim(ax2, [min(rel) max(rel)]);

exportgraphics(fig, pngPath, 'Resolution', 200, ...
               'BackgroundColor', 'white');
close(fig);
out = pngPath;
fprintf('BHL200 回放图已导出：%s\n', pngPath);
end

function [hAll, k3, aligned] = run_heights(hb, valid, newSample, alphaH, alphaK3)
% 三路高度并行 + K3 基准；首个有效样本/失效恢复对齐，失效输出 NaN。
n = numel(hb);
hAll = nan(n, 3);
k3 = nan(n, 1);
h = zeros(1, 3);
k3v = 0;
aligned = false(n, 1);
for i = 1:n
    if newSample(i)
        if valid(i)
            if ~aligned(i)
                h = hb(i) * [1 1 1];
                k3v = hb(i);
                aligned(i) = true;
            else
                h = h + alphaH .* (hb(i) - h);
                k3v = k3v + alphaK3 * (hb(i) - k3v);
            end
        else
            h = [NaN NaN NaN];
            k3v = NaN;
            aligned(i) = false;
        end
    elseif aligned(i)
        h = h + alphaH .* (hb(i) - h);
        k3v = k3v + alphaK3 * (hb(i) - k3v);
    end
    hAll(i, :) = h;
    k3(i) = k3v;
    if i < n
        aligned(i + 1) = aligned(i);
    end
end
end

function vz = run_one_vz(h, valid, newSample, alphaV, aligned)
% 单份垂速状态：选中高度差分 / 5 ms → 垂速低通；每遍重新初始化。
n = numel(h);
vz = nan(n, 1);
v = 0;
prev = 0;
have = false;
for i = 1:n
    if newSample(i)
        if valid(i)
            if ~have
                v = 0;
                prev = h(i);
                have = true;
            else
                raw = (h(i) - prev) * 1000 / 5;
                v = v + alphaV * (raw - v);
                prev = h(i);
            end
        else
            v = NaN;
            prev = NaN;
            have = false;
        end
    elseif have && aligned(i)
        raw = (h(i) - prev) * 1000 / 5;
        v = v + alphaV * (raw - v);
        prev = h(i);
    end
    vz(i) = v;
end
vz(~aligned) = NaN;
end

function lag = lag_ms(t, raw, filt, valid, win)
% 在抬放窗内搜滤波相对原始 HB 的滞后；原始按最近样本保持。
m = t >= win(1) & t <= win(2) & valid & isfinite(raw) & isfinite(filt);
x = raw(m);
y = filt(m);
if numel(x) < 20
    lag = NaN;
    return;
end
best = inf;
bestLag = 0;
for L = 0:min(1000, numel(x) - 1)
    if L == 0
        xx = x;
        yy = y;
    else
        xx = x(1:end-L);
        yy = y(1+L:end);
    end
    mse = mean((yy - xx).^2);
    if mse < best
        best = mse;
        bestLag = L;
    end
end
lag = bestLag * 5;
end

function [x, y] = break_gaps(x, y, gap)
% 在 gap 样本前插入 NaN，保留缺口后的首个样本。
x = x(:);
y = y(:);
gap = gap(:);
nGap = sum(gap(2:end));
n = numel(x);
xOut = zeros(n + nGap, 1);
yOut = zeros(n + nGap, 1);
j = 1;
xOut(j) = x(1);
yOut(j) = y(1);
for i = 2:n
    if gap(i)
        j = j + 1;
        xOut(j) = x(i);
        yOut(j) = NaN;
    end
    j = j + 1;
    xOut(j) = x(i);
    yOut(j) = y(i);
end
x = xOut;
y = yOut;
end

function v = get_var(tbl, name)
% 兼容 UTF-8 BOM 的列名查找（不区分大小写）。
vars = tbl.Properties.VariableNames;
target = lower(strrep(name, char(65279), ''));
for i = 1:numel(vars)
    if strcmp(lower(strrep(vars{i}, char(65279), '')), target)
        v = tbl.(vars{i});
        return;
    end
end
error('CSV 缺少列：%s', name);
end
