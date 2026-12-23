function fig = plot_att_kp(csvFile, timeRange)
% 绘制 Kp 对比日志。省略文件时读取 data/logs 中最新的 att_kp CSV。
% 第二个参数为相对机载时间范围，例如 plot_att_kp([], [32 47])。

if nargin < 1 || isempty(csvFile)
    repoRoot = fileparts(fileparts(mfilename('fullpath')));
    logFolder = fullfile(repoRoot, 'data', 'logs');
    logs = dir(fullfile(logFolder, 'att_kp_*.csv'));
    if isempty(logs)
        error('没有找到 Kp 对比 CSV，请指定文件路径。');
    end
    [~, order] = sort({logs.name});
    csvFile = fullfile(logFolder, logs(order(end)).name);
end

data = readtable(csvFile, 'VariableNamingRule', 'preserve');
if height(data) < 2
    error('CSV 至少需要两条记录。');
end

% 从日志读取三组实际 Kp，避免沿用旧固件的图例。
gainQ15 = data{:, {'kp0_q15', 'kp1_q15', 'kp2_q15'}};
if any(~isfinite(gainQ15), 'all') || any(gainQ15 ~= gainQ15(1, :), 'all')
    error('日志中的 Kp 无效或中途变化，请按参数组分开绘图。');
end
gainNames = compose('%g', gainQ15(1, :) / 32768);

% 机载计数器为 24 MHz 的无符号 32 位计数器。累加拍间差保留回绕前后的时间。
time = [0; cumsum(mod(diff(double(data.tick)), 2^32))] / 24e6;
if nargin < 2 || isempty(timeRange)
    timeRange = [0, time(end)];
else
    validateattributes(timeRange, {'numeric'}, {'vector', 'numel', 2, 'finite', 'increasing'});
    timeRange = [max(0, timeRange(1)), min(time(end), timeRange(2))];
end
keep = time >= timeRange(1) & time <= timeRange(2);
if timeRange(2) <= timeRange(1) || nnz(keep) < 2
    error('指定的时间范围内至少需要两条记录，日志范围为 0 到 %.2f 秒。', time(end));
end
time = time(keep);
data = data(keep, :);

roll = data{:, {'roll_0_deg', 'roll_1_deg', 'roll_2_deg'}};
pitch = data{:, {'pitch_0_deg', 'pitch_1_deg', 'pitch_2_deg'}};
valid = data.sample_valid == 1 & ...
    data{:, {'group0_valid', 'group1_valid', 'group2_valid'}} == 1;
roll(~valid) = NaN;
pitch(~valid) = NaN;

% 标称回传每 50 ms 一帧。连续缺帧时插入空点，避免跨缺口连线。
lineRows = (1:numel(time))' + cumsum([false; diff(time) > 0.125]);
lineTime = nan(lineRows(end), 1);
lineAngles = nan(lineRows(end), 6);
lineTime(lineRows) = time;
lineAngles(lineRows, :) = [roll, pitch];

fig = figure('Name', '带桨台架 Kp 对比', 'Color', 'w', ...
    'Position', [80, 80, 1280, 940], 'DefaultAxesFontName', 'Microsoft YaHei', ...
    'DefaultTextFontName', 'Microsoft YaHei');
layout = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
[~, name, extension] = fileparts(csvFile);
title(layout, '姿态估计 Kp 台架对比', 'FontWeight', 'bold', 'FontSize', 19);
subtitle(layout, [name, extension], 'Interpreter', 'none');

ax = gobjects(4, 1);
for i = 1:4
    ax(i) = nexttile(layout);
    grid(ax(i), 'on');
    hold(ax(i), 'on');
end

pwmNames = {'pwm0', 'pwm1', 'pwm2', 'pwm3'};
active = false(size(time));
hasPwm = all(ismember(pwmNames, data.Properties.VariableNames));
if hasPwm
    pwm = data{:, pwmNames};
    if ismember('frame_version', data.Properties.VariableNames)
        pwm(data.frame_version < 3, :) = NaN;
    end
    hasPwm = any(isfinite(pwm), 'all');
end
if hasPwm
    active = any(pwm > 0, 2);
    if isequaln(pwm, repmat(pwm(:, 1), 1, 4))
        stairs(ax(1), time, pwm(:, 1), 'Color', [0.20, 0.29, 0.40], 'LineWidth', 1.7);
    else
        stairs(ax(1), time, pwm, 'LineWidth', 1.3);
        legend(ax(1), {'PWM 0', 'PWM 1', 'PWM 2', 'PWM 3'}, 'Location', 'northeast');
    end
    ylim(ax(1), 'padded');
else
    text(ax(1), 0.5, 0.5, '该时段无实际 PWM 数据', 'Units', 'normalized', ...
        'HorizontalAlignment', 'center');
end
ylabel(ax(1), '四路 PWM');

colors = [0.15, 0.39, 0.68; 0.09, 0.51, 0.35; 0.75, 0.25, 0.28];
styles = {'-', '--', '-'};
labels = cellstr("Kp=" + gainNames);
curves = gobjects(1, 3);
for axisIndex = 1:2
    axesIndex = axisIndex + 1;
    for group = [1, 3, 2]
        angleIndex = (axisIndex - 1) * 3 + group;
        curves(group) = plot(ax(axesIndex), lineTime, lineAngles(:, angleIndex), ...
            'Color', colors(group, :), 'LineStyle', styles{group}, 'LineWidth', 1.25);
    end
    if axisIndex == 1
        legend(ax(axesIndex), curves, labels, 'Location', 'northeast', 'NumColumns', 3);
    end
end
ylabel(ax(2), '滚转 Roll (°)');
ylabel(ax(3), '俯仰 Pitch (°)');

yline(ax(4), 0, 'Color', [0.55, 0.61, 0.69], 'HandleVisibility', 'off');
plot(ax(4), lineTime, lineAngles(:, 3) - lineAngles(:, 2), ...
    'Color', [0.14, 0.43, 0.65], 'LineWidth', 1.3);
plot(ax(4), lineTime, lineAngles(:, 6) - lineAngles(:, 5), ...
    'Color', [0.53, 0.25, 0.52], 'LineWidth', 1.3);
legend(ax(4), {'滚转差值', '俯仰差值'}, 'Location', 'northeast', 'NumColumns', 2);
ylabel(ax(4), "差值 " + gainNames(3) + " − " + gainNames(2) + " (°)");
xlabel(ax(4), '试验时间 (s)，基于机载时间戳');

% 浅蓝色标出电机运转段。先按原始曲线确定纵轴，保证差值峰值完整显示。
activeStarts = find(diff([false; active]) == 1);
activeStops = find(diff([active; false]) == -1);
for i = 1:4
    ylim(ax(i), 'padded');
    y = ylim(ax(i));
    for interval = 1:numel(activeStarts)
        left = time(activeStarts(interval));
        nextRow = activeStops(interval) + 1;
        right = time(min(nextRow, numel(time)));
        shading = patch(ax(i), [left, right, right, left], [y(1), y(1), y(2), y(2)], ...
            [0.93, 0.95, 0.98], 'EdgeColor', 'none', 'HitTest', 'off', ...
            'PickableParts', 'none', 'HandleVisibility', 'off');
        uistack(shading, 'bottom');
    end
    ax(i).Layer = 'top';
end

linkaxes(ax, 'x');
xlim(ax(1), timeRange);
end
