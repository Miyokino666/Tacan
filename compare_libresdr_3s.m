function fig = compare_libresdr_3s(mode, rxPath)
% Prepare the first 3 seconds, or overlay the full transmit and receive envelopes.
if nargin < 1
    mode = 'compare';
end
fs = 5e6;
sampleCount = 3 * fs;
rootDir = fileparts(mfilename('fullpath'));
dataDir = fullfile(rootDir, 'output', 'tacan_6s_to_station_115_150deg');
workDir = fullfile(dataDir, 'rf_compare_3s');
txPath = fullfile(workDir, 'tx_iq_3s.bin');
if nargin < 2
    rxPath = fullfile(workDir, 'rx_iq.bin');
end

if strcmp(mode, 'prepare')
    if ~isfolder(workDir)
        mkdir(workDir);
    end
    source = readSamples(fullfile(dataDir, 'baseband.f32'), [1 sampleCount], 'single=>single');
    assert(numel(source) == sampleCount && all(isfinite(source) & source >= 0) && max(source) > 0, ...
        'Expected 3 seconds of nonnegative finite envelope samples.');
    iq = zeros(2, sampleCount, 'int16');
    iq(1,:) = int16(16 * round(511 * (source / max(source))));
    [fid, msg] = fopen(txPath, 'wb', 'ieee-le');
    assert(fid >= 0, '%s', msg);
    closer = onCleanup(@() fclose(fid)); %#ok<NASGU>
    assert(fwrite(fid, iq, 'int16') == 2 * sampleCount, 'Incomplete TX file.');
    fprintf('TX 已准备好，%.0f 个 IQ 样点，%.0f 字节。\n%s\n', sampleCount, 4 * sampleCount, txPath);
    fig = [];
    return
end
assert(strcmp(mode, 'compare'), 'Use mode prepare or compare.');

tx = readEnvelope(txPath, 16);
rx = readEnvelope(rxPath, 1);
assert(numel(tx) == sampleCount && numel(rx) >= sampleCount, ...
    'Check the file size and scan format. The recording must cover all 3 seconds.');
[startIndex, alignmentScore] = findStart(tx, rx, fs);
assert(alignmentScore >= 0.25, ...
    'No reliable match (correlation %.3f). Check the scan format, capture and signal level.', alignmentScore);
rx = rx(startIndex:startIndex + sampleCount - 1);

% Use one gain factor for the whole recording. Keep noise and pulse variations.
stride = 8;
txFit = double(tx(1:stride:end));
rxFit = double(rx(1:stride:end));
gain = dot(txFit, rxFit) / dot(txFit, txFit);
assert(isfinite(gain) && gain > 0, 'Cannot fit a positive RX gain.');
fprintf('发射段起点 %.6f s，匹配相关系数 %.3f，显示比例 RX ÷ %.4g。\n', ...
    (startIndex - 1) / fs, alignmentScore, gain);
rx = rx / single(gain);

fig = figure('Name', 'LibreSDR 收发整段对比', 'NumberTitle', 'off', 'Color', 'w');
ax = axes(fig, 'FontName', 'Microsoft YaHei');
hold(ax, 'on');
out = plot(ax, nan, nan, '.', 'Color', [0.06 0.36 0.65], 'DisplayName', '左板发前');
in = plot(ax, nan, nan, '.', 'Color', [0.80 0.31 0.10], 'DisplayName', '右板收后');
title(ax, '发射前与接收后的完整 3 秒');
description = subtitle(ax, '');
xlabel(ax, '对齐后的时间（秒）');
ylabel(ax, '幅度（换算到发射输入刻度）');
legend(ax, 'Location', 'best');
grid(ax, 'on');
xlim(ax, [0 3]);
ylim(ax, [0 1.08 * double(max(max(tx), max(rx)))]);
setappdata(ax, 'WaveformViewListener', addlistener(ax, 'XLim', 'PostSet', @redraw));
redraw([], []);

    function redraw(~, ~)
        limits = ax.XLim;
        first = max(1, min(sampleCount, ceil(limits(1) * fs) + 1));
        last = max(first, min(sampleCount, floor(limits(2) * fs) + 1));
        count = last - first + 1;
        if count <= 50000
            t = ((first:last) - 1) / fs;
            set(out, 'XData', t, 'YData', tx(first:last), 'LineStyle', '-', 'Marker', 'none');
            set(in, 'XData', t, 'YData', rx(first:last), 'LineStyle', '-', 'Marker', 'none');
            description.String = sprintf('原始样点 · 接收幅度 ÷ %.4g', gain);
            return
        end
        width = max(2, ceil(count / 3000));
        starts = first:width:last;
        stops = min(starts + width - 1, last);
        t = ((starts + stops) / 2 - 1) / fs;
        txPeaks = arrayfun(@(lo, hi) max(tx(lo:hi)), starts, stops);
        rxPeaks = arrayfun(@(lo, hi) max(rx(lo:hi)), starts, stops);
        set(out, 'XData', t, 'YData', txPeaks, 'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', 3);
        set(in, 'XData', t, 'YData', rxPeaks, 'LineStyle', 'none', 'Marker', '.', 'MarkerSize', 6);
        description.String = sprintf('全览按每 %.3g ms 画峰值 · 接收幅度 ÷ %.4g · 放大查看原始样点', ...
            1000 * width / fs, gain);
    end
end

function data = readSamples(path, sizeSpec, precision)
[fid, msg] = fopen(path, 'rb', 'ieee-le');
assert(fid >= 0, 'Cannot open %s (%s).', path, msg);
closer = onCleanup(@() fclose(fid)); %#ok<NASGU>
data = fread(fid, sizeSpec, precision);
end

function amplitude = readEnvelope(path, divisor)
info = dir(path);
assert(isscalar(info) && ~info.isdir && info.bytes > 0 && mod(info.bytes, 4) == 0, ...
    'Expected one interleaved int16 IQ pair per sample in %s.', path);
amplitude = zeros(info.bytes / 4, 1, 'single');
[fid, msg] = fopen(path, 'rb', 'ieee-le');
assert(fid >= 0, '%s', msg);
closer = onCleanup(@() fclose(fid)); %#ok<NASGU>
for first = 1:1e6:numel(amplitude)
    last = min(first + 1e6 - 1, numel(amplitude));
    iq = fread(fid, [2, last - first + 1], 'int16=>single');
    assert(size(iq, 2) == last - first + 1, 'Incomplete IQ block.');
    amplitude(first:last) = hypot(iq(1,:), iq(2,:)).' / single(divisor);
end
end

function [index, score] = findStart(tx, rx, fs)
% Compare the first 40 ms, then refine the peak at the original sample rate.
width = 25;
templateCount = round(0.040 * fs);
template = tx(1:templateCount);
reference = mean(reshape(template, width, []), 1).';
reference = reference - mean(reference);
coarse = mean(reshape(rx(1:width * floor(numel(rx)/width)), width, []), 1).';
nfft = 2^nextpow2(numel(coarse) + numel(reference) - 1);
cross = real(ifft(fft(coarse, nfft) .* fft(flipud(reference), nfft)));
last = floor((numel(rx) - numel(tx)) / width) + 1;
starts = 1:last;
ends = starts + numel(reference);
runningSum = [0; cumsum(double(coarse))];
runningSquares = [0; cumsum(double(coarse).^2)];
variance = runningSquares(ends) - runningSquares(starts) - ...
    (runningSum(ends) - runningSum(starts)).^2 / numel(reference);
similarity = double(cross(ends - 1)) ./ (norm(double(reference)) * sqrt(max(variance, 1)));
[~, best] = max(similarity);
guess = (best - 1) * width + 1;

template = double(template) - mean(double(template));
templateNorm = norm(template);
score = -Inf;
index = guess;
limit = numel(rx) - numel(tx) + 1;
for start = max(1, guess - 2 * width):min(limit, guess + 2 * width)
    segment = double(rx(start:start + templateCount - 1));
    segment = segment - mean(segment);
    similarity = dot(segment, template) / max(norm(segment) * templateNorm, eps);
    if similarity > score
        score = similarity;
        index = start;
    end
end
end
