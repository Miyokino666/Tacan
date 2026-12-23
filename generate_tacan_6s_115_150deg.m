%% Generate ideal TACAN baseband for a 115-to-150 degree bearing to the station.
% Reuse the original 6-second model's settings and random seed.
rootDir = fileparts(mfilename('fullpath'));
sourceModel = fullfile(rootDir, 'output', 'tacan_6s', 'tacan_6s_model.mat');
assert(isfile(sourceModel), ...
    'The original model is missing. Run generate_tacan_6s first.');
source = load(sourceModel, 'model');

cfg = source.model.cfg;
bearingToStationDeg = [115, 150];
stationRadialDeg = mod(bearingToStationDeg + 180, 360);
cfg.bearingStartDeg = stationRadialDeg(1);
cfg.bearingEndDeg = stationRadialDeg(2);
cfg.noiseStdBaseband = 0;
cfg.noiseStdRF = 0;
cfg.outputDir = fullfile(rootDir, 'output', 'tacan_6s_to_station_115_150deg');
cfg.writeBaseband = true;
cfg.writeFullRF = false;
cfg.plot = false;

[model, report] = tacan_build_model(cfg);
model.truth.StationRadial_deg = model.truth.Bearing_deg;
model.truth.BearingToStation_deg = mod(model.truth.StationRadial_deg + 180, 360);
if ~isfolder(cfg.outputDir)
    mkdir(cfg.outputDir);
end

save(fullfile(cfg.outputDir, 'tacan_6s_model.mat'), 'model', 'report', '-v7.3');
writetable(model.pulses, fullfile(cfg.outputDir, 'pulse_events.csv'));
writetable(model.pairs, fullfile(cfg.outputDir, 'pair_events.csv'));
writetable(model.references, fullfile(cfg.outputDir, 'reference_groups.csv'));
writetable(model.interrogations, fullfile(cfg.outputDir, 'interrogations.csv'));
writetable(removevars(model.truth, 'Bearing_deg'), fullfile(cfg.outputDir, 'bearing_truth.csv'));
tacan_export_waveform(model, 'baseband', fullfile(cfg.outputDir, 'baseband.f32'));

fprintf('Bearing to station: %.1f to %.1f deg over %.1f s\n', ...
    bearingToStationDeg(1), bearingToStationDeg(2), cfg.duration);
fprintf('Station radial: %.1f to %.1f deg\n', stationRadialDeg(1), stationRadialDeg(2));
fprintf('Output: %s\n', cfg.outputDir);
