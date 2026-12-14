% Generate the noise file noise/noise2.mat with the upstream getNoise.m (seeded).
% Usage: octave-cli gen_noise.m <work_dir> <seed>
args = argv();
addpath(fullfile(fileparts(mfilename('fullpath')), 'octave_shims'), '-end');
pkg load statistics
% Octave's 'save name' writes the file 'name' (no .mat added; 'load name' finds it
% again) in its text format by default: use the MATLAB v7 binary format instead.
save_default_options('-mat7-binary');
cd(args{1});
seed = str2double(args{2});
randn('state', seed);
rand('state', seed);
run(fullfile(args{1}, 'getNoise.m'));
s = load('noise/noise2');
printf('[demo] noise generated: %s\n', strjoin(fieldnames(s)', ' '));
