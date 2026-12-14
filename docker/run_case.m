% Run one upstream main script (EKF_main.m / global_main.m) headless in Octave.
% Usage: octave-cli run_case.m <work_dir> <main_script> <op> <n_steps> <tag>
% The upstream script is copied to <tag>_main.m inside <work_dir> with only its
% option lines changed (op, N, record=0, op_newNoise=1, record_noise=0,
% op_newGoal=0) and a final line that stores the metrics in result/<tag>.mat.
args = argv();
work_dir = args{1};
main_script = args{2};
op = str2double(args{3});
n_steps = str2double(args{4});
tag = args{5};

shim_dir = fullfile(fileparts(mfilename('fullpath')), 'octave_shims');
addpath(shim_dir, '-end');
pkg load statistics
% Octave's 'save name' writes the file 'name' (no .mat added; 'load name' finds it
% again) in its text format by default: use the MATLAB v7 binary format instead.
save_default_options('-mat7-binary');
graphics_toolkit('gnuplot');  % headless; no display in the container
set(0, 'defaultfigurevisible', 'off');
warning('off', 'all');

cd(work_dir);
src = fileread(main_script);
rules = {
  '(?m)^op = \d+;',          sprintf('op = %d;', op)
  '(?m)^N = \d+;',           sprintf('N = %d;', n_steps)
  '(?m)^record = 1;',        'record = 0;'
  '(?m)^op_newNoise = \d;',  'op_newNoise = 1;'
  '(?m)^record_noise = \d;', 'record_noise = 0;'
  '(?m)^op_newGoal = \d;',   'op_newGoal = 0;'   % global_main.m only
};
optional = [false; false; false; false; false; true];
for k = 1:rows(rules)
  if isempty(regexp(src, rules{k, 1}, 'once'))
    if optional(k)
      continue;
    end
    error('run_case: pattern %s not found in %s', rules{k, 1}, main_script);
  end
  src = regexprep(src, rules{k, 1}, rules{k, 2}, 'once');
end
src = [src, sprintf(['\nsave(''-v7'', ''result/%s.mat'', ''u'', ''traceP'', ''traceP_all'', ', ...
  '''num_vis'', ''num_unseen'', ''step_vis'', ''er2'', ''ef2'', ''er_ave'', ''er_max'', ', ...
  '''ef_ave'', ''ef_max'', ''t'', ''M'', ''N'', ''xr'', ''Pose'');\n', ...
  'set(figure(1), ''units'', ''pixels'', ''position'', [0 0 900 900], ''paperunits'', ''inches'', ''paperposition'', [0 0 9 9]);\n', ...
  'print(figure(1), ''-dpng'', ''-r100'', ''fig/%s.png'');\n'], tag, tag)];
% heart scripts never initialise step_vis (set only once every feature has been
% seen), which is an "undefined" error in MATLAB and Octave on short runs.
if isempty(regexp(src, '(?m)^step_vis = 0;', 'once'))
  src = regexprep(src, '(?m)^num_vis = 0;', 'num_vis = 0;\nstep_vis = 0;', 'once');
end
patched = [tag, '_main.m'];
fid = fopen(patched, 'w');
fputs(fid, src);
fclose(fid);
run(fullfile(work_dir, patched));
