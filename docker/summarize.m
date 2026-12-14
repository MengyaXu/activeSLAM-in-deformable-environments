% Print a metrics table of the result/<tag>.mat files of one environment.
% Usage: octave-cli summarize.m <work_dir> <env_name> <tag1> [<tag2> ...]
% Writes "ok" or "fail" to <work_dir>/summary_status.txt.
args = argv();
work_dir = args{1};
env_name = args{2};
tags = args(3:end);
ok = true;
printf('[demo] %-8s %-16s %5s %4s %10s %10s %10s %10s %12s %9s %8s\n', 'env', 'planner', 'steps', 'M', ...
  'er_ave[m]', 'er_max[m]', 'ef_ave[m]', 'trace(P)', 'sum trace(P)', 'num_vis', 'all_seen');
for k = 1:numel(tags)
  f = fullfile(work_dir, 'result', [tags{k}, '.mat']);
  if ~exist(f, 'file')
    printf('[demo] %-8s %-16s MISSING (run failed)\n', env_name, tags{k});
    ok = false;
    continue;
  end
  s = load(f);
  vals = full([s.er_ave, s.er_max, s.ef_ave, s.traceP, s.traceP_all]);
  if s.step_vis > 0
    seen = sprintf('step %d', s.step_vis);
  else
    seen = 'no';
  end
  printf('[demo] %-8s %-16s %5d %4d %10.4f %10.4f %10.4f %10.4f %12.3f %9d %8s\n', env_name, tags{k}, ...
    s.N, s.M, vals, s.num_vis, seen);
  if any(~isfinite(vals)) || s.num_vis == 0 || numel(s.er2) ~= s.N
    ok = false;
  end
end
fid = fopen(fullfile(work_dir, 'summary_status.txt'), 'w');
if ok
  fputs(fid, 'ok');
else
  fputs(fid, 'fail');
end
fclose(fid);
