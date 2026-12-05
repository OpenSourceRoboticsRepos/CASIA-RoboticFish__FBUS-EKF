% Compare EKF trajectories computed from marker poses triangulated with
% refraction correction (reference) and without (pinhole / normal).
ref = load(getenv('TRAJ_REF')); names = strsplit(getenv('TRAJ_OTHERS'), ' ');
for k = 1:numel(names)
  o = load(['traj_' names{k} '.txt']);
  n = min(rows(ref), rows(o));
  d  = sqrt(sum((ref(1:n,2:4) - o(1:n,2:4)).^2, 2));
  dv = sqrt(sum((ref(1:n,5:7) - o(1:n,5:7)).^2, 2));
  printf('[cmp] EKF position, %-7s vs refraction-corrected: RMS %.4f m, mean %.4f m, max %.4f m (vision-only: RMS %.4f m)\n', names{k}, sqrt(mean(d.^2)), mean(d), max(d), sqrt(mean(dv.^2)));
end
