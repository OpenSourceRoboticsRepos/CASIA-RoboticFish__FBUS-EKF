% Appended after the (generated) upstream FBUS_EKF main loop: compute metrics.
% Variables from the upstream script: Time, EKFResults (rows 1:3 = position),
% VisionOnlyResults (rows 1:3 = position), fusiondata (authors' C++ output).
tf = fusiondata(:,1); pf = fusiondata(:,2:4);
sel = tf >= Time(1) & tf <= Time(end);
pe = interp1(Time, EKFResults(1:3,:)', tf(sel));
d_cpp = sqrt(sum((pe - pf(sel,:)).^2, 2));
% The C++ filter starts at the origin of its own frame; align (rigid, Kabsch) before comparing.
A = pe; B = pf(sel,:); ma = mean(A,1); mb = mean(B,1);
[U,~,V] = svd((B-mb)'*(A-ma)); D = eye(3); D(3,3) = sign(det(U*V'));
R = U*D*V'; Bal = (R'*(B-mb)')' + ma;
d_cpp_al = sqrt(sum((A - Bal).^2, 2));
d_off = sqrt(sum(((A-A(1,:)) - (B-B(1,:))).^2, 2));
d_vis = sqrt(sum((EKFResults(1:3,:) - VisionOnlyResults(1:3,:)).^2, 1));
L_ekf = sum(sqrt(sum(diff(EKFResults(1:3,:),1,2).^2,1)));
L_cpp = sum(sqrt(sum(diff(pf,1,1).^2,2)));
ext = max(EKFResults(1:3,:),[],2) - min(EKFResults(1:3,:),[],2);
printf('[ekf] dataset %s: %d IMU samples, %d visual epochs, duration %.1f s\n', datasetPath, rows(imudata), numel(Time), Time(end)-Time(1));
printf('[ekf] trajectory extent [m]: x %.3f y %.3f z %.3f; path length Octave EKF %.3f m, authors C++ EKF %.3f m\n', ext(1), ext(2), ext(3), L_ekf, L_cpp);
printf('[ekf] Octave-EKF vs authors C++ fusion.txt position (raw frames):        RMS %.4f m (n=%d)\n', sqrt(mean(d_cpp.^2)), numel(d_cpp));
printf('[ekf] Octave-EKF vs authors C++ fusion.txt, start-point aligned:          RMS %.4f m, max %.4f m\n', sqrt(mean(d_off.^2)), max(d_off));
printf('[ekf] Octave-EKF vs authors C++ fusion.txt, rigid (Kabsch) aligned:       RMS %.4f m, max %.4f m (rotation %.1f deg)\n', sqrt(mean(d_cpp_al.^2)), max(d_cpp_al), acosd((trace(R)-1)/2));
printf('[ekf] Octave-EKF vs vision-only (marker) position:   RMS %.4f m, mean %.4f m, max %.4f m\n', sqrt(mean(d_vis.^2)), mean(d_vis), max(d_vis));
printf('[ekf] final state: p = [%.3f %.3f %.3f], euler = [%.1f %.1f %.1f] deg, |g| = %.3f\n', EKFResults(1:3,end), EKFResults(20:22,end), norm(EKFResults(17:19,end)));
fid = fopen(getenv('FBUS_METRIC_FILE'), 'w'); fprintf(fid, '%f %f %d\n', sqrt(mean(d_cpp_al.^2)), sqrt(mean(d_vis.^2)), numel(Time)); fclose(fid);
if ~isempty(getenv('FBUS_TRAJ_FILE'))
  traj = [Time, EKFResults(1:3,:)', VisionOnlyResults(1:3,:)'];
  save('-ascii', getenv('FBUS_TRAJ_FILE'), 'traj');
end
