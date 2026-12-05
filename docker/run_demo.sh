#!/bin/bash
# FBUS-EKF headless demo (see Dockerfile header).
set -u
ROOT=/opt/FBUS-EKF
WORK=/tmp/fbus_work
rm -rf $WORK && cp -r $ROOT/matlab $WORK
cd $WORK
PASS=1
cat /opt/upstream_build_status.txt 2>/dev/null

echo "===================== Part 1: MATLAB EKF in GNU Octave ====================="
# (upstream YAML.read is a Java/classdef wrapper that Octave cannot load -> docker/octave/yaml_read_simple.m)
# Generate a headless copy of the upstream main script: drop clc/clear/close/figure,
# take the dataset path from the environment, stop before the plotting section.
LC_ALL=C sed -n '1,/^%% Plot system state/p' $ROOT/matlab/FBUS_EKF.m \
  | LC_ALL=C sed -e '/^clc;/d' -e '/^clear all;/d' -e '/^close all;/d' -e '/^figure(1)/d' -e '/^%% Plot system state/d' \
                 -e "s#^datasetPath = .*#datasetPath = getenv('FBUS_DATASET');#" -e 's#YAML\.read(#yaml_read_simple(#' > fbus_ekf_headless.m
cat $ROOT/docker/octave/ekf_metrics.m >> fbus_ekf_headless.m
cp $ROOT/docker/octave/yaml_read_simple.m .
for ds in dataset/landdata/dataset-02 dataset/waterdata/dataset-06; do
  echo "--- $ds"
  FBUS_DATASET=$ds FBUS_METRIC_FILE=$WORK/metric_$(basename $ds).txt \
    timeout 1800 octave-cli --no-gui --norc -q --eval "warning('off','all'); fbus_ekf_headless" 2>&1 | grep -v "^warning" 
  if [ ! -s $WORK/metric_$(basename $ds).txt ]; then echo "[demo] Octave EKF failed on $ds"; PASS=0; continue; fi
  read rms_cpp rms_vis n < $WORK/metric_$(basename $ds).txt
  awk -v a=$rms_cpp 'BEGIN{exit !(a<0.10)}' || { echo "[demo] Octave EKF deviates from authors' C++ output (rigid-aligned RMS $rms_cpp m)"; PASS=0; }
done

echo "============ Part 2: upstream C++ refraction triangulation replay ============"
# config/camerainfo1.yml is the calibration that reproduces the authors' recorded
# underwater image.txt exactly (camerainfo.yml / camerainfoOnboard.yml do not).
CAMCFG=${FBUS_CAMCFG:-config/camerainfo1.yml}
echo "[demo] camera calibration: $CAMCFG"
LAND=$ROOT/matlab/dataset/landdata/dataset-02/corners.txt
awk '{for(i=0;i<4;i++){j=(i+1)%4; a=3+3*i; b=3+3*j; s+=sqrt(($a-$b)^2+($(a+1)-$(b+1))^2+($(a+2)-$(b+2))^2); n++}} END{printf "[demo] reference: marker side length triangulated in AIR (land dataset-02 corners): %.4f m\n", s/n}' $LAND
mkdir -p $WORK/replay
cd $ROOT/C++
xvfb-run -a refraction_replay $ROOT/matlab/dataset/waterdata/dataset-06/corners.txt \
    $ROOT/matlab/dataset/waterdata/dataset-06/image.txt $CAMCFG config/paramconfig.yml $WORK/replay 2>&1 \
    | grep -v "Gtk-WARNING\|^$"
[ "${PIPESTATUS[0]}" = 0 ] || { echo "[demo] refraction replay failed"; PASS=0; }
rm -f test.avi

echo "===== Part 3: EKF (Octave) on underwater marker poses with / without refraction correction ====="
cd $WORK
for mode in refract pinhole normal; do
  d=dataset/waterdata/dataset-06-$mode; mkdir -p $d
  cp dataset/waterdata/dataset-06/imu.txt dataset/waterdata/dataset-06/fusion.txt $d/
  cp replay/image_$mode.txt $d/image.txt
  FBUS_DATASET=$d FBUS_METRIC_FILE=$WORK/metric_$mode.txt FBUS_TRAJ_FILE=$WORK/traj_$mode.txt \
    timeout 1800 octave-cli --no-gui --norc -q --eval "warning('off','all'); fbus_ekf_headless" 2>&1 | grep "Kabsch\|vision-only"
  [ -s $WORK/traj_$mode.txt ] || { echo "[demo] EKF failed for $mode"; PASS=0; }
done
cp $ROOT/docker/octave/compare_traj.m .
TRAJ_REF=traj_refract.txt TRAJ_OTHERS="pinhole normal" octave-cli --no-gui --norc -q --eval "compare_traj" 2>&1 | grep -v "^warning" || PASS=0

if [ $PASS = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
