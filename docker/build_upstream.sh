#!/bin/bash
# Compile/link-check the upstream C++ project out of tree (upstream files untouched).
set -e
ls /usr/local/share/OpenCV/OpenCVConfig.cmake
cd /opt/FBUS-EKF/C++
rm -rf /tmp/fbus_build && mkdir /tmp/fbus_build && cd /tmp/fbus_build
cmake /opt/FBUS-EKF/C++ \
      \
      -DCMAKE_EXE_LINKER_FLAGS="-Wl,--allow-shlib-undefined" 2>&1 | tail -20
if make -k -j"$(nproc)" FBUS_EKF 2>&1 | tee /tmp/fbus_build/make.log | tail -30; then :; fi
if ls /opt/FBUS-EKF/C++/build/bin/FBUS_EKF >/dev/null 2>&1; then
  echo "[build] upstream FBUS_EKF linked OK" | tee /opt/upstream_build_status.txt
else
  echo "[build] upstream FBUS_EKF did NOT link (see image /tmp/fbus_build/make.log)" | tee /opt/upstream_build_status.txt
fi
exit 0
