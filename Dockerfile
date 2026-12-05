# FBUS-EKF (IROS 2021) replication image -- CPU only, headless.
#
#   docker build --progress=plain -t osrr/casia-roboticfish__fbus-ekf:demo .
#   docker run --rm --name osrr_fbusekf osrr/casia-roboticfish__fbus-ekf:demo
#
# The default command runs docker/run_demo.sh:
#   1. GNU Octave runs the authors' MATLAB EKF (matlab/FBUS_EKF.m, unmodified
#      functions) headless on both bundled datasets (land dataset-02, underwater
#      dataset-06) and compares it with the authors' recorded C++ filter output
#      (fusion.txt) and with the vision-only pose.
#   2. A small C++ harness (docker/refraction_replay.cpp) links the upstream
#      C++/src/vision.cpp + filter.cpp and replays the recorded underwater stereo
#      corner observations (corners.txt) through the upstream
#      RefractionTriangulation() (refraction-corrected) and, as baselines, the same
#      function with all refractive indices = 1 and NormalTriangulation(), followed
#      by ComputeMarkerPose(); it reports marker geometry and pose differences.
#   It ends with "[demo] RESULT: PASS|FAIL".
#
# The live C++ program (C++/src/main.cpp) needs the INDEMIND stereo-IMU module
# (closed-source IMSEE-SDK + camera hardware); it is only compile/link-checked here.
FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git unzip wget ca-certificates pkg-config \
        libgtk2.0-dev libjpeg-dev libpng-dev libavcodec-dev libavformat-dev libswscale-dev libeigen3-dev libgoogle-glog-dev libyaml-cpp-dev \
        libglew-dev libgl1-mesa-dev xvfb xauth \
        octave default-jre-headless \
    && rm -rf /var/lib/apt/lists/*

# OpenCV 3.4.3 (the version the authors used and that libindemind.so links against)
RUN cd /tmp && wget -q https://github.com/opencv/opencv/archive/3.4.3.tar.gz -O opencv.tgz \
    && tar xzf opencv.tgz && cd opencv-3.4.3 && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local \
         -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DOCS=OFF \
         -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_java=OFF \
         -DWITH_CUDA=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_GTK=ON \
    && make -j"$(nproc)" && make install && ldconfig && rm -rf /tmp/opencv*

# ArUco 3.1.12 (needs dcf/dcfmarkertracker.h) + re-created trackFBUSEKF() (see docker/patch_aruco.sh)
COPY docker/patch_aruco.sh /tmp/patch_aruco.sh
RUN cd /tmp && wget -q -O aruco.zip "https://sourceforge.net/projects/aruco/files/3.1.12/aruco-3.1.12.zip/download" \
    && unzip -q aruco.zip && cd aruco-3.1.12 && bash /tmp/patch_aruco.sh \
    && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_UTILS=OFF -DBUILD_TESTS=OFF \
    && make -j"$(nproc)" && make install && ldconfig && rm -rf /tmp/aruco*

# Pangolin v0.6 (has WindowInterface::RemoveCurrent used by visualizer.hpp) (only needed to compile-check the upstream main program)
RUN cd /tmp && git clone --depth 1 -b v0.6 https://github.com/stevenlovegrove/Pangolin.git \
    && cd Pangolin && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_TOOLS=OFF \
    && make -j"$(nproc)" && make install && ldconfig && rm -rf /tmp/Pangolin

COPY . /opt/FBUS-EKF
WORKDIR /opt/FBUS-EKF

# Compile-check the upstream CMake project (main needs libindemind.so, which was
# built against OpenCV 3.4 + libMNN; allow unresolved symbols inside it).
RUN bash docker/build_upstream.sh

# Build the replay harness against the upstream vision/filter sources.
# -O0 like upstream (CMake uses only -g): the YAML::convert<Eigen> decode() functions in
# yaml_eigen_converter.hpp lack "return true", which breaks at -O2 (bad conversion).
RUN g++ -std=c++11 -O0 -g -I C++/include -I /usr/include/eigen3 -I /usr/local/include/aruco \
        docker/refraction_replay.cpp C++/src/vision.cpp C++/src/filter.cpp C++/src/GlogHelper.cpp \
        -o /usr/local/bin/refraction_replay \
        -L/usr/local/lib -lopencv_core -lopencv_imgproc -lopencv_highgui -lopencv_videoio -lopencv_imgcodecs -lopencv_calib3d -lopencv_features2d -L/usr/local/lib -laruco -lyaml-cpp -lglog -lpthread

CMD ["bash", "/opt/FBUS-EKF/docker/run_demo.sh"]
