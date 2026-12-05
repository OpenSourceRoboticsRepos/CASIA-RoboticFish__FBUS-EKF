#!/bin/bash
# FBUS-EKF's vision.cpp calls aruco::DFCMarkerTracker::trackFBUSEKF(img, thresh, redetect),
# a method the authors added to their private copy of ArUco 3.1.x (not released).
# Re-create it as a thin inline wrapper around the stock track(): when 'redetect' is
# set, drop all DCF trackers so that the next call runs a full ArUco detection.
# Run inside the extracted aruco-3.1.12 source tree.
set -e
H=src/dcf/dcfmarkertracker.h
grep -q trackFBUSEKF $H && exit 0
sed -i 's#^    std::vector<Dictionary> getDictionaries();#    std::map<int, cv::Ptr<TrackerImpl>> trackFBUSEKF(const cv::Mat\& input, float thresh_confidence, bool redetect)\n    { if (redetect) { mapMultiTracker.clear(); frame = 0; } return track(input, thresh_confidence); }\n&#' $H
grep -n trackFBUSEKF $H
