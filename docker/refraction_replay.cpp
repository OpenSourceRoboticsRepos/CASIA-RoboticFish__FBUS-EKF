// Replay of recorded underwater stereo marker-corner observations through the
// UPSTREAM FBUS-EKF vision code (C++/src/vision.cpp), with and without the
// refraction correction.
//
//   refraction_replay <corners.txt> <image.txt> <camerainfo.yml> <paramconfig.yml> [outdir]
// If outdir is given, writes outdir/image_<mode>.txt (same format as image.txt) so the
// EKF can be re-run on marker poses computed with / without refraction correction.
//
// corners.txt (underwater dataset) rows:  t id  xL0 yL0 .. xL3 yL3  xR0 yR0 .. xR3 yR3
// (undistorted normalized image coordinates, written by the upstream code under
// OPEN_DATA_RECORDING). image.txt rows: t id px py pz qw qx qy qz (marker pose in
// the left camera, as computed online by the authors).
//
// Modes:
//   refract : VISION::RefractionTriangulation() with the paramconfig.yml indices
//             (air 1.00 / glass 1.49 / water 1.32, flat port)            -> paper method
//   pinhole : VISION::RefractionTriangulation() with all indices = 1.00
//             (straight rays, i.e. no refraction correction)
//   normal  : VISION::NormalTriangulation() (the in-air DLT triangulation the
//             code uses when underwater_mode_enable = false)
// followed by VISION::ComputeMarkerPose() in every mode.

// Pull in every system header first, then expose the private members of VISION.
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <vector>
#include <map>
#include <cmath>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <queue>
#include <functional>
#include <algorithm>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <aruco/aruco.h>
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>
#include <yaml-cpp/yaml.h>
#define private public
#define protected public
#include "vision.hpp"
#undef private
#undef protected

struct Row { double t; int id; double v[16]; };
struct Pose { double t; int id; Eigen::Vector3d p; Eigen::Quaterniond q; };

struct Stats {
  std::vector<double> side, diag, dist, planar, dpos, dang;
};

static double mean(const std::vector<double>& v){ double s=0; for(double x:v) s+=x; return v.empty()?NAN:s/v.size(); }
static double stdev(const std::vector<double>& v){ double m=mean(v), s=0; for(double x:v) s+=(x-m)*(x-m); return v.size()<2?NAN:std::sqrt(s/(v.size()-1)); }
static double corr(const std::vector<double>& a, const std::vector<double>& b){
  double ma=mean(a), mb=mean(b), sab=0, saa=0, sbb=0;
  for(size_t i=0;i<a.size();i++){ sab+=(a[i]-ma)*(b[i]-mb); saa+=(a[i]-ma)*(a[i]-ma); sbb+=(b[i]-mb)*(b[i]-mb);} return sab/std::sqrt(saa*sbb);
}

int main(int argc, char** argv)
{
  if (argc < 5) { std::cerr << "usage: refraction_replay corners.txt image.txt camerainfo.yml paramconfig.yml\n"; return 2; }
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = false; FLAGS_minloglevel = 2;

  std::vector<Row> rows;
  { std::ifstream f(argv[1]); std::string line;
    while (std::getline(f, line)) { std::istringstream ss(line); Row r; ss >> r.t >> r.id; int k=0; while (k<16 && ss >> r.v[k]) k++; if (k==16) rows.push_back(r); } }
  std::map<std::pair<long,int>, Pose> ref;
  { std::ifstream f(argv[2]); Pose p; double qw,qx,qy,qz;
    while (f >> p.t >> p.id >> p.p[0] >> p.p[1] >> p.p[2] >> qw >> qx >> qy >> qz) { p.q = Eigen::Quaterniond(qw,qx,qy,qz); ref[{std::lround(p.t*1000), p.id}] = p; } }
  std::cout << "[replay] " << rows.size() << " stereo marker observations, " << ref.size() << " reference poses (image.txt)\n";

  YAML::Node cam = YAML::LoadFile(argv[3]);
  FBUSEKF::CameraInfo left(cam["Left Camera param"]), right(cam["Right Camera param"]);
  YAML::Node par = YAML::LoadFile(argv[4]);
  FBUSEKF::VisionParam vp(par["Vision Param"]);
  FBUSEKF::RefractInfo ri(par["Refraction Param"]);
  vp.makrerDectDistThres = 100.0;  // do not drop far markers in the offline replay
  std::cout << "[replay] refraction params: air " << ri.airRefRatio << " glass " << ri.glassRefRatio << " water " << ri.waterRefRatio
            << " d_air " << ri.airThickness << " d_glass " << ri.glassThickness << " n=" << ri.normalVec.transpose() << "\n";

  FBUSEKF::VISION vision(nullptr, left, right, ri, vp);
  vision.showImage_ = false;

  const char* modes[3] = {"refract", "pinhole", "normal"};
  std::map<std::string, Stats> S;
  std::map<std::string, std::vector<Eigen::Vector3d>> P;
  std::string outdir = argc > 5 ? argv[5] : "";
  for (int m = 0; m < 3; m++) {
    std::string mode = modes[m];
    FBUSEKF::RefractInfo r = ri;
    if (mode == "pinhole") { r.airRefRatio = r.glassRefRatio = r.waterRefRatio = 1.0; }
    vision.refractInfo_ = r;
    Stats& st = S[mode];
    std::ofstream out;
    if (!outdir.empty()) { out.open(outdir + "/image_" + mode + ".txt"); out << std::setprecision(9); }
    for (const Row& row : rows) {
      vision.markerObservation_.clear();
      FBUSEKF::Marker mk; mk.markerID = row.id; mk.timeStamp = row.t;
      for (int i=0;i<4;i++) { mk.cornerObservationLeft.push_back(cv::Point2f(row.v[2*i], row.v[2*i+1]));
                              mk.cornerObservationRight.push_back(cv::Point2f(row.v[8+2*i], row.v[8+2*i+1])); }
      mk.isDetectedLeft = mk.isDetectedRight = true;
      vision.markerObservation_.insert(std::make_pair(row.id, mk));
      if (mode == "normal") vision.NormalTriangulation(); else vision.RefractionTriangulation();
      vision.ComputeMarkerPose();
      const FBUSEKF::Marker& o = vision.markerObservation_.begin()->second;
      if (!o.isComputePose) continue;
      const auto& C = o.cornerPositionAtCL;
      double s = 0; for (int i=0;i<4;i++) s += (C[(i+1)%4]-C[i]).norm(); s /= 4;
      double d = 0.5*((C[2]-C[0]).norm() + (C[3]-C[1]).norm()) / std::sqrt(2.0);
      Eigen::Vector3d c = 0.25*(C[0]+C[1]+C[2]+C[3]);
      st.side.push_back(s); st.diag.push_back(d); st.dist.push_back(c.norm());
      auto it = ref.find({std::lround(row.t*1000), row.id});
      if (it != ref.end()) {
        st.dpos.push_back((o.positionAtCL - it->second.p).norm());
        st.dang.push_back(o.quaternionM2CL.angularDistance(it->second.q) * 180.0 / M_PI);
      }
      P[mode].push_back(o.positionAtCL);
      if (out.is_open()) out << row.t << " " << row.id << " " << o.positionAtCL[0] << " " << o.positionAtCL[1] << " " << o.positionAtCL[2] << " "
                             << o.quaternionM2CL.w() << " " << o.quaternionM2CL.x() << " " << o.quaternionM2CL.y() << " " << o.quaternionM2CL.z() << "\n";
    }
  }

  std::cout << std::fixed << std::setprecision(4);
  std::cout << "\n[replay] mode     n     side_mean[m] side_std[m] side_CV[%]  range_mean[m]  corr(side,range)  |p-image.txt|_mean[m]  ang_vs_image.txt[deg]\n";
  for (int m = 0; m < 3; m++) {
    Stats& st = S[modes[m]];
    std::cout << "[replay] " << std::setw(8) << std::left << modes[m] << std::right << std::setw(5) << st.side.size()
              << std::setw(14) << mean(st.side) << std::setw(12) << stdev(st.side) << std::setw(11) << 100*stdev(st.side)/mean(st.side)
              << std::setw(14) << mean(st.dist) << std::setw(16) << corr(st.side, st.dist)
              << std::setw(20) << mean(st.dpos) << std::setw(20) << mean(st.dang) << "\n";
  }
  // range ratio refract/pinhole
  std::vector<double> ratio;
  for (size_t i=0;i<std::min(P["refract"].size(), P["pinhole"].size());i++) ratio.push_back(P["refract"][i].norm()/P["pinhole"][i].norm());
  std::cout << "[replay] marker-origin range ratio refract/pinhole: mean " << mean(ratio) << " (water index 1.32 -> expect ~1.3)\n";
  std::cout << "[replay] apparent-size ratio pinhole/refract: " << mean(S["pinhole"].side)/mean(S["refract"].side) << "\n";
  bool ok = S["refract"].side.size() > 0.9*rows.size() && mean(S["refract"].dpos) < 0.01;
  std::cout << "[replay] refract-mode poses reproduce the authors' online image.txt: " << (ok ? "yes" : "no") << "\n";
  return ok ? 0 : 1;
}
