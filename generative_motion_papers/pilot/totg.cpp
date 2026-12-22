// time MoveIt's TOTG exactly as totg_service_node.cpp calls it
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <cmath>
using namespace trajectory_processing;
int main(int c, char** v) {
  std::ifstream f(v[1]); double vm = atof(v[2]), am = atof(v[3]), tol = atof(v[4]); int n; std::vector<double> ms, dur; int fail = 0;
  while (f >> n) {
    std::vector<Eigen::VectorXd> w;
    for (int i = 0; i < n; ++i) { Eigen::VectorXd q(6); for (int j = 0; j < 6; ++j) f >> q[j]; if (w.empty() || (q - w.back()).norm() > 1e-6) w.push_back(q); }
    auto t0 = std::chrono::steady_clock::now();
    auto p = Path::create(w, tol); if (!p) { ++fail; continue; }
    auto t = Trajectory::create(*p, Eigen::VectorXd::Constant(6, vm), Eigen::VectorXd::Constant(6, am), 0.001); if (!t) { ++fail; continue; }
    double d = t->getDuration(), s = 0; for (double x = 0; x < d; x += 0.01) s += t->getPosition(x)[0] + t->getVelocity(x)[0];
    volatile double sink = s; (void)sink;
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()); dur.push_back(d);
  }
  if (ms.empty()) { std::cout << "all failed\n"; return 1; }
  std::sort(ms.begin(), ms.end()); std::sort(dur.begin(), dur.end());
  std::cout << "paths " << ms.size() << " failed " << fail << " | TOTG+resample ms median " << ms[ms.size()/2] << " p95 " << ms[size_t(ms.size()*0.95)] << " max " << ms.back() << " | motion duration s median " << dur[dur.size()/2] << "\n";
}
