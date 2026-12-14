#ifndef STATIC_LANDMARK_H
#define STATIC_LANDMARK_H

// Static landmark map for buoys: one 2D Kalman filter per buoy, with no
// velocity, and a Mahalanobis gate to decide which buoy a detection belongs to.
//
// Each detection is a world-frame point z with covariance R. R comes from the
// detection in the boat frame: the error along the ray (range) and across it
// (bearing) grow with distance, so far detections have a long, thin ellipse.
// A landmark stores its mean x and covariance P. A detection joins a landmark
// when d^2 = (z - x)^T (P + R)^-1 (z - x) is below the gate.
//
// The detection errors are correlated in time: the INS position drifts, and
// the range error changes slowly as the boat approaches. A filter that treats
// each frame as independent averages too long, falls behind, and then rejects
// good detections as new buoys. So the process noise is high (the filter
// follows a few frames) and P is capped (a buoy out of view does not get a
// gate wide enough to swallow its neighbor). Values tuned on two Gazebo laps
// of vision_course.sdf (real and harsh), see SIM_VISION.md.

#include <cmath>
#include <cstddef>
#include <deque>
#include <vector>
#include <eigen3/Eigen/Dense>

namespace static_landmark {

struct NoiseModel {
  double sigma_floor = 0.3;         // m, pose and LiDAR error at zero range
  double sigma_range_per_m = 0.02;  // m of range error per m of range
  double sigma_bearing = 0.015;     // rad (0.86 deg), camera bearing plus heading error
  double process_noise = 1.0;       // m^2/s added to P, so the map follows pose drift
  double max_variance = 0.16;       // m^2 per axis (sigma 0.4 m), cap on P
  double gate_chi2 = 9.21;          // chi-square, 2 dof, 99 %
};

struct Landmark {
  Eigen::Vector2d x = Eigen::Vector2d::Zero();
  Eigen::Matrix2d P = Eigen::Matrix2d::Identity();
};

// Covariance of a detection in the world frame. (local_x, local_y) is the
// detection in the boat frame, theta the boat heading used by local_to_global.
inline Eigen::Matrix2d measurement_cov(double local_x, double local_y, double theta,
                                       const NoiseModel &n) {
  const double r = std::hypot(local_x, local_y);
  const double s_along = n.sigma_floor + n.sigma_range_per_m * r;
  const double s_cross = std::hypot(n.sigma_floor, n.sigma_bearing * r);

  // Ray direction in the boat frame, then rotated to the world frame.
  const double bearing = r > 1e-6 ? std::atan2(local_y, local_x) : 0.0;
  const double a = theta + bearing;
  Eigen::Matrix2d rot;
  rot << std::cos(a), -std::sin(a),
         std::sin(a),  std::cos(a);
  Eigen::Matrix2d d = Eigen::Matrix2d::Zero();
  d(0, 0) = s_along * s_along;
  d(1, 1) = s_cross * s_cross;
  return rot * d * rot.transpose();
}

inline double mahalanobis2(const Landmark &lm, const Eigen::Vector2d &z,
                           const Eigen::Matrix2d &R) {
  const Eigen::Vector2d y = z - lm.x;
  const Eigen::Matrix2d S = lm.P + R;
  return y.dot(S.ldlt().solve(y));
}

// Grow the uncertainty for the time since the last update.
inline void predict(Landmark &lm, double dt, const NoiseModel &n) {
  if (dt <= 0.0) return;
  lm.P += n.process_noise * dt * Eigen::Matrix2d::Identity();
  if (n.max_variance > 0.0) {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(lm.P);
    const Eigen::Vector2d w = es.eigenvalues().cwiseMin(n.max_variance);
    lm.P = es.eigenvectors() * w.asDiagonal() * es.eigenvectors().transpose();
  }
}

inline void update(Landmark &lm, const Eigen::Vector2d &z, const Eigen::Matrix2d &R) {
  const Eigen::Matrix2d S = lm.P + R;
  const Eigen::Matrix2d K = lm.P * S.inverse();
  lm.x += K * (z - lm.x);
  lm.P = (Eigen::Matrix2d::Identity() - K) * lm.P;
  lm.P = 0.5 * (lm.P + lm.P.transpose());  // keep it symmetric
}

// Apply the detections of one frame. Each detection goes to the nearest
// landmark (smallest d^2) inside the gate, using the landmarks as they were at
// the start of the frame. Several detections can update one landmark, because
// one buoy often gives two detections in one frame. A detection with no match
// is checked against the landmarks created earlier in this frame, and else
// becomes a new landmark at the end of `lms`.
// Returns, for each detection, the index of the landmark it went to.
inline std::vector<std::size_t> apply_frame(std::vector<Landmark> &lms,
                                            const std::vector<Eigen::Vector2d> &zs,
                                            const std::vector<Eigen::Matrix2d> &Rs,
                                            double gate_chi2) {
  const std::size_t n_old = lms.size();
  auto nearest = [&](std::size_t from, std::size_t to, std::size_t i) -> long {
    long best = -1;
    double best_d2 = gate_chi2;
    for (std::size_t j = from; j < to; ++j) {
      const double d2 = mahalanobis2(lms[j], zs[i], Rs[i]);
      if (d2 < best_d2) { best_d2 = d2; best = static_cast<long>(j); }
    }
    return best;
  };

  std::vector<long> match(zs.size());
  for (std::size_t i = 0; i < zs.size(); ++i) match[i] = nearest(0, n_old, i);

  std::vector<std::size_t> out(zs.size());
  for (std::size_t i = 0; i < zs.size(); ++i) {
    long j = match[i];
    if (j < 0) j = nearest(n_old, lms.size(), i);
    if (j < 0) {
      lms.push_back({zs[i], Rs[i]});
      out[i] = lms.size() - 1;
    } else {
      update(lms[static_cast<std::size_t>(j)], zs[i], Rs[i]);
      out[i] = static_cast<std::size_t>(j);
    }
  }
  return out;
}

// Confirmation rule (SORT "min hits"): an obstacle is published only after
// `min_hits` detections within `window` seconds. Most detector false positives
// last one frame, so they never get published. Push the time of each
// detection; returns true once the rule is met.
inline bool confirm_hit(std::deque<double> &hits, double t, std::size_t min_hits,
                        double window) {
  hits.push_back(t);
  while (!hits.empty() && t - hits.front() > window) hits.pop_front();
  return hits.size() >= min_hits;
}

}  // namespace static_landmark

#endif  // STATIC_LANDMARK_H
