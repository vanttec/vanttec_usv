#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include "../src/static_landmark.h"

using namespace static_landmark;
using Eigen::Matrix2d;
using Eigen::Vector2d;

// Boat at the origin, heading 0: boat frame equals world frame.
static Matrix2d R_at(const Vector2d &z, const NoiseModel &n) {
  return measurement_cov(z.x(), z.y(), 0.0, n);
}

static std::vector<std::size_t> frame(std::vector<Landmark> &lms, const std::vector<Vector2d> &zs,
                                      const NoiseModel &n) {
  std::vector<Matrix2d> Rs;
  for (const auto &z : zs) Rs.push_back(R_at(z, n));
  return apply_frame(lms, zs, Rs, n.gate_chi2);
}

int main() {
  const NoiseModel n;

  // 1. Noisy readings of one buoy: the estimate is steadier than one reading.
  {
    std::mt19937 rng(1);
    std::normal_distribution<double> noise(0.0, 0.4);
    const Vector2d truth(10.0, 0.0);
    std::vector<Landmark> lms;
    double se_est = 0.0, se_raw = 0.0;
    const int N = 400;
    for (int k = 0; k < N; ++k) {
      const Vector2d z = truth + Vector2d(noise(rng), noise(rng));
      for (auto &lm : lms) predict(lm, 0.1, n);
      frame(lms, {z}, n);
      se_est += (lms[0].x - truth).squaredNorm();
      se_raw += (z - truth).squaredNorm();
    }
    const double rms_est = std::sqrt(se_est / N), rms_raw = std::sqrt(se_raw / N);
    std::printf("averaging: rms estimate %.3f m, rms reading %.3f m, landmarks %zu\n",
                rms_est, rms_raw, lms.size());
    assert(lms.size() == 1);
    assert(rms_est < 0.8 * rms_raw);
  }

  // 2. Two buoys of a gate (1.8 m apart) seen in the same frame stay two landmarks.
  {
    const Vector2d a(10.0, -0.9), b(10.0, 0.9);
    std::vector<Landmark> lms;
    auto m = frame(lms, {a, b}, n);
    assert(lms.size() == 2 && m[0] == 0 && m[1] == 1);
    // Next frame, both shifted 0.2 m: each one goes to its own landmark.
    m = frame(lms, {a + Vector2d(0.2, 0.2), b + Vector2d(-0.2, -0.2)}, n);
    assert(lms.size() == 2 && m[0] == 0 && m[1] == 1);
  }

  // 3. Nearest landmark wins, not the first one inside the gate.
  {
    std::vector<Landmark> lms{{Vector2d(10.0, 0.0), R_at(Vector2d(10.0, 0.0), n)},
                              {Vector2d(10.0, 0.8), R_at(Vector2d(10.0, 0.8), n)}};
    auto m = frame(lms, {Vector2d(10.0, 0.7)}, n);
    assert(lms.size() == 2 && m[0] == 1);
  }

  // 4. The gate is long along the ray and narrow across it. At 30 m a 2 m
  //    range error still joins. At 15 m the other buoy of a 1.8 m gate does not.
  {
    const Vector2d far(30.0, 0.0);
    Landmark lf{far, R_at(far, n)};
    const Vector2d along = far + Vector2d(2.0, 0.0);
    const double d_along = mahalanobis2(lf, along, R_at(along, n));
    const Vector2d mid(15.0, 0.0);
    Landmark lm{mid, R_at(mid, n)};
    const Vector2d other_buoy = mid + Vector2d(0.0, 1.8);
    const double d_across = mahalanobis2(lm, other_buoy, R_at(other_buoy, n));
    std::printf("d2 2 m along at 30 m %.2f, 1.8 m across at 15 m %.2f, gate %.2f\n",
                d_along, d_across, n.gate_chi2);
    assert(d_along < n.gate_chi2);
    assert(d_across > n.gate_chi2);
  }

  // 5. After many updates the gate does not shrink to nothing: a 0.5 m
  //    reading still joins, so a well-known buoy does not get duplicated.
  {
    const Vector2d c(8.0, 2.0);
    std::vector<Landmark> lms;
    for (int k = 0; k < 1000; ++k) {
      for (auto &lm : lms) predict(lm, 0.05, n);
      frame(lms, {c}, n);
    }
    frame(lms, {c + Vector2d(0.35, 0.35)}, n);
    assert(lms.size() == 1);
  }

  // 6. A buoy out of view gets a wider gate, but never wider than the cap.
  {
    const Vector2d c(8.0, 0.0);
    Landmark lm{c, 0.01 * Matrix2d::Identity()};
    predict(lm, 30.0, n);
    Eigen::SelfAdjointEigenSolver<Matrix2d> es(lm.P);
    assert(es.eigenvalues().minCoeff() > 0.01);
    assert(es.eigenvalues().maxCoeff() <= n.max_variance + 1e-9);
  }

  // 7. One buoy with two detections in the same frame gives one new landmark.
  {
    std::vector<Landmark> lms;
    auto m = frame(lms, {Vector2d(12.0, 1.0), Vector2d(12.2, 1.1)}, n);
    assert(lms.size() == 1 && m[0] == 0 && m[1] == 0);
  }

  // 8. Confirmation: 2 hits within 0.5 s confirm, 2 hits 0.6 s apart do not.
  {
    std::deque<double> h;
    assert(!confirm_hit(h, 10.0, 2, 0.5));
    assert(confirm_hit(h, 10.3, 2, 0.5));
    std::deque<double> g;
    assert(!confirm_hit(g, 10.0, 2, 0.5));
    assert(!confirm_hit(g, 10.6, 2, 0.5));
    assert(confirm_hit(g, 10.9, 2, 0.5));
    std::deque<double> one;
    assert(confirm_hit(one, 5.0, 1, 0.5));  // min_hits 1 turns the rule off
  }

  std::puts("test_static_landmark OK");
  return 0;
}
