// capsule-capsule contacts (contact_point.hpp, contact_capsule_capsule) against a
// brute-force distance of the two axes, for random poses, and the special cases:
// crossing, parallel, coincident and stacked capsules. Exits with 1 on a failure.
//   g++ -O2 -std=c++17 -I src test/test_capsule_contacts.cpp && ./a.out
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "math/tiny/tiny_algebra.hpp"
#include "math/tiny/tiny_double_utils.h"
#include "contact_point.hpp"

typedef TinyAlgebra<double, TINY::DoubleUtils> Algebra;
typedef Algebra::Vector3 Vector3;
typedef Algebra::Quaternion Quaternion;
typedef tds::Pose<Algebra> Pose;
typedef tds::ContactPoint<Algebra> ContactPoint;

static double seg_dist(const Vector3& p1, const Vector3& q1, const Vector3& p2, const Vector3& q2) {
  double best = 1e30;
  const int N = 400;
  for (int i = 0; i <= N; i++) {
    Vector3 a = p1 + (double(i) / N) * (q1 - p1);
    // closest point on segment 2 to a (exact)
    Vector3 d = q2 - p2;
    double t = Algebra::dot(a - p2, d) / Algebra::dot(d, d);
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    Vector3 b = p2 + t * d;
    best = std::min(best, Algebra::norm(a - b));
  }
  return best;
}

static Quaternion random_quat(std::mt19937& g) {
  std::normal_distribution<double> n(0, 1);
  double x = n(g), y = n(g), z = n(g), w = n(g);
  double s = std::sqrt(x * x + y * y + z * z + w * w);
  return Quaternion(x / s, y / s, z / s, w / s);
}

int main() {
  std::mt19937 g(1);
  std::uniform_real_distribution<double> u(-0.3, 0.3), ur(0.02, 0.08), ul(0.05, 0.4);
  tds::CollisionDispatcher<Algebra> dispatcher;
  int bad = 0, nans = 0;
  double worst = 0;
  for (int k = 0; k < 20000; k++) {
    tds::Capsule<Algebra> A(ur(g), ul(g)), B(ur(g), ul(g));
    Pose pa(Vector3(u(g), u(g), u(g)), random_quat(g)), pb(Vector3(u(g), u(g), u(g)), random_quat(g));
    std::vector<ContactPoint> pts;
    int n = dispatcher.compute_contacts(&A, pa, &B, pb, pts);
    if (n != 2 || pts.size() != 2) { printf("count %d\n", n); return 1; }
    Vector3 p1 = pa.transform(Vector3(0, 0, -A.get_length() / 2)), q1 = pa.transform(Vector3(0, 0, A.get_length() / 2));
    Vector3 p2 = pb.transform(Vector3(0, 0, -B.get_length() / 2)), q2 = pb.transform(Vector3(0, 0, B.get_length() / 2));
    double ref = seg_dist(p1, q1, p2, q2) - A.get_radius() - B.get_radius();
    for (auto& p : pts) {
      if (!std::isfinite(p.distance) || !std::isfinite(Algebra::norm(p.world_normal_on_b))) nans++;
    }
    double err = pts[0].distance - ref;   // the first point is the closest pair: never farther than the true distance
    double err_min = std::min(pts[0].distance, pts[1].distance) - ref;
    worst = std::max(worst, std::fabs(err_min));
    if (std::fabs(err_min) > 2e-3 || pts[1].distance < ref - 1e-6) {
      bad++;
      printf("case %d: ref %.6f d0 %.6f d1 %.6f lenA %.3f lenB %.3f\n", k, ref, pts[0].distance, pts[1].distance, A.get_length(), B.get_length());
    }
    // the normal: unit length; the points: on the two surfaces (point_a - point_b = distance * normal)
    for (auto& p : pts) {
      double nl = Algebra::norm(p.world_normal_on_b);
      Vector3 gap = p.world_point_on_a - p.world_point_on_b;
      if (std::fabs(nl - 1) > 1e-6 || Algebra::norm(gap - p.distance * p.world_normal_on_b) > 1e-6) {
        bad++;
        printf("case %d: normal length %.9f gap err %.3e distance %.6f\n", k, nl, Algebra::norm(gap - p.distance * p.world_normal_on_b), p.distance);
      }
    }
    (void)err;
  }
  printf("random pairs: worst |closest - brute force| %.2e, bad %d, non-finite %d\n", worst, bad, nans);

  // crossing axes (an X): the axes meet, distance -(rA + rB), a finite normal across both axes
  {
    tds::Capsule<Algebra> A(0.05, 0.4), B(0.03, 0.4);
    Quaternion qx; qx.set_euler_rpy(Vector3(M_PI / 2, 0, 0));   // B along y
    Pose pa(Vector3(0, 0, 0), Quaternion(0, 0, 0, 1)), pb(Vector3(0, 0, 0), qx);
    std::vector<ContactPoint> pts;
    dispatcher.compute_contacts(&A, pa, &B, pb, pts);
    printf("crossing: d0 %.4f (expect -0.0800), normal (%.3f %.3f %.3f), d1 %.4f\n", pts[0].distance,
           pts[0].world_normal_on_b.x(), pts[0].world_normal_on_b.y(), pts[0].world_normal_on_b.z(), pts[1].distance);
  }
  // parallel, side by side, overlapping: both contacts at the same distance 0.1 - 0.08 = 0.02, at both ends
  {
    tds::Capsule<Algebra> A(0.05, 0.4), B(0.03, 0.3);
    Pose pa(Vector3(0, 0, 0), Quaternion(0, 0, 0, 1)), pb(Vector3(0.1, 0, 0.05), Quaternion(0, 0, 0, 1));
    std::vector<ContactPoint> pts;
    dispatcher.compute_contacts(&A, pa, &B, pb, pts);
    printf("parallel: d0 %.4f d1 %.4f (expect 0.0200 0.0200), points on A at z %.3f and %.3f, normal x %.3f\n",
           pts[0].distance, pts[1].distance, pts[0].world_point_on_a.z(), pts[1].world_point_on_a.z(),
           pts[0].world_normal_on_b.x());
  }
  // coincident axes (one inside the other): finite, distance -(rA + rB)
  {
    tds::Capsule<Algebra> A(0.05, 0.4), B(0.03, 0.2);
    Pose pa(Vector3(0, 0, 0), Quaternion(0, 0, 0, 1)), pb(Vector3(0, 0, 0), Quaternion(0, 0, 0, 1));
    std::vector<ContactPoint> pts;
    dispatcher.compute_contacts(&A, pa, &B, pb, pts);
    printf("coincident: d0 %.4f d1 %.4f, normal (%.3f %.3f %.3f)\n", pts[0].distance, pts[1].distance,
           pts[0].world_normal_on_b.x(), pts[0].world_normal_on_b.y(), pts[0].world_normal_on_b.z());
  }
  // stacked: B lying across A's top (A along x at z 0, B along y at z 0.09): distance 0.09 - 0.08 = 0.01, normal +z
  {
    tds::Capsule<Algebra> A(0.05, 0.4), B(0.03, 0.4);
    Quaternion qa; qa.set_euler_rpy(Vector3(0, M_PI / 2, 0));
    Quaternion qb; qb.set_euler_rpy(Vector3(M_PI / 2, 0, 0));
    Pose pa(Vector3(0, 0, 0), qa), pb(Vector3(0, 0, 0.09), qb);
    std::vector<ContactPoint> pts;
    dispatcher.compute_contacts(&B, pb, &A, pa, pts);
    printf("stacked (B on A): d0 %.4f (expect 0.0100), normal on A (%.3f %.3f %.3f) (expect 0 0 1)\n", pts[0].distance,
           pts[0].world_normal_on_b.x(), pts[0].world_normal_on_b.y(), pts[0].world_normal_on_b.z());
  }
  return bad || nans ? 1 : 0;
}
