#pragma once

#include <cassert>

#include "geometry.hpp"
#include "math/conditionals.hpp"
#undef max
#undef min

namespace tds {
template <typename Algebra>
struct ContactPoint {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;

  Vector3 world_normal_on_b;
  Vector3 world_point_on_a;
  Vector3 world_point_on_b;
  Scalar distance;
  Scalar normal_force;
  Scalar lateral_friction_force_1;
  Scalar lateral_friction_force_2;
  Vector3 fr_direction_1;
  Vector3 fr_direction_2;

  template <typename AlgebraTo = Algebra>
  ContactPoint<AlgebraTo> clone() const {
    typedef Conversion<Algebra, AlgebraTo> C;
    ContactPoint<AlgebraTo> conv;
    conv.world_normal_on_b = C::convert(world_normal_on_b);
    conv.world_point_on_a = C::convert(world_point_on_a);
    conv.world_point_on_b = C::convert(world_point_on_b);
    conv.distance = C::convert(distance);
    conv.normal_force = C::convert(normal_force);
    conv.lateral_friction_1 = C::convert(lateral_friction_force_1);
    conv.lateral_friction_2 = C::convert(lateral_friction_force_2);
    conv.fr_direction_1 = C::convert(fr_direction_1);
    conv.fr_direction_2 = C::convert(fr_direction_2);
    return conv;
  }
};

template <typename Algebra>
int contact_sphere_sphere(const tds::Geometry<Algebra>* geomA,
                          const tds::Pose<Algebra>& poseA,
                          const tds::Geometry<Algebra>* geomB,
                          const tds::Pose<Algebra>& poseB,
                          std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  Scalar CONTACT_EPSILON = Algebra::fraction(1, 100000);

  typedef tds::Sphere<Algebra> Sphere;
  typedef tds::ContactPoint<Algebra> ContactPoint;
  assert(geomA->get_type() == TINY_SPHERE_TYPE);
  assert(geomB->get_type() == TINY_SPHERE_TYPE);
  const Sphere* sphereA = (const Sphere*)geomA;
  const Sphere* sphereB = (const Sphere*)geomB;

  Vector3 diff = poseA.position_ - poseB.position_;
  Scalar length = Algebra::norm(diff);
  Scalar distance = length - (sphereA->get_radius() + sphereB->get_radius());
  Vector3 normal_on_b;
  normal_on_b = Algebra::unit3_x();
  if constexpr (is_cppad_scalar<Scalar>::value) {
    // always return contact point so that we can trace it
    Vector3 normal_on_b = Algebra::normalize(diff);
    Vector3 point_a_world =
        poseA.position_ - sphereA->get_radius() * normal_on_b;
    Vector3 point_b_world = point_a_world - distance * normal_on_b;
    ContactPoint pt;
    pt.world_normal_on_b = normal_on_b;
    pt.world_point_on_a = point_a_world;
    pt.world_point_on_b = point_b_world;
    pt.distance = distance;
    contactsOut.push_back(pt);
    return 1;
  } else {
    if (Algebra::greater_than(length, CONTACT_EPSILON)) {
      Vector3 normal_on_b = Algebra::one() / length * diff;
      Vector3 point_a_world =
          poseA.position_ - sphereA->get_radius() * normal_on_b;
      Vector3 point_b_world = point_a_world - distance * normal_on_b;
      ContactPoint pt;
      pt.world_normal_on_b = normal_on_b;
      pt.world_point_on_a = point_a_world;
      pt.world_point_on_b = point_b_world;
      pt.distance = distance;
      contactsOut.push_back(pt);
      return 1;
    }
    return 0;
  }
}

template <typename Algebra>
int contact_plane_sphere(const tds::Geometry<Algebra>* geomA,
                         const tds::Pose<Algebra>& poseA,
                         const tds::Geometry<Algebra>* geomB,
                         const tds::Pose<Algebra>& poseB,
                         std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  typedef tds::Sphere<Algebra> Sphere;
  typedef tds::Plane<Algebra> Plane;
  typedef tds::ContactPoint<Algebra> ContactPoint;
  assert(geomA->get_type() == TINY_PLANE_TYPE);
  assert(geomB->get_type() == TINY_SPHERE_TYPE);
  const Plane* planeA = (const Plane*)geomA;
  const Sphere* sphereB = (const Sphere*)geomB;

  Scalar t = -(Algebra::dot(poseB.position_, -planeA->get_normal()) +
               planeA->get_constant());
  Vector3 pointAWorld = poseB.position_ + t * -planeA->get_normal();
  Scalar distance = t - sphereB->get_radius();
  Vector3 pointBWorld =
      poseB.position_ - sphereB->get_radius() * planeA->get_normal();
  ContactPoint pt;
  pt.world_normal_on_b = -planeA->get_normal();
  pt.world_point_on_a = pointAWorld;
  pt.world_point_on_b = pointBWorld;
  pt.distance = distance;
  contactsOut.push_back(pt);
  return 1;
}

template <typename Algebra>
int contact_plane_capsule(const tds::Geometry<Algebra>* geomA,
                          const tds::Pose<Algebra>& poseA,
                          const tds::Geometry<Algebra>* geomB,
                          const tds::Pose<Algebra>& poseB,
                          std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  typedef tds::Pose<Algebra> Pose;
  typedef tds::Plane<Algebra> Plane;
  typedef tds::Capsule<Algebra> Capsule;
  typedef tds::ContactPoint<Algebra> ContactPoint;
  typedef tds::Sphere<Algebra> Sphere;
  assert(geomA->get_type() == TINY_PLANE_TYPE);
  assert(geomB->get_type() == TINY_CAPSULE_TYPE);
  const Capsule* capsule = (const Capsule*)geomB;

  // create twice a plane-sphere contact
  Sphere sphere(capsule->get_radius());
  // shift the sphere to each end-point
  Pose offset;
  Algebra::set_identity(offset.orientation_);
  offset.position_ = Vector3(Algebra::zero(), Algebra::zero(),
                             Algebra::fraction(1, 2) * capsule->get_length());
  Pose poseEndSphere = poseB * offset;
  contact_plane_sphere<Algebra>(geomA, poseA, &sphere, poseEndSphere,
                                contactsOut);
  offset.position_ = Vector3(Algebra::zero(), Algebra::zero(),
                             Algebra::fraction(-1, 2) * capsule->get_length());
  poseEndSphere = poseB * offset;
  contact_plane_sphere<Algebra>(geomA, poseA, &sphere, poseEndSphere,
                                contactsOut);

  return 2;
}

template <typename Algebra>
int contact_plane_box(const tds::Geometry<Algebra>* geomA,
                      const tds::Pose<Algebra>& poseA,
                      const tds::Geometry<Algebra>* geomB,
                      const tds::Pose<Algebra>& poseB,
                      std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  typedef tds::Pose<Algebra> Pose;
  typedef tds::Plane<Algebra> Plane;
  typedef tds::Box<Algebra> Box;
  typedef tds::ContactPoint<Algebra> ContactPoint;
  typedef tds::Sphere<Algebra> Sphere;
  assert(geomA->get_type() == TINY_PLANE_TYPE);
  assert(geomB->get_type() == TINY_BOX_TYPE);
  const Box* box = (const Box*)geomB;

  // enforce some minimum radius for the spheres at the corner points
  const Scalar collision_radius =
      Algebra::max(Algebra::from_double(1e-2), box->get_radius());

  // create twice a plane-sphere contact
  Sphere sphere(collision_radius);
  // shift the sphere to each end-point
  Pose offset;
  Algebra::set_identity(offset.orientation_);
  // compute contact_plane_sphere for each corner
  for (const Vector3& corner : box->get_corner_points(collision_radius)) {
    offset.position_ = corner;
    Pose poseEndSphere = poseB * offset;
    contact_plane_sphere<Algebra>(geomA, poseA, &sphere, poseEndSphere,
                                  contactsOut);
  }

  return 8;
}


template <typename Algebra>
struct DistNorm {
    using Scalar = typename Algebra::Scalar;
    using Vector3 = typename Algebra::Vector3;
    Scalar distance;
    Vector3 normal;
    Vector3 closestPoint;
};

template <typename Algebra>
DistNorm<Algebra> get_sphere_distance(const typename Algebra::Vector3& closestPoint, const typename Algebra::Vector3& n) {
    DistNorm<Algebra> dn;
    dn.distance = Algebra::sqrt(Algebra::dot(n,n));
    dn.normal = n * (Algebra::one()/dn.distance);
    dn.closestPoint = closestPoint;
    return dn;
}

template <typename Algebra>
DistNorm<Algebra> get_sphere_penetration(
    const typename Algebra::Vector3& boxHalfExtent, 
    const typename Algebra::Vector3& sphereRelPos, 
    const typename Algebra::Vector3& closestPoint, 
    const typename Algebra::Vector3& normal) {
    DistNorm<Algebra> dn;
    using Scalar = typename Algebra::Scalar;
    using Vector3 = typename Algebra::Vector3;

	//project the center of the sphere on the closest face of the box
	Scalar faceDist = boxHalfExtent.x() - sphereRelPos.x();
	Scalar minDist = faceDist;
	dn.closestPoint.x() = boxHalfExtent.x();
	dn.normal = Vector3(Scalar(1.0f), Scalar(0.0f), Scalar(0.0f));

	faceDist = boxHalfExtent.x() + sphereRelPos.x();
    
    //branchless version
    dn.distance = where_lt(faceDist , minDist, -faceDist, dn.distance);
    dn.closestPoint.x() = where_lt(faceDist , minDist, sphereRelPos.x(), dn.closestPoint.x());
    dn.closestPoint.y() = where_lt(faceDist , minDist, sphereRelPos.y(), dn.closestPoint.y());
    dn.closestPoint.z() = where_lt(faceDist , minDist, sphereRelPos.z(), dn.closestPoint.z());
    dn.closestPoint.x() = where_lt(faceDist , minDist, -boxHalfExtent.x(), dn.closestPoint.x());
    dn.normal.x() = where_lt(faceDist , minDist, Scalar(-1.), dn.normal.x());
    dn.normal.y() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.y());
    dn.normal.z() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.z());

    //original version
#if 0
	if (faceDist < minDist)
	{
		dn.distance  = -faceDist;
		dn.closestPoint = sphereRelPos;
		dn.closestPoint.x() = (-boxHalfExtent.x());
		dn.normal = Vector3(Scalar(-1.0f), Scalar(0.0f), Scalar(0.0f));
	}
#endif
    
	faceDist = boxHalfExtent.y() - sphereRelPos.y();

    dn.distance = where_lt(faceDist , minDist, -faceDist, dn.distance);
    dn.closestPoint.x() = where_lt(faceDist , minDist, sphereRelPos.x(), dn.closestPoint.x());
    dn.closestPoint.y() = where_lt(faceDist , minDist, sphereRelPos.y(), dn.closestPoint.y());
    dn.closestPoint.z() = where_lt(faceDist , minDist, sphereRelPos.z(), dn.closestPoint.z());
    dn.closestPoint.y() = where_lt(faceDist , minDist, boxHalfExtent.y(), dn.closestPoint.y());
    dn.normal.x() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.x());
    dn.normal.y() = where_lt(faceDist , minDist, Scalar(1.), dn.normal.y());
    dn.normal.z() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.z());

#if 0
	if (faceDist < minDist)
	{
		dn.distance  = -faceDist;
		dn.closestPoint = sphereRelPos;
		dn.closestPoint.y() = (boxHalfExtent.y());
		dn.normal = Vector3(Scalar(0.0f), Scalar(1.0f), Scalar(0.0f));
	}
#endif
	faceDist = boxHalfExtent.y() + sphereRelPos.y();

    dn.distance = where_lt(faceDist , minDist, -faceDist, dn.distance);
    dn.closestPoint.x() = where_lt(faceDist , minDist, sphereRelPos.x(), dn.closestPoint.x());
    dn.closestPoint.y() = where_lt(faceDist , minDist, sphereRelPos.y(), dn.closestPoint.y());
    dn.closestPoint.z() = where_lt(faceDist , minDist, sphereRelPos.z(), dn.closestPoint.z());
    dn.closestPoint.y() = where_lt(faceDist , minDist, -boxHalfExtent.y(), dn.closestPoint.y());
    dn.normal.x() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.x());
    dn.normal.y() = where_lt(faceDist , minDist, Scalar(-1.), dn.normal.y());
    dn.normal.z() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.z());

#if 0
    if (faceDist < minDist)
	{
		dn.distance  = -faceDist;
		dn.closestPoint = sphereRelPos;
		dn.closestPoint.y() = (-boxHalfExtent.y());
		dn.normal = Vector3(Scalar(0.0f), Scalar(-1.0f), Scalar(0.0f));
	}
#endif
	faceDist = boxHalfExtent.z() - sphereRelPos.z();

    dn.distance = where_lt(faceDist , minDist, -faceDist, dn.distance);
    dn.closestPoint.x() = where_lt(faceDist , minDist, sphereRelPos.x(), dn.closestPoint.x());
    dn.closestPoint.y() = where_lt(faceDist , minDist, sphereRelPos.y(), dn.closestPoint.y());
    dn.closestPoint.z() = where_lt(faceDist , minDist, sphereRelPos.z(), dn.closestPoint.z());
    dn.closestPoint.z() = where_lt(faceDist , minDist, boxHalfExtent.z(), dn.closestPoint.z());
    dn.normal.x() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.x());
    dn.normal.y() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.y());
    dn.normal.z() = where_lt(faceDist , minDist, Scalar(1.), dn.normal.z());

#if 0
	if (faceDist < minDist)
	{
		dn.distance  = -faceDist;
		dn.closestPoint = sphereRelPos;
		dn.closestPoint.z() = (boxHalfExtent.z());
		dn.normal = Vector3(Scalar(0.0f), Scalar(0.0f), Scalar(1.0f));
	}
#endif
	faceDist = boxHalfExtent.z() + sphereRelPos.z();

    dn.distance = where_lt(faceDist , minDist, -faceDist, dn.distance);
    dn.closestPoint.x() = where_lt(faceDist , minDist, sphereRelPos.x(), dn.closestPoint.x());
    dn.closestPoint.y() = where_lt(faceDist , minDist, sphereRelPos.y(), dn.closestPoint.y());
    dn.closestPoint.z() = where_lt(faceDist , minDist, sphereRelPos.z(), dn.closestPoint.z());
    dn.closestPoint.z() = where_lt(faceDist , minDist, -boxHalfExtent.z(), dn.closestPoint.z());
    dn.normal.x() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.x());
    dn.normal.y() = where_lt(faceDist , minDist, Scalar(0.), dn.normal.y());
    dn.normal.z() = where_lt(faceDist , minDist, Scalar(-1.), dn.normal.z());

#if 0
	if (faceDist < minDist)
	{
		dn.distance = -faceDist;
		dn.closestPoint = sphereRelPos;
		dn.closestPoint.z() = (-boxHalfExtent.z());
		dn.normal = Vector3(Scalar(0.0f), Scalar(0.0f), Scalar(-1.0f));
	}
#endif

    return dn;
}

template <typename Algebra>
int contact_sphere_box(const tds::Geometry<Algebra>* geomA,
                      const tds::Pose<Algebra>& poseA,
                      const tds::Geometry<Algebra>* geomB,
                      const tds::Pose<Algebra>& poseB,
                      std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  typedef tds::Box<Algebra> Box;
  typedef tds::ContactPoint<Algebra> ContactPoint;
  typedef tds::Sphere<Algebra> Sphere;
  assert(geomA->get_type() == TINY_SPHERE_TYPE);
  assert(geomB->get_type() == TINY_BOX_TYPE);
  const Sphere* sphere = (const Sphere*)geomA;
  const Box* box = (const Box*)geomB;
  
  // transform sphere into local box space
  // (not Pose::inverse_transform, whose quaternion inverse compares the norm
  // with zero; the orientation is a unit quaternion, so its inverse is the
  // transposed rotation)
  Vector3 sphereRelPos =
      Algebra::quat_to_matrix(poseB.orientation_).transpose() *
      (poseA.position_ - poseB.position_);
  
  Scalar x = Algebra::min(box->get_half_extents().x(), sphereRelPos.x());
  x = Algebra::max(-box->get_half_extents().x(), x);
  Scalar y = Algebra::min(box->get_half_extents().y(), sphereRelPos.y());
  y = Algebra::max(-box->get_half_extents().y(), y);
  Scalar z = Algebra::min(box->get_half_extents().z(), sphereRelPos.z());
  z = Algebra::max(-box->get_half_extents().z(), z);
  
  Vector3 closestPoint1(x,y,z);
  Vector3 normal = sphereRelPos - closestPoint1;
  Scalar dist2 = Algebra::dot(normal,normal);
  
  
  auto dist_norm = get_sphere_distance<Algebra>(closestPoint1, normal);
  auto pen_norm = get_sphere_penetration<Algebra>(box->get_half_extents(), sphereRelPos, closestPoint1, normal);
  
  Scalar distance = where_lt(dist2, Algebra::epsilon(), pen_norm.distance, dist_norm.distance);
  
  normal[0] = where_lt(dist2, Algebra::epsilon(), pen_norm.normal[0], dist_norm.normal[0]);
  normal[1] = where_lt(dist2, Algebra::epsilon(), pen_norm.normal[1], dist_norm.normal[1]);
  normal[2] = where_lt(dist2, Algebra::epsilon(), pen_norm.normal[2], dist_norm.normal[2]);
    
  closestPoint1[0] = where_lt(dist2, Algebra::epsilon(), closestPoint1[0], dist_norm.closestPoint[0]);
  closestPoint1[1] = where_lt(dist2, Algebra::epsilon(), closestPoint1[1], dist_norm.closestPoint[1]);
  closestPoint1[2] = where_lt(dist2, Algebra::epsilon(), closestPoint1[2], dist_norm.closestPoint[2]);

  Scalar penetrationDepth = distance - sphere->get_radius();
  
  // transform back in world space
  Vector3 pointOnBox = poseB.transform(closestPoint1);
  Vector3 tmp = Algebra::quat_to_matrix(poseB.orientation_) * normal;
  
  normal = Algebra::normalize(tmp);
  Vector3 pointOnSphere = pointOnBox + normal * penetrationDepth;
  
  ContactPoint pt;
  pt.world_point_on_b = pointOnBox;
  pt.world_point_on_a = pointOnSphere;
  pt.world_normal_on_b = normal;
  pt.distance = penetrationDepth;
  contactsOut.push_back(pt);
  return 1;
}

// contact_sphere_box with the geometries in the order box, sphere: the contact
// point on the sphere (a) and on the box (b) and the normal (on b, pointing to
// a) swap their roles
template <typename Algebra>
int contact_box_sphere(const tds::Geometry<Algebra>* geomA,
                       const tds::Pose<Algebra>& poseA,
                       const tds::Geometry<Algebra>* geomB,
                       const tds::Pose<Algebra>& poseB,
                       std::vector<ContactPoint<Algebra> >& contactsOut) {
  const size_t first = contactsOut.size();
  const int n =
      contact_sphere_box<Algebra>(geomB, poseB, geomA, poseA, contactsOut);
  for (size_t i = first; i < contactsOut.size(); ++i) {
    ContactPoint<Algebra>& pt = contactsOut[i];
    std::swap(pt.world_point_on_a, pt.world_point_on_b);
    pt.world_normal_on_b = -pt.world_normal_on_b;
  }
  return n;
}

template <typename Algebra>
int contact_capsule_sphere(const tds::Geometry<Algebra>* geomA,
                           const tds::Pose<Algebra>& poseA,
                           const tds::Geometry<Algebra>* geomB,
                           const tds::Pose<Algebra>& poseB,
                           std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  typedef tds::Pose<Algebra> Pose;
  typedef tds::Box<Algebra> Box;
  typedef tds::Capsule<Algebra> Capsule;
  typedef tds::ContactPoint<Algebra> ContactPoint;
  typedef tds::Sphere<Algebra> Sphere;
  assert(geomA->get_type() == TINY_CAPSULE_TYPE);
  assert(geomB->get_type() == TINY_SPHERE_TYPE);
  const Capsule* capsule = (const Capsule*)geomA;

  Sphere sphere(capsule->get_radius());
  // shift the sphere to each end-point
  Pose offset;
  Algebra::set_identity(offset.orientation_);
  offset.position_ = Vector3(Algebra::zero(), Algebra::zero(),
                             Algebra::fraction(1, 2) * capsule->get_length());
  Pose poseEndSphere = poseA * offset;
  contact_sphere_sphere<Algebra>(&sphere, poseEndSphere, geomB, poseB,
                                 contactsOut);
  offset.position_ = Vector3(Algebra::zero(), Algebra::zero(),
                             Algebra::fraction(-1, 2) * capsule->get_length());
  poseEndSphere = poseA * offset;
  contact_sphere_sphere<Algebra>(&sphere, poseEndSphere, geomB, poseB,
                                 contactsOut);

  return 2;
}

// The sphere-sphere contact of two points on the capsules' axes: a at radius
// ra on A, b at radius rb on B, the normal on B pointing from b to a. When a
// and b (nearly) coincide, as where the axes cross, the normal is `fallback`
// (unit length).
template <typename Algebra>
ContactPoint<Algebra> capsule_axis_contact(
    const typename Algebra::Vector3& a, const typename Algebra::Scalar& ra,
    const typename Algebra::Vector3& b, const typename Algebra::Scalar& rb,
    const typename Algebra::Vector3& fallback) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  const Scalar min_length2 = Algebra::fraction(1, 1000000) *
                             Algebra::fraction(1, 1000000);
  const Vector3 diff = a - b;
  const Scalar length2 = Algebra::dot(diff, diff);
  const Scalar use =
      where_gt(length2, min_length2, Algebra::one(), Algebra::zero());
  const Scalar length =
      Algebra::sqrt(where_gt(length2, min_length2, length2, Algebra::one()));
  const Vector3 normal_on_b = (use / length) * diff +
                              (Algebra::one() - use) * fallback;
  const Scalar distance = Algebra::dot(diff, normal_on_b) - (ra + rb);
  ContactPoint<Algebra> pt;
  pt.world_normal_on_b = normal_on_b;
  pt.world_point_on_a = a - ra * normal_on_b;
  pt.world_point_on_b = pt.world_point_on_a - distance * normal_on_b;
  pt.distance = distance;
  return pt;
}

// Two contact points, always (a fixed count, so that the bake can trace it):
// the closest points of the two axes (Ericson, Real-Time Collision Detection,
// 5.1.9, without branches), and the other end of A's axis against B's axis,
// so that capsules lying side by side touch at both ends of their overlap.
// Each is a sphere-sphere contact of the two radii; the normal on B points
// from B to A.
template <typename Algebra>
int contact_capsule_capsule(const tds::Geometry<Algebra>* geomA,
                            const tds::Pose<Algebra>& poseA,
                            const tds::Geometry<Algebra>* geomB,
                            const tds::Pose<Algebra>& poseB,
                            std::vector<ContactPoint<Algebra> >& contactsOut) {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;
  typedef tds::Capsule<Algebra> Capsule;
  assert(geomA->get_type() == TINY_CAPSULE_TYPE);
  assert(geomB->get_type() == TINY_CAPSULE_TYPE);
  const Capsule* capA = (const Capsule*)geomA;
  const Capsule* capB = (const Capsule*)geomB;
  const Scalar zero = Algebra::zero();
  const Scalar one = Algebra::one();
  const Scalar half = Algebra::fraction(1, 2);
  const Scalar tiny = Algebra::fraction(1, 1000000);
  const Scalar eps = Algebra::fraction(1, 1000000000);
  auto clamp01 = [&](const Scalar& x) {
    return where_lt(x, zero, zero, where_gt(x, one, one, x));
  };

  // the axes: p1 + s d1 and p2 + t d2, s and t in [0, 1]
  const Scalar ha = half * capA->get_length();
  const Scalar hb = half * capB->get_length();
  const Vector3 p1 = poseA.transform(Vector3(zero, zero, -ha));
  const Vector3 q1 = poseA.transform(Vector3(zero, zero, ha));
  const Vector3 p2 = poseB.transform(Vector3(zero, zero, -hb));
  const Vector3 q2 = poseB.transform(Vector3(zero, zero, hb));
  const Vector3 d1 = q1 - p1;
  const Vector3 d2 = q2 - p2;
  const Vector3 r = p1 - p2;
  const Scalar a = Algebra::dot(d1, d1) + eps;
  const Scalar e = Algebra::dot(d2, d2) + eps;
  const Scalar b = Algebra::dot(d1, d2);
  const Scalar c = Algebra::dot(d1, r);
  const Scalar f = Algebra::dot(d2, r);
  const Scalar denom = a * e - b * b;
  // the closest point of A's line to B's line, clamped to A's segment (s = 0
  // when the axes are parallel)
  const Scalar crossing = where_gt(denom, tiny * a * e, one, zero);
  const Scalar safe_denom = crossing * denom + (one - crossing);
  const Scalar s0 = crossing * clamp01((b * f - c * e) / safe_denom);
  const Scalar t0 = (b * s0 + f) / e;
  // B's point clamped to its segment, and A's point again for it
  const Scalar s = where_lt(t0, zero, clamp01(-c / a),
                            where_gt(t0, one, clamp01((b - c) / a), s0));
  const Scalar t = clamp01(t0);

  // the normal for points that coincide: across both axes, or across A's
  // axis when they are parallel too
  const Vector3 both = Algebra::cross(d1, d2);
  const Scalar use_both =
      where_gt(Algebra::dot(both, both), tiny * a * e, one, zero);
  const Scalar use_x = where_lt(d1.x() * d1.x(), half * a, one, zero);
  const Vector3 helper(use_x, one - use_x, zero);
  const Vector3 across = use_both * both +
                         (one - use_both) * Algebra::cross(d1, helper);
  const Vector3 fallback =
      (one / Algebra::sqrt(Algebra::dot(across, across) + eps)) * across;

  contactsOut.push_back(capsule_axis_contact<Algebra>(
      p1 + s * d1, capA->get_radius(), p2 + t * d2, capB->get_radius(),
      fallback));

  // the other end of A's axis against B's axis
  const Scalar s2 = where_lt(s, half, one, zero);
  const Vector3 a2 = p1 + s2 * d1;
  const Scalar t2 = clamp01(Algebra::dot(a2 - p2, d2) / e);
  contactsOut.push_back(capsule_axis_contact<Algebra>(
      a2, capA->get_radius(), p2 + t2 * d2, capB->get_radius(), fallback));
  return 2;
}

template <typename Algebra>
class CollisionDispatcher {
  using Scalar = typename Algebra::Scalar;
  using Vector3 = typename Algebra::Vector3;

  typedef tds::Geometry<Algebra> Geometry;
  typedef tds::Pose<Algebra> Pose;
  typedef tds::ContactPoint<Algebra> ContactPoint;

  typedef int (*contact_func)(const Geometry* geomA, const Pose& poseA,
                              const Geometry* geomB, const Pose& poseB,
                              std::vector<ContactPoint>& contactsOut);

  contact_func contactFuncs[TINY_MAX_GEOM_TYPE][TINY_MAX_GEOM_TYPE];

 public:
  CollisionDispatcher() {
    for (int i = 0; i < TINY_MAX_GEOM_TYPE; i++) {
      for (int j = 0; j < TINY_MAX_GEOM_TYPE; j++) {
        contactFuncs[i][j] = 0;
      }
    }
    contactFuncs[TINY_SPHERE_TYPE][TINY_SPHERE_TYPE] = contact_sphere_sphere;
    contactFuncs[TINY_PLANE_TYPE][TINY_SPHERE_TYPE] = contact_plane_sphere;
    contactFuncs[TINY_PLANE_TYPE][TINY_CAPSULE_TYPE] = contact_plane_capsule;
    contactFuncs[TINY_PLANE_TYPE][TINY_BOX_TYPE] = contact_plane_box;
    contactFuncs[TINY_CAPSULE_TYPE][TINY_SPHERE_TYPE] = contact_capsule_sphere;
    contactFuncs[TINY_CAPSULE_TYPE][TINY_CAPSULE_TYPE] = contact_capsule_capsule;
    contactFuncs[TINY_SPHERE_TYPE][TINY_BOX_TYPE] = contact_sphere_box;
    contactFuncs[TINY_BOX_TYPE][TINY_SPHERE_TYPE] = contact_box_sphere;

  }

  inline int compute_contacts(const Geometry* geomA, const Pose& poseA,
                              const Geometry* geomB, const Pose& poseB,
                              std::vector<ContactPoint>& contactsOut) {
    contact_func f = contactFuncs[geomA->get_type()][geomB->get_type()];
    if (f) {
      return f(geomA, poseA, geomB, poseB, contactsOut);
    }
    contact_func g = contactFuncs[geomB->get_type()][geomA->get_type()];
    if (g) {
      int prev_contacts = contactsOut.size();
      int num_contacts = g(geomB, poseB, geomA, poseA, contactsOut);
      // swap normal and points a,b
      for (int i = prev_contacts; i < prev_contacts + num_contacts; i++) {
        auto tmp = contactsOut[i].world_point_on_a;
        contactsOut[i].world_point_on_a = contactsOut[i].world_point_on_b;
        contactsOut[i].world_point_on_b = tmp;
        contactsOut[i].world_normal_on_b = -contactsOut[i].world_normal_on_b;
      }
      return num_contacts;
    }
    return 0;
  }

  inline std::vector<ContactPoint> compute_contacts2(const Geometry* geomA,
                                                     const Pose& poseA,
                                                     const Geometry* geomB,
                                                     const Pose& poseB) {
    std::vector<ContactPoint> pts;
    int num = compute_contacts(geomA, poseA, geomB, poseB, pts);
    return pts;
  }
};
}  // namespace tds
