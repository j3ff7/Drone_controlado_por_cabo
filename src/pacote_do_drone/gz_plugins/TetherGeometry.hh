#ifndef DRONE_CABO_TETHER_GEOMETRY_HH_
#define DRONE_CABO_TETHER_GEOMETRY_HH_

#include <algorithm>
#include <cmath>
#include <vector>

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace drone_cabo
{
namespace geometry
{
struct TangentEstimate
{
  gz::math::Vector3d direction{0, 0, 0};
  double window{0.0};
  int samples{0};
  bool valid{false};
};

inline double PolylineLength(const std::vector<gz::math::Vector3d> &_points)
{
  double length = 0.0;
  for (size_t i = 1; i < _points.size(); ++i)
    length += (_points[i] - _points[i - 1]).Length();
  return length;
}

inline gz::math::Vector3d PointAtArc(
    const std::vector<gz::math::Vector3d> &_points, double _s)
{
  if (_points.empty())
    return gz::math::Vector3d(0, 0, 0);

  double remaining = std::max(0.0, _s);
  for (size_t i = 1; i < _points.size(); ++i)
  {
    const gz::math::Vector3d segment = _points[i] - _points[i - 1];
    const double length = segment.Length();
    if (remaining <= length && length > 0.0)
      return _points[i - 1] + segment * (remaining / length);
    remaining -= length;
  }
  return _points.back();
}

inline TangentEstimate SmoothedTangent(
    const std::vector<gz::math::Vector3d> &_points,
    double _window,
    int _samples)
{
  TangentEstimate out;
  const double total = PolylineLength(_points);
  const int count = std::max(2, _samples);
  const double window = std::min(std::max(_window, 0.0), total);
  if (_points.size() < 2 || window <= 0.0)
    return out;

  std::vector<double> arc(count);
  std::vector<gz::math::Vector3d> points(count);
  double arcMean = 0.0;
  gz::math::Vector3d pointMean(0, 0, 0);
  for (int i = 0; i < count; ++i)
  {
    arc[i] = window * i / (count - 1);
    points[i] = PointAtArc(_points, arc[i]);
    arcMean += arc[i] / count;
    pointMean += points[i] / count;
  }

  gz::math::Vector3d slope(0, 0, 0);
  for (int i = 0; i < count; ++i)
    slope += (arc[i] - arcMean) * (points[i] - pointMean);

  const double norm = slope.Length();
  if (!(norm > 1e-12) || !std::isfinite(norm))
    return out;

  out.direction = slope / norm;
  out.window = window;
  out.samples = count;
  out.valid = true;
  return out;
}

inline gz::math::Vector3d WorldToBody(
    const gz::math::Quaterniond &_qWorldBody,
    const gz::math::Vector3d &_worldVector)
{
  return _qWorldBody.Inverse().RotateVector(_worldVector);
}

inline gz::math::Vector3d AzimuthElevationDeg(
    const gz::math::Vector3d &_direction)
{
  const double degrees = 180.0 / M_PI;
  return gz::math::Vector3d(
      std::atan2(_direction.Y(), _direction.X()) * degrees,
      std::atan2(
          _direction.Z(),
          std::hypot(_direction.X(), _direction.Y())) * degrees,
      0.0);
}
}  // namespace geometry
}  // namespace drone_cabo

#endif
