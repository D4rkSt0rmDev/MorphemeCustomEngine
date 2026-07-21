#include "epinephrine/core/Path.h"

#include "epinephrine/math/MathUtils.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void Path::setup(const Matrix34& basisFrameMatrix, const float radius)
{
  m_basis = basisFrameMatrix;
  m_radiusX = radius;
  m_radiusY = radius;
}

//----------------------------------------------------------------------------------------------------------------------
void Path::setup(const Matrix34& basisFrameMatrix, const float radiusX, const float radiusY)
{
  m_basis = basisFrameMatrix;
  m_radiusX = radiusX;
  m_radiusY = radiusY;
}

//----------------------------------------------------------------------------------------------------------------------
void Path::point(const float angle, Vector3& pointOnPath) const
{
  // calc coefficients for local x and z offsets given the angle
  float s, c;
  fastSinCos(angle, s, c);
  float r_s_th = m_radiusX * s;
  float r_c_th = m_radiusY * c;

  pointOnPath = m_basis.translation() + (r_s_th * m_basis.xAxis()) + (r_c_th * m_basis.yAxis());
}

//----------------------------------------------------------------------------------------------------------------------
void Path::tangent(const Vector3& pointOnPath, Vector3& tangentOnPoint) const
{
  // work out generator lines
  float c = fastSqrt(fabsf(sqr(m_radiusX) - sqr(m_radiusY)));

  bool longerAxisIsX = (m_radiusX >= m_radiusY ? true : false);
  Vector3 g1 = longerAxisIsX ? (m_basis.r[3] + c * m_basis.xAxis()) : (m_basis.r[3] + c * m_basis.yAxis());
  Vector3 g2 = longerAxisIsX ? (m_basis.r[3] - c * m_basis.xAxis()) : (m_basis.r[3] - c * m_basis.yAxis());

  Vector3 gl1 = g1 - pointOnPath;
  gl1.fastNormalise();
  Vector3 gl2 = g2 - pointOnPath;
  gl2.fastNormalise();

  // bissec of these generator lines
  Vector3 rotVec = vCross(gl1, gl2);
  rotVec /= 2.0f;
  Quat q;
  q.fromRotationVector(rotVec);
  Vector3 bissec = q.rotateVector(gl1);

  tangentOnPoint.cross(m_basis.zAxis(), bissec);
  tangentOnPoint.fastNormalise();
}

//----------------------------------------------------------------------------------------------------------------------
void Path::calcCirclePoint(
  Vector3& pointOnPath,
  Vector3& tangentOnPoint,
  const Matrix34& circleTM,
  const float radius,
  const float angle)
{
  Path circle;
  circle.setup(circleTM, radius);
  circle.tangent(pointOnPath, tangentOnPoint);

  // read off target point
  circle.point(angle, pointOnPath);
}

//----------------------------------------------------------------------------------------------------------------------
void Path::calcEllipsePoint(
  Vector3& pointOnPath,
  Vector3& tangentOnPoint,
  const Matrix34& ellipseTM,
  const float radiusX,
  const float radiusY,
  const float angle)
{
  Path ellipse;
  ellipse.setup(ellipseTM, radiusX, radiusY);

  // read off target point
  ellipse.point(angle, pointOnPath);
  ellipse.tangent(pointOnPath, tangentOnPoint);
}

//----------------------------------------------------------------------------------------------------------------------
void Path::calcEllipsePoint(
  Vector3& pointOnPath,
  const Matrix34& ellipseTM,
  const float radiusX,
  const float radiusY,
  const float angle)
{
  Path ellipse;
  ellipse.setup(ellipseTM, radiusX, radiusY);

  // read off target point
  ellipse.point(angle, pointOnPath);
}

//----------------------------------------------------------------------------------------------------------------------
float Path::getRadiusOnPoint(const float radiusX, const float radiusY, const float angle)
{
  Matrix34 ellipseTM;
  ellipseTM.identity();
  Path ellipse;
  ellipse.setup(ellipseTM, radiusX, radiusY);

  Vector3 pointOnPath;
  ellipse.point(angle, pointOnPath);
  float radius = fastSqrt(pointOnPath.magnitudeSquared());
  return radius;
}

//----------------------------------------------------------------------------------------------------------------------
float Path::getCircumference(const float radiusX, const float radiusY)
{
  // Approximation of Ramanujan.
  float circumference = PI * (3.0f * (radiusX + radiusY)
    - fastSqrt(10.0f * radiusX * radiusY + 3.0f * (sqr(radiusX) + sqr(radiusY))));
  return circumference;
}

//----------------------------------------------------------------------------------------------------------------------
float Path::getAngle(const Matrix34& ellipseTM, const Vector3& currentPoint)
{
  Vector3 toPoint = currentPoint - ellipseTM.translation();
  // Project toPoint on the plane of the ellipse.
  toPoint -= toPoint.dot(ellipseTM.zAxis()) * ellipseTM.zAxis();
  toPoint.fastNormalise();
  // Added epsilon here as fastArccos returns a small -ve value when dotWithY is 1.0
  float epsilon = 1e-8f;
  // Angle from Y axis to toPoint. Y axis is for the vertical axis for the circle/ellipse (angle 0).
  float dotWithY = clampValue(ellipseTM.yAxis().dot(toPoint), -1.0f + epsilon, 1.0f - epsilon);
  // Clamp result of fastArccos() to its proper range ([0, pi]) - fixes an issue where the angle
  // returned by this function finds its way into another fast trig fn which requires angle >= 0
  float result = clampValue(fastArccos(dotWithY), 0.0f, PI);
  // Angle from X axis to toPoint. X axis is the horizontal axis for the circle/ellipse (angle Pi/2).
  float dotWithX = clampValue(ellipseTM.xAxis().dot(toPoint), -1.0f + epsilon, 1.0f - epsilon);
  float fromXToPointAngle = fastArccos(dotWithX);
  bool onSecondHalfOfcircle = fromXToPointAngle > PI_OVER_TWO; // Means result between pi and 2Pi.
  if (onSecondHalfOfcircle)
  {
    result = 2.0f * PI - result;
  }
  return clampValue(result, 0.0f, 2.0f * PI);
}

//----------------------------------------------------------------------------------------------------------------------
float Path::clampAngle(const float angle)
{
  float result = angle;
  float maxAngle = 2.0f * PI;

  if (result > maxAngle)
    result -= maxAngle;
  else if (result < 0.0f)
    result += maxAngle;

  return result;
}

} // namespace eph
