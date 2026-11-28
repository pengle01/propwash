#pragma once

// Minimal engine-free maths for the sim core. SI units throughout.
//
// Axis convention (matches Godot, so the bridge needs no conversion):
//   right-handed, +Y up. Body frame: +X right, +Y up (thrust axis), -Z forward.
//   Positive rotation follows the right-hand rule, so about body axes:
//   +X = nose up, +Y = yaw left (CCW seen from above), +Z = roll left.

#include <cmath>

namespace propwash {

struct Vec3 {
	double x = 0.0, y = 0.0, z = 0.0;

	Vec3 operator+(const Vec3 &o) const { return { x + o.x, y + o.y, z + o.z }; }
	Vec3 operator-(const Vec3 &o) const { return { x - o.x, y - o.y, z - o.z }; }
	Vec3 operator-() const { return { -x, -y, -z }; }
	Vec3 operator*(double s) const { return { x * s, y * s, z * s }; }
	Vec3 operator/(double s) const { return { x / s, y / s, z / s }; }
	Vec3 &operator+=(const Vec3 &o) {
		x += o.x;
		y += o.y;
		z += o.z;
		return *this;
	}
};

inline Vec3 operator*(double s, const Vec3 &v) { return v * s; }
inline double dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
	return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
inline double length(const Vec3 &v) { return std::sqrt(dot(v, v)); }

// Unit quaternion, body -> world rotation.
struct Quat {
	double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

inline Quat operator*(const Quat &a, const Quat &b) {
	return {
		a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
		a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
		a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
	};
}

inline Quat conjugate(const Quat &q) { return { q.w, -q.x, -q.y, -q.z }; }

inline Quat normalized(const Quat &q) {
	const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
	if (n <= 0.0) {
		return {};
	}
	return { q.w / n, q.x / n, q.y / n, q.z / n };
}

// Rotate a body-frame vector into the world frame.
inline Vec3 rotate(const Quat &q, const Vec3 &v) {
	const Vec3 u{ q.x, q.y, q.z };
	const Vec3 t = 2.0 * cross(u, v);
	return v + q.w * t + cross(u, t);
}

// Rotate a world-frame vector into the body frame.
inline Vec3 inverse_rotate(const Quat &q, const Vec3 &v) { return rotate(conjugate(q), v); }

// Exponential map: rotation vector (axis * angle, radians) -> quaternion.
inline Quat quat_from_rotation_vector(const Vec3 &r) {
	const double angle = length(r);
	if (angle < 1e-9) {
		return normalized({ 1.0, 0.5 * r.x, 0.5 * r.y, 0.5 * r.z });
	}
	const double s = std::sin(0.5 * angle) / angle;
	return { std::cos(0.5 * angle), r.x * s, r.y * s, r.z * s };
}

// Spherical interpolation along the shorter arc; t in [0, 1].
inline Quat slerp(const Quat &a, Quat b, double t) {
	double d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
	if (d < 0.0) {
		d = -d;
		b = { -b.w, -b.x, -b.y, -b.z };
	}
	double wa = 1.0 - t;
	double wb = t;
	if (d < 0.9995) {
		const double theta = std::acos(d);
		const double s = std::sin(theta);
		wa = std::sin((1.0 - t) * theta) / s;
		wb = std::sin(t * theta) / s;
	}
	return normalized({ wa * a.w + wb * b.w, wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z });
}

struct Mat3 {
	double m[3][3] = { { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, { 0.0, 0.0, 1.0 } };

	static Mat3 diagonal(double a, double b, double c) {
		Mat3 r;
		r.m[0][0] = a;
		r.m[1][1] = b;
		r.m[2][2] = c;
		return r;
	}

	Vec3 operator*(const Vec3 &v) const {
		return {
			m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
			m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
			m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
		};
	}
};

// Returns false (and leaves `out` untouched) if the matrix is singular.
inline bool invert(const Mat3 &a, Mat3 &out) {
	const double (*m)[3] = a.m;
	const double c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
	const double c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
	const double c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
	const double det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
	if (std::fabs(det) < 1e-30) {
		return false;
	}
	const double inv = 1.0 / det;
	Mat3 r;
	r.m[0][0] = c00 * inv;
	r.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv;
	r.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv;
	r.m[1][0] = c01 * inv;
	r.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv;
	r.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv;
	r.m[2][0] = c02 * inv;
	r.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv;
	r.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv;
	out = r;
	return true;
}

} // namespace propwash
