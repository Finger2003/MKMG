#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include "Vec4f.h"
#include "Vec3f.h"

namespace MathLib
{
	struct alignas(16) Quaternion
	{
		Vec4f data;

		Quaternion() : data(0.0f, 0.0f, 0.0f, 1.0f) {}
		Quaternion(float x, float y, float z, float w) : data(x, y, z, w) {}
		explicit Quaternion(const Vec4f& vec) : data(vec) {}

		static Quaternion identity()
		{
			return Quaternion(0.0f, 0.0f, 0.0f, 1.0f);
		}

		static float dot(const Quaternion& a, const Quaternion& b)
		{
			return Vec4f::dot(a.data, b.data);
		}

		float length_sqr() const
		{
			return data.length_sqr();
		}

		float length() const
		{
			return data.length();
		}

		Quaternion normalize() const
		{
			float lenSq = length_sqr();
			if (lenSq < 1e-12f)
				return identity();
			return Quaternion(data / std::sqrt(lenSq));
		}

		Quaternion conjugate() const
		{
			return Quaternion(-data.x, -data.y, -data.z, data.w);
		}

		Quaternion inverse() const
		{
			float lenSq = length_sqr();
			if (lenSq < 1e-12f)
				return identity();
			return Quaternion(conjugate().data / lenSq);
		}

		Quaternion operator-() const
		{
			return Quaternion(data * -1.0f);
		}

		friend Quaternion operator*(const Quaternion& a, const Quaternion& b)
		{
			// q = a * b in (x, y, z, w) layout using SSE
			__m128 qa = a.data.v;
			__m128 qb = b.data.v;

			// a.w * (b.x, b.y, b.z, b.w)
			__m128 term0 = _mm_mul_ps(_mm_shuffle_ps(qa, qa, _MM_SHUFFLE(3, 3, 3, 3)), qb);

			// a.x * (b.w, -b.z, b.y, -b.x)
			__m128 ax = _mm_shuffle_ps(qa, qa, _MM_SHUFFLE(0, 0, 0, 0));
			__m128 bx = _mm_shuffle_ps(qb, qb, _MM_SHUFFLE(0, 1, 2, 3));
			__m128 term1 = _mm_mul_ps(_mm_mul_ps(ax, _mm_set_ps(-1.0f, 1.0f, -1.0f, 1.0f)), bx);

			// a.y * (b.z, b.w, -b.x, -b.y)
			__m128 ay = _mm_shuffle_ps(qa, qa, _MM_SHUFFLE(1, 1, 1, 1));
			__m128 by = _mm_shuffle_ps(qb, qb, _MM_SHUFFLE(1, 0, 3, 2));
			__m128 term2 = _mm_mul_ps(_mm_mul_ps(ay, _mm_set_ps(-1.0f, -1.0f, 1.0f, 1.0f)), by);

			// a.z * (-b.y, b.x, b.w, -b.z)
			__m128 az = _mm_shuffle_ps(qa, qa, _MM_SHUFFLE(2, 2, 2, 2));
			__m128 bz = _mm_shuffle_ps(qb, qb, _MM_SHUFFLE(2, 3, 0, 1));
			__m128 term3 = _mm_mul_ps(_mm_mul_ps(az, _mm_set_ps(-1.0f, 1.0f, 1.0f, -1.0f)), bz);

			return Quaternion(Vec4f(_mm_add_ps(_mm_add_ps(term0, term1), _mm_add_ps(term2, term3))));
		}

		// Shortest-path normalized linear interpolation (NLERP)
		static Quaternion lerp(const Quaternion& a, const Quaternion& b, float t)
		{
			Quaternion qa = a.normalize();
			Quaternion qb = b.normalize();
			if (dot(qa, qb) < 0.0f)
				qb = -qb;

			return Quaternion(Vec4f::lerp(qa.data, qb.data, t)).normalize();
		}

		// Shortest-path spherical linear interpolation (SLERP)
		static Quaternion slerp(const Quaternion& a, const Quaternion& b, float t)
		{
			Quaternion qa = a.normalize();
			Quaternion qb = b.normalize();

			float d = dot(qa, qb);
			if (d < 0.0f)
			{
				qb = -qb;
				d = -d;
			}

			if (d > 0.9995f)
				return Quaternion(Vec4f::lerp(qa.data, qb.data, t)).normalize();

			d = std::clamp(d, -1.0f, 1.0f);
			float theta = std::acos(d);
			float sinTheta = std::sin(theta);
			float invSinTheta = 1.0f / sinTheta;

			float w1 = std::sin((1.0f - t) * theta) * invSinTheta;
			float w2 = std::sin(t * theta) * invSinTheta;

			return Quaternion(qa.data * w1 + qb.data * w2).normalize();
		}

		// Classical RPY (extrinsic X-Y-Z / intrinsic Z-Y-X): q = q_z(zRad) * q_y(yRad) * q_x(xRad)
		static Quaternion from_euler(float xRad, float yRad, float zRad)
		{
			float cx = std::cos(xRad * 0.5f);
			float sx = std::sin(xRad * 0.5f);
			float cy = std::cos(yRad * 0.5f);
			float sy = std::sin(yRad * 0.5f);
			float cz = std::cos(zRad * 0.5f);
			float sz = std::sin(zRad * 0.5f);

			return Quaternion(
				sx * cy * cz - cx * sy * sz,
				cx * sy * cz + sx * cy * sz,
				cx * cy * sz - sx * sy * cz,
				cx * cy * cz + sx * sy * sz
			);
		}

		static Quaternion from_euler(const Vec3f& eulerRad)
		{
			return from_euler(eulerRad.x, eulerRad.y, eulerRad.z);
		}

		static Quaternion from_euler_deg(const Vec3f& eulerDeg)
		{
			constexpr float degToRad = std::numbers::pi_v<float> / 180.0f;
			return from_euler(eulerDeg.x * degToRad, eulerDeg.y * degToRad, eulerDeg.z * degToRad);
		}

		// Returns Vec3f(x, y, z) in radians matching classical RPY (extrinsic X-Y-Z / intrinsic Z-Y-X)
		Vec3f to_euler() const
		{
			Quaternion q = normalize();
			const float x = q.data.x;
			const float y = q.data.y;
			const float z = q.data.z;
			const float w = q.data.w;

			float sinr_cosp = 2.0f * (w * x + y * z);
			float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
			float rx = std::atan2(sinr_cosp, cosr_cosp);

			float sinp = std::clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
			float ry = std::asin(sinp);

			float siny_cosp = 2.0f * (w * z + x * y);
			float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
			float rz = std::atan2(siny_cosp, cosy_cosp);

			return Vec3f(rx, ry, rz);
		}

		Vec3f to_euler_deg() const
		{
			constexpr float radToDeg = 180.0f / std::numbers::pi_v<float>;
			return to_euler() * radToDeg;
		}
	};
}
