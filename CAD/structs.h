#pragma once
#include "../MathLib/Vec3f.h"
#include "../MathLib/Vec4f.h"
#include "../MathLib/Mat4f.h"

struct VertexPosition
{
	float x, y, z;
};

struct VertexPositionUV
{
	float x, y, z;
	float u, v;
};

inline MathLib::Vec3f ToVec3f(const VertexPosition& vp)
{
	return MathLib::Vec3f(vp.x, vp.y, vp.z);
}

inline VertexPosition ToVertexPosition(const MathLib::Vec3f& v)
{
	return { v.x, v.y, v.z };
}

struct float3
{
	float x, y, z;
	float3() = default;
	float3(float x, float y, float z) : x(x), y(y), z(z) {}
	float3(const MathLib::Vec3f& v) : x(v.x), y(v.y), z(v.z) {}

	MathLib::Vec3f ToVec3f() const { return MathLib::Vec3f(x, y, z); }
	MathLib::Vec4f ToVec4f(float w = 0.0f) const { return MathLib::Vec4f(x, y, z, w); }
	static float3 FromVec4f(const MathLib::Vec4f& v) { return float3(v.x, v.y, v.z); }
};

struct uint2
{
	uint32_t u, v;
};

namespace nlohmann
{
	inline void to_json(nlohmann::json& j, const float3& v)
	{
		j = nlohmann::json{ {"x", v.x}, {"y", v.y}, {"z", v.z} };
	}

	inline void from_json(const nlohmann::json& j, float3& v)
	{
		if (j.is_array())
		{
			j.at(0).get_to(v.x);
			j.at(1).get_to(v.y);
			j.at(2).get_to(v.z);
		}
		else
		{
			j.at("x").get_to(v.x);
			j.at("y").get_to(v.y);
			j.at("z").get_to(v.z);
		}
	}

	NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(uint2, u, v);

	inline void to_json(nlohmann::json& j, const MathLib::Quaternion& q)
	{
		j = nlohmann::json{ {"x", q.data.x}, {"y", q.data.y}, {"z", q.data.z}, {"w", q.data.w} };
	}

	inline void from_json(const nlohmann::json& j, MathLib::Quaternion& q)
	{
		j.at("x").get_to(q.data.x);
		j.at("y").get_to(q.data.y);
		j.at("z").get_to(q.data.z);
		j.at("w").get_to(q.data.w);
	}
}