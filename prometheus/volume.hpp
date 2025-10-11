#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "random-number-generator.hpp"
#include <bit>   // C++20

class Volume
{
public:
	float density;
	float rcp_density;
	float max_depth{20.0f};
	uint id;

	float attenuation(float t) const
	{
		t = std::min(t, max_depth);
		return std::exp(-t * density);
	}

	bool intersect(const Ray& ray, Hit& hit, RandomNumberGenerator& rng) const
	{
		if (density == 0.0f) return false;

#if 1
		float t_volume = -fast_lnf(rng.randf()) * rcp_density;
		if (t_volume > hit.t || t_volume > max_depth) return false;

		hit.t = t_volume;
		hit.id = id;
		return true;
#else
		float t_volume = 0.0f;
		for(uint i = 0; i < 16; ++i)
		{
			t_volume -= std::logf(rng.randf()) / max_density;
			if (t_volume >= hit.t) return false;

			glm::vec3 p = ray.o + ray.d * t_volume;
			if (rng.randf() < density(p))
			{
				hit.t = t_volume;
				hit.id = id;
				return true;
			}
		}
		return false;
#endif
	}
};