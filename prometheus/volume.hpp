#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "random-number-generator.hpp"

static float default_density(const glm::vec3& p)
{
	return 1.0f;
}

class Volume
{
public:
	float max_density;
	uint id;
	float (*density)(const glm::vec3&) { default_density };

	float compute_attenuation(float t)
	{
		return std::exp(-t * max_density);
	}

	bool intersect(const Ray& ray, Hit& hit, RandomNumberGenerator& rng)
	{
		if (max_density == 0.0f) return false;
#if 1
		float t_volume = -std::logf(rng.randf()) / max_density;
		if (t_volume > hit.t) return false;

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