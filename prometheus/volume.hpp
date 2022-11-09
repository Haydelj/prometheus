#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "random-number-generator.hpp"

static inline float density_function(uint lambda)
{
#if 0
	//float d = 0.0f;
	//if (glm::length(p) < 0.5f) d = 1.0f;
	float l2 = lambda * lambda;
	float l4 = l2 * l2;
	const float sacle = powf(390.0f, 4.0f);
	return glm::clamp((sacle) / (l4), 0.0f, 1.0f) * 0.01f;
#else
	return 0.2f;
#endif
}

class Volume
{
public:
	float density_multipier;
	uint id;
	//float (*density)(uint) { default_density };

	float compute_attenuation(float t, uint lambda)
	{
		float density = density_function(lambda) * density_multipier;
		return std::exp(-t * density);
	}

	bool intersect(const Ray& ray, uint lambda, Hit& hit, RandomNumberGenerator& rng)
	{
		float density = density_function(lambda) * density_multipier;
		if (density == 0.0f) return false;
#if 1
		float t_volume = -std::logf(rng.randf()) / density;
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