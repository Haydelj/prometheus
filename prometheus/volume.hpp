#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "random-number-generator.hpp"


class Volume
{
public:
	float density;
	uint id;
	//float (*density)(uint) { default_density };

	float density_function(uint lambda)
	{
		return 1.0f;
		float l2 = lambda * lambda;
		const float sacle = powf(390.0f, 4.0f);
		return sacle / (l2 * l2);
	}

	float compute_attenuation(float t, uint lambda)
	{
		float d = density_function(lambda) * density;
		return std::exp(-t * d);
	}

	bool intersect(const Ray& ray, uint lambda, Hit& hit, RandomNumberGenerator& rng)
	{
		float d = density_function(lambda) * density;
		//float d = density;
		if (d == 0.0f) return false;
#if 1
		float t_volume = -std::logf(rng.randf()) / d;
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