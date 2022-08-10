#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "random-number-generator.hpp"

class Volume
{
public:
	float max_density;
	bool intersect(const Ray& ray, Hit& hit, RandomNumberGenerator& rng)
	{
		while (1)
		{
			float t_volume = -std::logf(1.0f - rng.randf()) / max_density;
			if (t_volume > hit.t) return false;

			glm::vec3 p = ray.d * t_volume + ray.o;
			float density = 1.0f; //compute from p
			if (rng.randf() < density)
			{
				hit.t = t_volume;
				return true;
			}
		}
	}
};