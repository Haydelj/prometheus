#pragma once
#include "stdafx.hpp"

#include "random-number-generator.hpp"
#include "color.hpp"

enum InteractionModels
{
	SURFACE,
	VOLUME,
};

enum PhaseFunctions
{
	RAYLEIGH,
	MEI,
};

struct Interaction
{
	uint type;
	glm::vec3 albedo;
	glm::vec3 emission;
	//glm::mat3 tbn; //TODO generate basis at iteraction time

	union
	{
		struct
		{
			float roughness;
			float metalness;
			glm::vec3 n;
		};
		struct
		{
			//aerosols: [0.20 - 0.70]
			//haze:     [0.70 - 0.80]
			//mist:     [0.80 - 0.85]
			//fog:      [0.85 - 0.90]
			//rain:     [0.90 - 1.00]
			uint phase;
			float anisotropy;
		};
	};


	float sample_radiance(uint lambda) const;
	float sample_bsdf(const glm::vec3& wo, uint lambda, RandomNumberGenerator& rng, glm::vec3& wi, float& pdf) const;
	float evaluate_bsdf(const glm::vec3& wo, const glm::vec3& wi, uint lambda) const;
};