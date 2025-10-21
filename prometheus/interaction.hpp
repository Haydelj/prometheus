#pragma once
#include "stdafx.hpp"

#include "random-number-generator.hpp"
#include "color.hpp"

enum InteractionModels
{
	EMISIVE,

	LAMBERTIAN,
	MICROFACET,
	GLASS,

	RAYLEIGH,
	MEI,
};

struct Interaction
{
	struct Sample
	{
		glm::vec3 wi{0.0f};
		glm::vec3 refl_pdf{0.0f};
		float pdf{0.0f};
	};

	uint type;
	glm::vec3 n;
	glm::vec3 color;
	float roughness;
	float metalness;
	float ior_i;
	float ior_o;

	//aerosols: [0.20 - 0.70]
	//haze:     [0.70 - 0.80]
	//mist:     [0.80 - 0.85]
	//fog:      [0.85 - 0.90]
	//rain:     [0.90 - 1.00]
	float anisotropy;

	glm::vec3 radiance() const;
	glm::vec3 reflectance(const glm::vec3& wo, const glm::vec3& wi) const;

	float radiance(uint lambda) const;
	float reflectance(const glm::vec3& wo, const glm::vec3& wi, uint lambda) const;

	Sample sample(const glm::vec3& wo, RandomNumberGenerator& rng) const;
	float pdf(const glm::vec3& wo, const glm::vec3& wi) const;
};