#pragma once
#include "stdafx.hpp"

#include "random-number-generator.hpp"
#include "color.hpp"

enum InteractionModels
{
	EMISIVE,

	LAMBERTIAN,
	MICROFACET,

	RAYLEIGH,
	MEI,
};

struct Interaction
{
	uint type;
	glm::vec3 n;
	glm::vec3 gn;
	glm::vec3 color;
	float roughness;
	float metalness;
	float ior_i;
	float ior_o;
	float depth;

	//aerosols: [0.20 - 0.70]
	//haze:     [0.70 - 0.80]
	//mist:     [0.80 - 0.85]
	//fog:      [0.85 - 0.90]
	//rain:     [0.90 - 1.00]
	float anisotropy;

	float pdf(const glm::vec3& wo, const glm::vec3& wi) const;
	glm::vec3 sample(const glm::vec3& wo, RandomNumberGenerator& rng) const;
	float reflectance(const glm::vec3& wo, const glm::vec3& wi, uint lambda) const;
	glm::vec3 reflectance(const glm::vec3& wo, const glm::vec3& wi) const;

	float albedo(uint lambda) const;
	float radiance(uint lambda) const;
	glm::vec3 radiance() const;
};