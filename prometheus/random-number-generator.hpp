#pragma once

#include "stdafx.hpp"

class RandomNumberGenerator
{
private:
	uint32_t _rng_state{ 2147483647u };

public:
	RandomNumberGenerator(uint32_t seed = 0);
	void seed(uint32_t seed);

	float randf();
	uint32_t randi();
	glm::vec2 randv2() { return glm::vec2(randf(), randf()); }
	glm::vec3 randv3() { return glm::vec3(randf(), randf(), randf()); }
	glm::vec4 randv4() { return glm::vec4(randf(), randf(), randf(), randf()); }

	uint sample_spectrum();
	glm::vec2 sample_circle();
	glm::vec3 cos_sample_hemisphere();
	glm::vec3 sample_sphere();
	float sample_gaussian();

private:
	uint32_t _hash(uint32_t u);
	uint32_t _fast_hash(uint32_t u);
	uint32_t _faster_hash(uint32_t u);

	float _build_float(uint32_t u);
};