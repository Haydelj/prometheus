#pragma once

#include "stdafx.hpp"

class RandomNumberGenerator
{
private:
	uint64_t _state;

public:
	RandomNumberGenerator(uint64_t seed);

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
	glm::vec2 sample_gaussian_2d();
	glm::vec2 sample_aperature();
	uint sample_cdf(const std::vector<float>& cdf);

private:
	float _build_float(uint32_t u);
};