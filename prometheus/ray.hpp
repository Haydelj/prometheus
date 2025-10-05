#pragma once
#include "stdafx.hpp"

const static float T_MIN = 1.0f / 1024.0f;
const static float T_MAX = 1024.0f * 1024.0f;

struct Ray
{
	glm::vec3 o{0.0f};
	float t_min{T_MIN};
	glm::vec3 d{0.0f};
	float t_max{T_MAX};
	Ray() = default;
	Ray(const glm::vec3& o, const glm::vec3& d) : o(o), d(d) {}
};

struct Hit
{
	float t{T_MAX};
	uint id{~0u};
	glm::vec2 bc{0.0f};
	uint8_t ff{0};
	glm::vec3 gn{0.0f};
	
	Hit() = default;
	Hit(Ray ray) : t(ray.t_max) {};
};