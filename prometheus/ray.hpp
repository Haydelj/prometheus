#pragma once
#include "stdafx.hpp"

struct Ray
{
	glm::vec3 o;
	float t_min;
	glm::vec3 d;
	float t_max;
};

struct Hit
{
	float t;
	glm::vec2 bc;
	uint  id : 31;
	uint  ff : 1;

	//debug
	uint steps;
};