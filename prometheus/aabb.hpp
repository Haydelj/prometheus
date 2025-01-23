#pragma once
#include "stdafx.hpp"

class AABB
{
public:
	glm::vec3 min{ FLT_MAX};
	glm::vec3 max{-FLT_MAX};

public:
	AABB() {}

	static float cost() { return 1.0f; }

	void add(const AABB& other);
	void add(const glm::vec3& point);

	float surface_area() const;
	glm::vec3 centroid() const { return (min + max) * 0.5f; }
	uint longest_axis() const;
};