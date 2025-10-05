#pragma once
#include "stdafx.hpp"

#include "aabb.hpp"

class Triangle
{
public:
	glm::vec3 vrts[3]{glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f)};

public:
	Triangle() = default;
	Triangle(const glm::vec3& v0, const glm::vec3& v1, const glm::vec3& v2)
	{
		this->vrts[0] = v0;
		this->vrts[1] = v1;
		this->vrts[2] = v2;
	}

	static float cost() {return 4.0f;}

	AABB aabb() const;
	float area() const { return glm::length(glm::cross(vrts[1] - vrts[0], vrts[2] - vrts[0])) / 2.0f; }
	glm::vec3 gn() const
	{
		const glm::vec3 e0 = vrts[2] - vrts[1];
		const glm::vec3 e1 = vrts[0] - vrts[2];
		return glm::normalize(glm::cross(e0, e1));
	}
};

