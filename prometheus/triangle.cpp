#include "triangle.hpp"

AABB Triangle::aabb() const
{
	AABB aabb;
	for(uint i = 0; i < 3; ++i)
	{
		aabb.min = glm::min(aabb.min, vrts[i]);
		aabb.max = glm::max(aabb.max, vrts[i]);
	}
	return aabb;
}