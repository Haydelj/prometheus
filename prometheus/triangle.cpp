#include "triangle.hpp"

/*
bool Triangle::intersect(const Ray& ray, Hit& hit) const
{
#if 0
	//Rays/s: 1.34897e+07
	glm::vec3 gn = glm::cross(vrts[1] - vrts[0], vrts[2] - vrts[0]);
	
	float gn_dot_d = glm::dot(gn, ray.d);
	float t = glm::dot(gn, vrts[0] - ray.o) / gn_dot_d;
	
	if(t > T_MIN && t < hit.t)
	{
		glm::vec3 hit_pos = t * ray.d + ray.o;
		glm::vec2 vs2d[3], hp2d;
		float abs_gnx = abs(gn.x), abs_gny = abs(gn.y), abs_gnz = abs(gn.z);
		if(abs_gnx > abs_gny && abs_gnx > abs_gnz)
		{
			vs2d[0] = glm::vec2(vrts[0].y, vrts[0].z);
			vs2d[1] = glm::vec2(vrts[1].y, vrts[1].z);
			vs2d[2] = glm::vec2(vrts[2].y, vrts[2].z);
			hp2d = glm::vec2(hit_pos.y, hit_pos.z);
		}
		else if(abs_gny > abs_gnz)
		{
			vs2d[0] = glm::vec2(vrts[0].x, vrts[0].z);
			vs2d[1] = glm::vec2(vrts[1].x, vrts[1].z);
			vs2d[2] = glm::vec2(vrts[2].x, vrts[2].z);
			hp2d = glm::vec2(hit_pos.x, hit_pos.z);
		}
		else
		{
			vs2d[0] = glm::vec2(vrts[0].x, vrts[0].y);
			vs2d[1] = glm::vec2(vrts[1].x, vrts[1].y);
			vs2d[2] = glm::vec2(vrts[2].x, vrts[2].y);
			hp2d = glm::vec2(hit_pos.x, hit_pos.y);
		}
	
		float a = cross(vs2d[1] - vs2d[0], vs2d[2] - vs2d[0]);
		glm::vec3 bary_coords;
		bary_coords[0] = cross(vs2d[1] - hp2d, vs2d[2] - hp2d) / a;
		bary_coords[1] = cross(vs2d[2] - hp2d, vs2d[0] - hp2d) / a;
		bary_coords[2] = cross(vs2d[0] - hp2d, vs2d[1] - hp2d) / a;
	
		if(bary_coords[0] >= 0.0f && bary_coords[1] >= 0.0f && bary_coords[2] >= 0.0f)
		{
			hit.t = t;
			hit.st = bary_coords;
			hit.front_face = (gn_dot_d < 0.0f);
			hit.normal = glm::normalize(hit.front_face ? gn : -gn);
			return true;
		}
	}
	return false;
#else
	//Rays/s: 1.38376e+07
	glm::vec3 bc;
	bc[0] = glm::dot(glm::cross(vrts[2] - vrts[1], vrts[1] - ray.o), ray.d);
	bc[1] = glm::dot(glm::cross(vrts[0] - vrts[2], vrts[2] - ray.o), ray.d);
	bc[2] = glm::dot(glm::cross(vrts[1] - vrts[0], vrts[0] - ray.o), ray.d);

	glm::vec3 gn = glm::cross(vrts[1] - vrts[0], vrts[2] - vrts[0]);
	float gn_dot_d = glm::dot(gn, ray.d);

	if(gn_dot_d > 0.0f) bc = -bc;
	if(bc[0] < 0.0f || bc[1] < 0.0f || bc[2] < 0.0f) return false;

	float t = glm::dot(gn, vrts[0] - ray.o) / gn_dot_d;

	if(t < ray.t_min || t > hit.t) return false;

	bc /= (bc[0] + bc[1] + bc[2]);

	hit.t = t;
	hit.st = glm::vec2(bc);
	hit.front_face = gn_dot_d <= 0.0f;
	hit.normal = glm::normalize(hit.front_face ? gn : -gn);
	return true;
#endif
}
*/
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