#include "aabb.hpp"

#if 0
//Rays/s: 1.26357e+07
float AABB::intersect(const Ray& ray, const Hit& hit) const
{
	float tmin = (min.x - ray.o.x) * ray.inv_d.x;
	float tmax = (max.x - ray.o.x) * ray.inv_d.x;

	if (tmin > tmax) { float temp = tmin; tmin = tmax; tmax = temp; }

	float tymin = (min.y - ray.o.y) * ray.inv_d.y;
	float tymax = (max.y - ray.o.y) * ray.inv_d.y;

	if (tymin > tymax) { float temp = tymin; tymin = tymax; tymax = temp; }

	if ((tmin > tymax) || (tymin > tmax)) return ray.t_max;
	if (tymin > tmin) tmin = tymin;
	if (tymax < tmax) tmax = tymax;

	float tzmin = (min.z - ray.o.z) * ray.inv_d.z;
	float tzmax = (max.z - ray.o.z) * ray.inv_d.z;

	if (tzmin > tzmax) { float temp = tzmin; tzmin = tzmax; tzmax = temp; }

	if ((tmin > tzmax) || (tzmin > tmax)) return ray.t_max;
	if (tzmin > tmin) tmin = tzmin;
	if (tzmax < tmax) tmax = tzmax;

	if (tmax < ray.t_min) return ray.t_max;

	return tmin;
}
#endif
#if 0
//Rays/s: 1.38376e+07
float AABB::intersect(const Ray& ray) const
{
	float tx0 = (min.x - ray.o.x) * ray.inv_d.x;
	float tx1 = (max.x - ray.o.x) * ray.inv_d.x;
	float tmin = fast_minf(tx0, tx1);
	float tmax = fast_maxf(tx0, tx1);

	float ty0 = (min.y - ray.o.y) * ray.inv_d.y;
	float ty1 = (max.y - ray.o.y) * ray.inv_d.y;
	float tymin = fast_minf(ty0, ty1);
	float tymax = fast_maxf(ty0, ty1);

	if ((tmin > tymax) || (tymin > tmax)) return ray.t_max;

	tmin = fast_maxf(tymin, tmin);
	tmax = fast_minf(tymax, tmax);

	float tz0 = (min.z - ray.o.z) * ray.inv_d.z;
	float tz1 = (max.z - ray.o.z) * ray.inv_d.z;
	float tzmin = fast_minf(tz0, tz1);
	float tzmax = fast_maxf(tz0, tz1);

	if ((tmin > tzmax) || (tzmin > tmax)) return ray.t_max;

	tmin = fast_maxf(tzmin, tmin);
	tmax = fast_minf(tzmax, tmax);

	if (tmax < ray.t_min) return ray.t_max;
	return tmin;
}
#endif
#if 0
//Rays/s: 1.13581e+07
float AABB::intersect(const Ray& ray, const Hit& hit) const
{
	glm::vec3 t0 = (min - ray.o) / ray.d;
	glm::vec3 t1 = (max - ray.o) / ray.d;

	glm::vec3 tminv = glm::min(t0, t1);
	glm::vec3 tmaxv = glm::max(t0, t1);

	float tmin = glm::max(glm::max(tminv.x, tminv.y), tminv.z);
	float tmax = glm::min(glm::min(tmaxv.x, tmaxv.y), tmaxv.z);

	if (tmin > tmax || tmax < ray.t_min) return ray.t_max;//no hit || behind
	return tmin;
}
#endif
#if 0
//Rays/s: 1.21877e+07
float AABB::intersect(const Ray& ray, const Hit& hit) const
{
	__m128 __min = _mm_loadu_ps(&min[0]);
	__m128 __max = _mm_loadu_ps(&max[0]);
	__m128 __ray_o = _mm_loadu_ps(&ray.o[0]);

	__m128 __ray_inv_d = _mm_loadu_ps(&ray.inv_d[0]);
	__m128 __t0 = _mm_mul_ps(_mm_sub_ps(__min, __ray_o), __ray_inv_d);
	__m128 __t1 = _mm_mul_ps(_mm_sub_ps(__max, __ray_o), __ray_inv_d);

	//__m128 __ray_d = _mm_loadu_ps(&ray.d[0]);
	//__m128 __t0 = _mm_div_ps(_mm_sub_ps(__min, __ray_o), __ray_d);
	//__m128 __t1 = _mm_div_ps(_mm_sub_ps(__max, __ray_o), __ray_d);

	__m128 __tmin = _mm_min_ps(__t0, __t1);
	__m128 __tmax = _mm_max_ps(__t0, __t1);

	float tmin = fast_maxf(fast_maxf(__tmin.m128_f32[0], __tmin.m128_f32[1]), __tmin.m128_f32[2]);
	float tmax = fast_minf(fast_minf(__tmax.m128_f32[0], __tmax.m128_f32[1]), __tmax.m128_f32[2]);

	if (tmin > tmax || tmax < ray.t_min)  return ray.t_max; //no hit || hit behind

	return tmin;
}
#endif

void AABB::add(const AABB& other)
{
	this->min = glm::min(this->min, other.min);
	this->max = glm::max(this->max, other.max);
}

void AABB::add(const glm::vec3 & point)
{
	this->min = glm::min(this->min, point);
	this->max = glm::max(this->max, point);
}

uint AABB::longest_axis() const
{
	uint axis = 0;
	float max_length = 0.0f;
	for (uint i = 0; i < 3; ++i)
	{
		float length = max[i] - min[i];
		if (length > max_length)
		{
			axis = i;
			max_length = length;
		}
	}
	return axis;
}

float AABB::surface_area() const
{
	float x = max.x - min.x;
	float y = max.y - min.y;
	float z = max.z - min.z;

	return (x * y + y * z + z * x) * 2.0f;
}

#define _REV_MM_SHUFFLE(a, b, c, d) (_MM_SHUFFLE(d, c, b, a))