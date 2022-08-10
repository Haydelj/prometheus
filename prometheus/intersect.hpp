#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "aabb.hpp"
#include "triangle.hpp"
#include "bvh.hpp"
#include "mesh.hpp"

#if 0
inline float intersect(const Ray& ray, const glm::vec3& inv_d, const AABB& aabb)
{
	float tx0 = (aabb.min.x - ray.o.x) * inv_d.x;
	float tx1 = (aabb.max.x - ray.o.x) * inv_d.x;
	float tmin = std::min(tx0, tx1);
	float tmax = std::max(tx0, tx1);

	float ty0 = (aabb.min.y - ray.o.y) * inv_d.y;
	float ty1 = (aabb.max.y - ray.o.y) * inv_d.y;
	float tymin = std::min(ty0, ty1);
	float tymax = std::max(ty0, ty1);

	if((tmin > tymax) || (tymin > tmax)) return ray.t_max;

	tmin = std::max(tymin, tmin);
	tmax = std::min(tymax, tmax);

	float tz0 = (aabb.min.z - ray.o.z) * inv_d.z;
	float tz1 = (aabb.max.z - ray.o.z) * inv_d.z;
	float tzmin = std::min(tz0, tz1);
	float tzmax = std::max(tz0, tz1);

	if((tmin > tzmax) || (tzmin > tmax)) return ray.t_max;

	tmin = std::max(tzmin, tmin);
	tmax = std::min(tzmax, tmax);

	if(tmax < ray.t_min) return ray.t_max;
	return tmin;
}
#else
inline float intersect(const Ray& ray, const glm::vec3& inv_d, const AABB& aabb)
{
	glm::vec3 r0 = (aabb.min - ray.o) * inv_d;
	glm::vec3 r1 = (aabb.max - ray.o) * inv_d;

	glm::vec3 min = glm::min(r0, r1);
	glm::vec3 max = glm::max(r1, r0);

	float t_min = glm::max(glm::max(min.x, min.y), glm::max(min.z, ray.t_min));
	float t_max = glm::min(glm::min(max.x, max.y), glm::min(max.z, ray.t_max));

	if (t_min > t_max) return ray.t_max;
	return t_min;
}
#endif


inline bool intersect(const Ray& ray, const Triangle& tri, uint index, Hit& hit)
{
	//Rays/s: 1.38376e+07
	glm::vec3 bc;
	bc[0] = glm::dot(glm::cross(tri.vrts[2] - tri.vrts[1], tri.vrts[1] - ray.o), ray.d);
	bc[1] = glm::dot(glm::cross(tri.vrts[0] - tri.vrts[2], tri.vrts[2] - ray.o), ray.d);
	bc[2] = glm::dot(glm::cross(tri.vrts[1] - tri.vrts[0], tri.vrts[0] - ray.o), ray.d);

	glm::vec3 gn = glm::cross(tri.vrts[1] - tri.vrts[0], tri.vrts[2] - tri.vrts[0]);
	float gn_dot_d = glm::dot(gn, ray.d);

	if(gn_dot_d > 0.0f) bc = -bc;
	if(bc[0] < 0.0f || bc[1] < 0.0f || bc[2] < 0.0f) return false;

	float t = glm::dot(gn, tri.vrts[0] - ray.o) / gn_dot_d;
	if(t < ray.t_min || t > hit.t) return false;

	hit.t = t;
	hit.bc = glm::vec2(bc) / (bc[0] + bc[1] + bc[2]);
	hit.id = index;
	hit.ff = gn_dot_d <= 0.0f;
	return true;
}

inline bool intersect(const Ray& ray, const Mesh& mesh, uint index, Hit& hit)
{
	glm::uvec3 inds = mesh.vertex_indices[index];
	Triangle tri(mesh.vertices[inds[0]], mesh.vertices[inds[1]], mesh.vertices[inds[2]]);
	return intersect(ray, tri, index, hit);
}

inline bool intersect(const Ray& ray, const BVH& bvh, const Mesh& mesh, Hit& hit)
{
	glm::vec3 inv_d = 1.0f / ray.d;

	constexpr uint stack_size = 64;

	struct NodeStackEntry
	{
		float         hit_t;
		BVH::NodeData node_data;

		bool operator <(const NodeStackEntry& other) const { return hit_t < other.hit_t; }
	};

	uint node_stack_size = 1u; NodeStackEntry node_stack[stack_size];
	node_stack[0].hit_t = intersect(ray, inv_d, bvh.nodes[0].aabb);
	node_stack[0].node_data = bvh.nodes[0].data;
	if(node_stack[0].hit_t >= hit.t) return false;

	bool is_hit = false;
	while(node_stack_size > 0u)
	{
		NodeStackEntry current_entry = node_stack[--node_stack_size];
		if(!current_entry.node_data.is_leaf)
		{
			uint num_hits = 0;
			NodeStackEntry unsorted[BVH_FACTOR];
		#if 1
			for(uint8_t i = 0; i < BVH_FACTOR; ++i) unsorted[i].hit_t = -FLT_MAX;
			for(uint8_t i = 0; i <= current_entry.node_data.lst_chld_ofst; ++i)
			{
				BVH::Node node = bvh.nodes[current_entry.node_data.fst_chld_ind + i];
				float t = intersect(ray, inv_d, node.aabb);
				if(t < hit.t)
				{
					unsorted[i].node_data = node.data;
					unsorted[i].hit_t = t;
					++num_hits;
				}
			}
		#else
			{
				Node2 node2 = _nodes2[node_data.fst_chld_ind];
				glm::vec2 ts = node2.aabb.intersect(ray);
				for(uint8_t i = 0; i < BVH_FACTOR; ++i)
				{
					unsorted[i].hit_t = -FLT_MAX;
					if(ts[i] < hit.t)
					{
						unsorted[i].hit_t = ++ts[i];
						unsorted[i].node_data = node2.nodes[i].data;
						num_hits++;
					}
				}
			}
		#endif
		#if BVH_FACTOR == 2
			_fast_sort2<false>(unsorted, &node_stack[node_stack_size]);
		#elif BVH_FACTOR == 4
			_fast_sort4<false>(unsorted, &node_stack[node_stack_size]);
		#endif
			node_stack_size += num_hits;
		}
		else
		{
			for(uint i = 0; i <= current_entry.node_data.lst_chld_ofst; ++i)
				is_hit |= intersect(ray, mesh, current_entry.node_data.fst_chld_ind + i, hit);
		}
	}

	return is_hit;
}
