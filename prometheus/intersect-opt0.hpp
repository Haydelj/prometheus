#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "aabb.hpp"
#include "triangle.hpp"
#include "bvh.hpp"
#include "mesh.hpp"

struct alignas(64) PackedBVHNode
{
	float min_x[4];
	float max_x[4];
	float min_y[4];
	float max_y[4];
	float min_z[4];
	float max_z[4];
	BVH::NodeData data[4];
};

inline void gen_packed_bvh_4(const BVH& bvh, std::vector<PackedBVHNode>& packed_nodes)
{
	size_t num_packed_nodes = 0;
	struct NodeSet
	{
		BVH::NodeData data;
		uint32_t      index;

		NodeSet() = default;
		NodeSet(BVH::NodeData data, uint32_t index) : data(data), index(index) {};
	};

	packed_nodes.clear();

	std::vector<NodeSet> stack; stack.reserve(96);
	stack.emplace_back(bvh.nodes[0].data, 0);
	packed_nodes.emplace_back();

	while (!stack.empty())
	{
		NodeSet current_set = stack.back();
		stack.pop_back();
		
		for (uint i = 0; i < 4; ++i)
		{
			PackedBVHNode& current_packed_node = packed_nodes[current_set.index];

			current_packed_node.min_x[i] = 0.0f;
			current_packed_node.max_x[i] = 0.0f;
			current_packed_node.min_y[i] = 0.0f;
			current_packed_node.max_y[i] = 0.0f;
			current_packed_node.min_z[i] = 0.0f;
			current_packed_node.max_z[i] = 0.0f;
			current_packed_node.data[i].fst_chld_ind = ~0u;
			current_packed_node.data[i].lst_chld_ofst = 0u;
			current_packed_node.data[i].is_leaf = 1;
		}

		for (uint i = 0; i <= current_set.data.lst_chld_ofst; ++i)
		{
			PackedBVHNode& current_packed_node = packed_nodes[current_set.index];

			uint index = current_set.data.fst_chld_ind + i;
			BVH::Node node = bvh.nodes[index];

			current_packed_node.min_x[i] = node.aabb.min.x;
			current_packed_node.max_x[i] = node.aabb.max.x;
			current_packed_node.min_y[i] = node.aabb.min.y;
			current_packed_node.max_y[i] = node.aabb.max.y;
			current_packed_node.min_z[i] = node.aabb.min.z;
			current_packed_node.max_z[i] = node.aabb.max.z;
			current_packed_node.data[i] = node.data;

			if (!node.data.is_leaf)
			{
				stack.emplace_back(node.data, packed_nodes.size());
				current_packed_node.data[i].fst_chld_ind = packed_nodes.size();
				packed_nodes.emplace_back();
			}
		}
	}
}

inline glm::vec4 __intersect(const Ray& ray, const glm::vec3& inv_d, const PackedBVHNode& node)
{
	//setup
	__m128 invd_x = _mm_set1_ps(inv_d.x);
	__m128 invd_y = _mm_set1_ps(inv_d.y);
	__m128 invd_z = _mm_set1_ps(inv_d.z);

	__m128 ray_o_x = _mm_set1_ps(ray.o.x);
	__m128 ray_o_y = _mm_set1_ps(ray.o.y);
	__m128 ray_o_z = _mm_set1_ps(ray.o.z);

	__m128 ray_t_min = _mm_set1_ps(ray.t_min);
	__m128 ray_t_max = _mm_set1_ps(ray.t_max);

	//intersect
	__m128 r0_x = _mm_mul_ps(_mm_sub_ps(_mm_load_ps(node.min_x), ray_o_x), invd_x);
	__m128 r1_x = _mm_mul_ps(_mm_sub_ps(_mm_load_ps(node.max_x), ray_o_x), invd_x);
	__m128 t_min_x = _mm_min_ps(r0_x, r1_x);
	__m128 t_max_x = _mm_max_ps(r0_x, r1_x);

	__m128 r0y = _mm_mul_ps(_mm_sub_ps(_mm_load_ps(node.min_y), ray_o_y), invd_y);
	__m128 r1y = _mm_mul_ps(_mm_sub_ps(_mm_load_ps(node.max_y), ray_o_y), invd_y);
	__m128 t_min_y = _mm_min_ps(r0y, r1y);
	__m128 t_max_y = _mm_max_ps(r0y, r1y);

	__m128 r0z = _mm_mul_ps(_mm_sub_ps(_mm_load_ps(node.min_z), ray_o_z), invd_z);
	__m128 r1z = _mm_mul_ps(_mm_sub_ps(_mm_load_ps(node.max_z), ray_o_z), invd_z);
	__m128 t_min_z = _mm_min_ps(r0z, r1z);
	__m128 t_max_z = _mm_max_ps(r0z, r1z);


	float t_min[4], t_max[4];
	_mm_store_ps(t_min, _mm_max_ps(_mm_max_ps(t_min_x, t_min_y), _mm_max_ps(t_min_z, ray_t_min)));
	_mm_store_ps(t_max, _mm_min_ps(_mm_min_ps(t_max_x, t_max_y), _mm_min_ps(t_max_z, ray_t_max)));

	for(uint i = 0; i < 4; ++i)
		if(t_min[i] > t_max[i] || isnan(t_min[i])) t_min[i] = ray.t_max;

	return {t_min[0], t_min[1], t_min[2], t_min[3]};
}

inline bool __intersect(const Ray& ray, const Mesh& mesh, uint index, Hit& hit)
{
	glm::uvec3 inds = mesh.vertex_indices[index];
	Triangle tri(mesh.vertices[inds[0]], mesh.vertices[inds[1]], mesh.vertices[inds[2]]);

	//Rays/s: 1.38376e+07
	glm::vec3 bc;
	bc[0] = glm::dot(glm::cross(tri.vrts[2] - tri.vrts[1], tri.vrts[1] - ray.o), ray.d);
	bc[1] = glm::dot(glm::cross(tri.vrts[0] - tri.vrts[2], tri.vrts[2] - ray.o), ray.d);
	bc[2] = glm::dot(glm::cross(tri.vrts[1] - tri.vrts[0], tri.vrts[0] - ray.o), ray.d);

	glm::vec3 gn = glm::cross(tri.vrts[1] - tri.vrts[0], tri.vrts[2] - tri.vrts[0]);
	float gn_dot_d = glm::dot(gn, ray.d);

	if (gn_dot_d > 0.0f) bc = -bc;
	if (bc[0] < 0.0f || bc[1] < 0.0f || bc[2] < 0.0f) return false;
	

	float t = glm::dot(gn, tri.vrts[0] - ray.o) / gn_dot_d;
	if (t < ray.t_min || t > hit.t || isnan(t)) return false;

	hit.t = t;
	hit.bc = glm::vec2(bc) / (bc[0] + bc[1] + bc[2]);
	hit.id = index;
	hit.ff = gn_dot_d <= 0.0f;
	return true;
}

inline bool __intersect(const Ray& ray, const std::vector<PackedBVHNode>& packed_nodes, const Mesh& mesh, Hit& hit)
{
	struct alignas(8) NodeStackEntry
	{
		float         hit_t;
		BVH::NodeData node_data;
		bool operator <(const NodeStackEntry& other) const { return hit_t < other.hit_t; }
	};

	uint node_stack_size = 1u; NodeStackEntry node_stack[3 * 128];
	node_stack[0].hit_t = ray.t_min;
	node_stack[0].node_data.fst_chld_ind = 0;
	node_stack[0].node_data.lst_chld_ofst = 3;
	node_stack[0].node_data.is_leaf = 0;

	glm::vec3 inv_d = 1.0f / ray.d;
	bool is_hit = false;
	do
	{
		NodeStackEntry current_entry = node_stack[--node_stack_size];
		if (current_entry.hit_t >= hit.t) break;
		if(current_entry.node_data.is_leaf)
		{
			for(uint i = 0; i <= current_entry.node_data.lst_chld_ofst; ++i)
				is_hit |= __intersect(ray, mesh, current_entry.node_data.fst_chld_ind + i, hit);
		}
		else
		{
			const PackedBVHNode& packed_node = packed_nodes[current_entry.node_data.fst_chld_ind];
			glm::vec4 t = __intersect(ray, inv_d, packed_node);

			for (uint i = 0; i <= current_entry.node_data.lst_chld_ofst; ++i)
			{
				if (t[i] < hit.t)
				{
					uint j = node_stack_size++;
					for (; j > 0; --j)
					{
						if (node_stack[j - 1].hit_t > t[i]) break;
						node_stack[j] = node_stack[j - 1];
					}

					node_stack[j].hit_t = t[i];
					node_stack[j].node_data = packed_node.data[i];
				}
			}
		}
	} 
	while(node_stack_size);

	return is_hit;
}
