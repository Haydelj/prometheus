#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "aabb.hpp"
#include "triangle.hpp"
#include "bvh.hpp"
#include "mesh.hpp"

#if 0
struct alignas(64) PackedBVHNode
{
	float min_max_x[8];
	float min_max_y[4];
	float min_max_z[8];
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

	while(!stack.empty())
	{
		NodeSet current_set = stack.back();
		stack.pop_back();

		for(uint i = 0; i < 4; ++i)
		{
			PackedBVHNode& current_packed_node = packed_nodes[current_set.index];

			current_packed_node.min_max_x[2 * i + 0] = 0.0f;
			current_packed_node.min_max_x[2 * i + 1] = 0.0f;
			current_packed_node.min_max_y[2 * i + 0] = 0.0f;
			current_packed_node.min_max_y[2 * i + 1] = 0.0f;
			current_packed_node.min_max_z[2 * i + 0] = 0.0f;
			current_packed_node.min_max_z[2 * i + 1] = 0.0f;
			current_packed_node.data[i].fst_chld_ind = ~0u;
			current_packed_node.data[i].lst_chld_ofst = 0u;
			current_packed_node.data[i].is_leaf = 1;
		}

		for(uint i = 0; i <= current_set.data.lst_chld_ofst; ++i)
		{
			PackedBVHNode& current_packed_node = packed_nodes[current_set.index];

			uint index = current_set.data.fst_chld_ind + i;
			BVH::Node node = bvh.nodes[index];

			//interleave min and negative max
			current_packed_node.min_max_x[2 * i + 0] =  node.aabb.min.x;
			current_packed_node.min_max_x[2 * i + 1] = -node.aabb.max.x;
			current_packed_node.min_max_y[2 * i + 0] =  node.aabb.min.y;
			current_packed_node.min_max_y[2 * i + 1] = -node.aabb.max.y;
			current_packed_node.min_max_z[2 * i + 0] =  node.aabb.min.z;
			current_packed_node.min_max_z[2 * i + 1] = -node.aabb.max.z;
			current_packed_node.data[i] = node.data;

			if(!node.data.is_leaf)
			{
				stack.emplace_back(node.data, packed_nodes.size());
				current_packed_node.data[i].fst_chld_ind = packed_nodes.size();
				packed_nodes.emplace_back();
			}
		}
	}
}

inline void __intersect(const glm::vec3& ood, const glm::vec3& rcpd, float t_min, float t_max, const PackedBVHNode& node, float* t_out)
{
	//setup
	__m256 rcpd_x = _mm256_set1_ps(rcpd.x);
	__m256 rcpd_y = _mm256_set1_ps(rcpd.y);
	__m256 rcpd_z = _mm256_set1_ps(rcpd.z);

	__m256 ood_x = _mm256_set1_ps(ood.x);
	__m256 ood_y = _mm256_set1_ps(ood.y);
	__m256 ood_z = _mm256_set1_ps(ood.z);

	__m256 ray_t_min = _mm256_set1_ps(t_min);
	__m256 ray_t_max = _mm256_set1_ps(t_max);

	__m256 _half_neg = 

	//intersect
	__m256 r_x = _mm256_fmsub_ps(_mm256_load_ps(node.min_max_x), rcpd_x, ood_x);
	__m256 r_y = _mm256_fmsub_ps(_mm256_load_ps(node.min_max_y), rcpd_y, ood_y);
	__m256 r_z = _mm256_fmsub_ps(_mm256_load_ps(node.min_max_z), rcpd_z, ood_z);

	nr_x = _mm256_xor_ps(v, _mm256_set_ps(-0.0, -0.0, -0.0, -0.0));

	r_x = 
	r_x = _mm256_min_ps(_mm256_shuffle_ps(r_x, r_x, 0b00'10'11'00'01));


	float _t[8];
	_mm256_store_ps(_t,  _mm256_max_ps(_mm256_max_ps(_mm256_min_ps, _mm256_min_ps(r0_y, r1_y)), _mm256_max_ps(_mm256_min_ps(r0_z, r1_z), ray_t_min)));
	_mm_store_ps(_t_max, _mm256_min_ps(_mm256_min_ps(_mm256_max_ps(r0_x, r1_x), _mm256_max_ps(r0_y, r1_y)), _mm256_min_ps(_mm256_max_ps(r0_z, r1_z), ray_t_max)));

	for(uint i = 0; i < 4; ++i)
		if(t_out[i] > _t_max[i] || isnan(t_out[i])) t_out[i] = t_max;
}
#else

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

	while(!stack.empty())
	{
		NodeSet current_set = stack.back();
		stack.pop_back();

		for(uint i = 0; i < 4; ++i)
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

		for(uint i = 0; i <= current_set.data.lst_chld_ofst; ++i)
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

			if(!node.data.is_leaf)
			{
				stack.emplace_back(node.data, packed_nodes.size());
				current_packed_node.data[i].fst_chld_ind = packed_nodes.size();
				packed_nodes.emplace_back();
			}
		}
	}
}

inline void __intersect(const glm::vec3& ood, const glm::vec3& rcpd, float t_min, float t_max, const PackedBVHNode& node, float* t_out)
{
	//setup
	__m128 rcpd_x = _mm_set1_ps(rcpd.x);
	__m128 rcpd_y = _mm_set1_ps(rcpd.y);
	__m128 rcpd_z = _mm_set1_ps(rcpd.z);

	__m128 ood_x = _mm_set1_ps(ood.x);
	__m128 ood_y = _mm_set1_ps(ood.y);
	__m128 ood_z = _mm_set1_ps(ood.z);

	__m128 ray_t_min = _mm_set1_ps(t_min);
	__m128 ray_t_max = _mm_set1_ps(t_max);

	//intersect
	__m128 r0_x = _mm_fmsub_ps(_mm_load_ps(node.min_x), rcpd_x, ood_x);
	__m128 r1_x = _mm_fmsub_ps(_mm_load_ps(node.max_x), rcpd_x, ood_x);
	__m128 r0_y = _mm_fmsub_ps(_mm_load_ps(node.min_y), rcpd_y, ood_y);
	__m128 r1_y = _mm_fmsub_ps(_mm_load_ps(node.max_y), rcpd_y, ood_y);
	__m128 r0_z = _mm_fmsub_ps(_mm_load_ps(node.min_z), rcpd_z, ood_z);
	__m128 r1_z = _mm_fmsub_ps(_mm_load_ps(node.max_z), rcpd_z, ood_z);

	float _t_max[4];
	_mm_store_ps(t_out,  _mm_max_ps(_mm_max_ps(_mm_min_ps(r0_x, r1_x), _mm_min_ps(r0_y, r1_y)), _mm_max_ps(_mm_min_ps(r0_z, r1_z), ray_t_min)));
	_mm_store_ps(_t_max, _mm_min_ps(_mm_min_ps(_mm_max_ps(r0_x, r1_x), _mm_max_ps(r0_y, r1_y)), _mm_min_ps(_mm_max_ps(r0_z, r1_z), ray_t_max)));

	for(uint i = 0; i < 4; ++i)
		if(t_out[i] > _t_max[i] || isnan(t_out[i])) t_out[i] = t_max;
}
#endif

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
	struct NodeStackEntry
	{
		union
		{
			struct
			{
				float         hit_t;
				BVH::NodeData node_data;
			};
			uint64_t _u64;
		};
		bool operator <(const NodeStackEntry& other) const { return hit_t < other.hit_t; }
	};

	uint node_stack_size = 1u; NodeStackEntry node_stack[3 * 128];
	node_stack[0].hit_t = ray.t_min;
	node_stack[0].node_data.fst_chld_ind = 0;
	node_stack[0].node_data.lst_chld_ofst = 3;
	node_stack[0].node_data.is_leaf = 0;

	glm::vec3 rcpd = 1.0f / ray.d;
	glm::vec3 ood = ray.o / ray.d;

	bool is_hit = false;
	do
	{
		NodeStackEntry current_entry = node_stack[--node_stack_size];
		if (current_entry.hit_t >= hit.t) return is_hit;
		if(current_entry.node_data.is_leaf)
		{
			for(uint i = 0; i <= current_entry.node_data.lst_chld_ofst; ++i)
				is_hit |= __intersect(ray, mesh, current_entry.node_data.fst_chld_ind + i, hit);
		}
		else
		{
			const PackedBVHNode& packed_node = packed_nodes[current_entry.node_data.fst_chld_ind];
			float t[4]; __intersect(ood, rcpd, ray.t_min, ray.t_max, packed_node, t);
			for (uint i = 0; i <= current_entry.node_data.lst_chld_ofst; ++i)
			{
				if (t[i] < hit.t)
				{
					uint j = node_stack_size++;
					for (; j > 0; --j)
					{
						if (node_stack[j - 1].hit_t > t[i]) break;
						node_stack[j]._u64 = node_stack[j - 1]._u64;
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
