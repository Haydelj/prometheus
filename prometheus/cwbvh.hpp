#pragma once

#include "stdafx.hpp"
#include "ray.hpp"
#include "mesh.hpp"
#include "bvh.hpp"

enum Flags
{
	CULL_BACK = 1 << 0,
	CULL_FRONT = 1 << 1,
	ACCEPT_FIRST = 1 << 2
};

static float f32_to_bf24(float f)
{
	uint u = *(uint*)&f;
	if(f < 0) u += 255;
	u &= 0xffffff00;
	return *(float*)&u;
}

union float32_bf
{
	struct
	{
		uint32_t mantisa : 23;
		uint32_t exp : 8;
		uint32_t sign : 1;
	};
	float f32;
	uint32_t u32;

	float32_bf(uint32_t u) : u32(u) {}
	float32_bf(float f) : f32(f) {}
	float32_bf(uint8_t sign, uint8_t exp, uint32_t mantisa) : sign(sign), exp(exp), mantisa(mantisa) {}
};

class CWBVH
{
public:
	const static uint WIDTH = 8;

	struct alignas(64) Node
	{
		union
		{
			struct
			{
				uint32_t is_int : 1;  //node type
				uint32_t : 31; //base offset in node array
			};
			struct
			{
				//Interior Node
				uint32_t : 1;
				uint32_t width : 3;
				uint32_t base_index : 28;
				struct
				{
					uint32_t exp : 8;
					uint32_t anchor : 24;
				}exts[3];
				uint8_t min_x[WIDTH];
				uint8_t max_x[WIDTH];
				uint8_t min_y[WIDTH];
				uint8_t max_y[WIDTH];
				uint8_t min_z[WIDTH];
				uint8_t max_z[WIDTH];
			};
			struct
			{
				uint32_t : 1;
				uint32_t prim_id : 31;
				uint8_t prim_cnt;
				uint8_t inds[6];
				glm::vec3 vrts[4];
			};
		};

		Node() {};
	};

	std::vector<Node> nodes;

public:
	CWBVH() = default;
	CWBVH(Mesh& mesh, const char* cache_path = "")
	{
		BVH::BuildArgs args;
		args.cache_path = cache_path;
		args.width = WIDTH;
		args.build_method = BVH::SAH;
		args.max_prims = BVH::PAIR;
		args.leaf_cost = BVH::CONSTANT;
		args.collapse_method = BVH::DYNAMIC;

		BVH bvh(mesh, args);

		printf("HECWBVH%d: Building\n", WIDTH);

		std::vector<uint> assignments(bvh.nodes.size(), ~0u);
		assignments[0] = 0; //assign the bvh root node to the compressed root node
		nodes.emplace_back();

		uint last = ~0u;
		for(uint i = 0; i < bvh.nodes.size(); ++i)
		{
			const BVH::Node& bvh_node = bvh.nodes[i];
			if(bvh_node.ptr.raw == last) continue;
			last = bvh_node.ptr.raw;

			if(bvh_node.ptr.is_int)
			{
				const BVH::Node* children = &bvh.nodes[bvh_node.ptr.child_idx];
				uint* child_assignments = &assignments[bvh_node.ptr.child_idx];

				uint last_ptr = ~0u;
				for(uint j = 0; j < bvh_node.ptr.child_cnt; ++j)
				{
					if(children[j].ptr.raw == last_ptr)
					{
						child_assignments[j] = child_assignments[j - 1];
						continue;
					}

					child_assignments[j] = nodes.size();
					nodes.back().is_int = children[j].ptr.is_int;
					nodes.emplace_back();
					last_ptr = children[j].ptr.raw;
				}

				if(!compress(children, child_assignments, bvh_node.ptr.child_cnt, nodes[assignments[i]]))
					printf("Error could not compress %d\n", i);
			}
			else
			{
				if(!compress(mesh, bvh_node.ptr.prim_idx, bvh_node.ptr.prim_cnt, nodes[assignments[i]]))
					printf("Error could not compress %d\n", i);
			}
		}

		uint total_internal = 0, total_leaf = 0, total_tris = 0;
		for(uint i = 0; i < nodes.size(); ++i)
		{
			if(nodes[i].is_int)
			{
				total_internal++;
			}
			else
			{
				total_tris += nodes[i].prim_cnt;
				total_leaf++;
			}
		}

		size_t internal_size = sizeof(Node) * total_internal;
		size_t leaf_size = sizeof(Node) * total_leaf;
		size_t total_size = internal_size + leaf_size;
		printf("HECWBVH%d: Node Size:  %6.1f MiB (%4.1f B/tri)\n", WIDTH, (float)internal_size / (1 << 20), (float)internal_size / total_tris);
		printf("HECWBVH%d: Leaf Size:  %6.1f MiB (%4.1f B/tri)\n", WIDTH, (float)leaf_size / (1 << 20), (float)leaf_size / total_tris);
		printf("HECWBVH%d: Total Size: %6.1f MiB (%4.1f B/tri)\n", WIDTH, (float)total_size / (1 << 20), (float)total_size / total_tris);
	}

	static bool compress(const BVH::Node* nodes, const uint* indices, uint node_cnt, CWBVH::Node& cwnode)
	{
		AABB aabb;
		for(uint i = 0; i < node_cnt; ++i)
			aabb.add(nodes[i].aabb);

		glm::vec3 p = glm::vec3(f32_to_bf24(aabb.min.x), f32_to_bf24(aabb.min.y), f32_to_bf24(aabb.min.z));

		constexpr float denom = 1.0f / 255;
		float32_bf bfe0((aabb.max.x - p.x) * denom);
		float32_bf bfe1((aabb.max.y - p.y) * denom);
		float32_bf bfe2((aabb.max.z - p.z) * denom);
		if(bfe0.mantisa != 0) bfe0.mantisa = 0, bfe0.exp++;
		if(bfe1.mantisa != 0) bfe1.mantisa = 0, bfe1.exp++;
		if(bfe2.mantisa != 0) bfe2.mantisa = 0, bfe2.exp++;

		cwnode.exts[0].anchor = as_u32(p[0]) >> 8;
		cwnode.exts[1].anchor = as_u32(p[1]) >> 8;
		cwnode.exts[2].anchor = as_u32(p[2]) >> 8;
		cwnode.exts[0].exp = bfe0.exp;
		cwnode.exts[1].exp = bfe1.exp;
		cwnode.exts[2].exp = bfe2.exp;

		cwnode.is_int = 1;
		cwnode.width = node_cnt - 1;
		cwnode.base_index = indices[0];

		uint i = 0, last_ptr = cwnode.base_index;
		const glm::vec3 one_over_e(1.0f / bfe0.f32, 1.0f / bfe1.f32, 1.0f / bfe2.f32);
		for(; i < node_cnt; ++i)
		{
			cwnode.min_x[i] = floorf((nodes[i].aabb.min.x - p.x) * one_over_e.x);
			cwnode.min_y[i] = floorf((nodes[i].aabb.min.y - p.y) * one_over_e.y);
			cwnode.min_z[i] = floorf((nodes[i].aabb.min.z - p.z) * one_over_e.z);
			cwnode.max_x[i] = ceilf((nodes[i].aabb.max.x - p.x) * one_over_e.x);
			cwnode.max_y[i] = ceilf((nodes[i].aabb.max.y - p.y) * one_over_e.y);
			cwnode.max_z[i] = ceilf((nodes[i].aabb.max.z - p.z) * one_over_e.z);
		}
		for(; i < WIDTH; ++i)
		{
			cwnode.min_x[i] = 255;
			cwnode.min_y[i] = 255;
			cwnode.min_z[i] = 255;
			cwnode.max_x[i] = 0;
			cwnode.max_y[i] = 0;
			cwnode.max_z[i] = 0;
			continue;
		}
		return true;
	}

	static bool compress(const Mesh& mesh, uint prim_idx, uint prim_cnt, CWBVH::Node& cwnode)
	{
		if(prim_cnt > 2) return false;

		glm::uvec3 index_buffer[2];
		for(uint i = 0; i < prim_cnt; ++i)
			index_buffer[i] = mesh.vertex_indices[prim_idx + i];

		uint num_vrts = 0;
		glm::vec3 vertex_buffer[4];
		std::map<uint, uint> vertex_map;
		for(uint i = 0; i < prim_cnt; ++i)
		{
			for(uint j = 0; j < 3; ++j)
			{
				uint vertex_index = index_buffer[i][j];
				if(!vertex_map.count(vertex_index) > 0)
				{
					if(num_vrts >= 4) return false;
					vertex_map[vertex_index] = num_vrts;
					vertex_buffer[num_vrts] = mesh.vertices[vertex_index];
					num_vrts++;
				}
				index_buffer[i][j] = vertex_map[vertex_index];
			}
		}

		for(uint i = 0; i < prim_cnt; ++i)
		{
			cwnode.inds[i * 3 + 0] = index_buffer[i][0];
			cwnode.inds[i * 3 + 1] = index_buffer[i][1];
			cwnode.inds[i * 3 + 2] = index_buffer[i][2];
		}

		for(uint i = 0; i < num_vrts; ++i)
			cwnode.vrts[i] = vertex_buffer[i];

		cwnode.is_int = 0;
		cwnode.prim_id = prim_idx;
		cwnode.prim_cnt = prim_cnt;

		return true;
	}
};

inline bool intersect(const Triangle& tri, const Ray& ray, Hit& hit, uint flags) noexcept
{
#if 0
	const glm::vec3 e0 = tri.vrts[2] - tri.vrts[1];
	const glm::vec3 e1 = tri.vrts[0] - tri.vrts[2];
	const glm::vec3 e2 = tri.vrts[1] - tri.vrts[0];

	glm::vec3 gn = glm::cross(e0, e1);
	float gn_dot_d = glm::dot(gn, ray.d);
	if((abs(gn_dot_d) < 1.0e-6f) || ((flags & CULL_BACK) && gn_dot_d > 0.0f) || ((flags & CULL_FRONT) && gn_dot_d < 0.0f)) return false;

	glm::vec3 bc;
	glm::vec3 d = (gn_dot_d > 0.0f) ? -ray.d : ray.d;
	bc[0] = glm::dot(glm::cross(e0, tri.vrts[1] - ray.o), d);
	bc[1] = glm::dot(glm::cross(e1, tri.vrts[2] - ray.o), d);
	bc[2] = glm::dot(glm::cross(e2, tri.vrts[0] - ray.o), d);

	if((bc[0] < 0.0f) || (bc[1] < 0.0f) || (bc[2] < 0.0f)) return false;

	float t = glm::dot(gn, tri.vrts[0] - ray.o) / gn_dot_d;
	if(t <= ray.t_min || t >= hit.t) return false;

	hit.t = t;
	hit.bc = glm::vec2(bc) / (bc[0] + bc[1] + bc[2]);
	hit.ff = gn_dot_d <= 0.0f;
	hit.gn = glm::normalize(hit.ff ? gn : -gn);
	return true;
#else
	glm::vec3 e0 = tri.vrts[2] - tri.vrts[1];
	glm::vec3 e1 = tri.vrts[0] - tri.vrts[2];
	glm::vec3 r1 = glm::cross(e0, ray.d);
	float det = glm::dot(e1, r1);
	if((abs(det) < 1.0e-6f) || ((flags & CULL_BACK) && det < 0.0f) || ((flags & CULL_FRONT) && det > 0.0f)) return false;
	float rcp_det = 1.0f / det;


	glm::vec3 s = ray.o - tri.vrts[2]; 
	float b0 = glm::dot(s, r1) * rcp_det;
	if(b0 < 0.0f || b0 > 1.0f) return false;

	glm::vec3 r2 = glm::cross(s, e1);
	float b1 = glm::dot(ray.d, r2) * rcp_det;
	if(b1 < 0.0f || (b1 + b0) > 1.0f) return false;

	float t = -glm::dot(e0, r2) * rcp_det;
	if(t < ray.t_min || t >= hit.t) return false;

	glm::vec3 gn = glm::normalize(glm::cross(e0, e1));
	hit.ff = det > 0.0f;
	hit.gn = hit.ff ? gn : -gn;
	hit.bc = glm::vec2(b0, b1);
	hit.t = t;
	return true;
#endif
}

inline static __m256 intersect(const CWBVH::Node& node, const glm::vec3& ood, const glm::vec3& rcpd, float t_min, float t_max) noexcept
{
	__m256 px = _mm256_set1_ps(as_f32(node.exts[0].anchor << 8));
	__m256 py = _mm256_set1_ps(as_f32(node.exts[1].anchor << 8));
	__m256 pz = _mm256_set1_ps(as_f32(node.exts[2].anchor << 8));
	__m256 ex = _mm256_set1_ps(as_f32(node.exts[0].exp << 23));
	__m256 ey = _mm256_set1_ps(as_f32(node.exts[1].exp << 23));
	__m256 ez = _mm256_set1_ps(as_f32(node.exts[2].exp << 23));

	__m256 min_x = _mm256_fmadd_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_mm_loadu_si64(node.min_x))), ex, px);
	__m256 max_x = _mm256_fmadd_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_mm_loadu_si64(node.max_x))), ex, px);
	__m256 min_y = _mm256_fmadd_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_mm_loadu_si64(node.min_y))), ey, py);
	__m256 max_y = _mm256_fmadd_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_mm_loadu_si64(node.max_y))), ey, py);
	__m256 min_z = _mm256_fmadd_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_mm_loadu_si64(node.min_z))), ez, pz);
	__m256 max_z = _mm256_fmadd_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_mm_loadu_si64(node.max_z))), ez, pz);

	__m256 rcpd_x = _mm256_set1_ps(rcpd.x);
	__m256 rcpd_y = _mm256_set1_ps(rcpd.y);
	__m256 rcpd_z = _mm256_set1_ps(rcpd.z);
	__m256 ood_x = _mm256_set1_ps(ood.x);
	__m256 ood_y = _mm256_set1_ps(ood.y);
	__m256 ood_z = _mm256_set1_ps(ood.z);

	__m256 r0_x = _mm256_fmsub_ps(min_x, rcpd_x, ood_x);
	__m256 r1_x = _mm256_fmsub_ps(max_x, rcpd_x, ood_x);
	__m256 r0_y = _mm256_fmsub_ps(min_y, rcpd_y, ood_y);
	__m256 r1_y = _mm256_fmsub_ps(max_y, rcpd_y, ood_y);
	__m256 r0_z = _mm256_fmsub_ps(min_z, rcpd_z, ood_z);
	__m256 r1_z = _mm256_fmsub_ps(max_z, rcpd_z, ood_z);

	__m256 ray_t_min = _mm256_set1_ps(t_min);
	__m256 ray_t_max = _mm256_set1_ps(t_max);

	__m256 hit_t =     _mm256_max_ps(_mm256_max_ps(_mm256_min_ps(r0_x, r1_x), _mm256_min_ps(r0_y, r1_y)), _mm256_max_ps(_mm256_min_ps(r0_z, r1_z), ray_t_min));
	__m256 hit_t_max = _mm256_min_ps(_mm256_min_ps(_mm256_max_ps(r0_x, r1_x), _mm256_max_ps(r0_y, r1_y)), _mm256_min_ps(_mm256_max_ps(r0_z, r1_z), ray_t_max));
	__m256 hit_mask =  _mm256_cmp_ps(hit_t, hit_t_max, _CMP_GT_OQ);
	hit_t = _mm256_blendv_ps(hit_t, ray_t_max, hit_mask);
	return hit_t;
}

inline bool intersect(const CWBVH& bvh, const Ray& ray, Hit& hit, uint flags = 0)
{
	struct NodeStackEntry
	{
		union
		{
			struct
			{
				float hit_t;
				uint  index;
			};
			uint64_t _u64;
		};
		bool operator <(const NodeStackEntry& other) const { return hit_t < other.hit_t; }
	};

	uint node_stack_size = 1u; NodeStackEntry node_stack[1024];
	node_stack[0].hit_t = ray.t_min;
	node_stack[0].index = 0;

	glm::vec3 rcpd = 1.0f / ray.d;
	glm::vec3 ood = ray.o / ray.d;

	bool is_hit = false;
	do
	{
		NodeStackEntry current_entry = node_stack[--node_stack_size];
		if(current_entry.hit_t >= hit.t) continue;

		const CWBVH::Node node = bvh.nodes[current_entry.index];
		if(node.is_int)
		{
			const uint insert_depth = node_stack_size;

			__m256 t = intersect(node, ood, rcpd, ray.t_min, ray.t_max);
			for(uint i = 0; i <= node.width; ++i)
			{
				float t_i = t.m256_f32[i];
				if(t_i >= hit.t) continue;

				uint j = node_stack_size++;
				for(; j > insert_depth; --j)
				{
					if(node_stack[j - 1].hit_t >= t_i) break;
					node_stack[j]._u64 = node_stack[j - 1]._u64;
				}

				node_stack[j].hit_t = t_i;
				node_stack[j].index = node.base_index + i;
			}
		}
		else
		{
			for(uint i = 0; i < node.prim_cnt; ++i)
			{
				Triangle tri(node.vrts[node.inds[i * 3 + 0]], node.vrts[node.inds[i * 3 + 1]], node.vrts[node.inds[i * 3 + 2]]);
				if(intersect(tri, ray, hit, flags))
				{
					hit.id = node.prim_id + i;
					if(flags & ACCEPT_FIRST) return true;
					is_hit = true;
				}
			}
		}
	}
	while(node_stack_size);

	return is_hit;
}