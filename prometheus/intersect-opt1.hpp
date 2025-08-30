#pragma once

#include "stdafx.hpp"
#include "bvh.hpp"
#include "ray.hpp"
#include "mesh.hpp"

constexpr int INVALID_NODE = -1;

/// <summary>
/// class to build n-ary wide-bvh using bvh2, takes in branching factor and max prims per leaf as template params
/// Phase 1 : Cost computation in bottom up fashion
/// Phase 2 : Collapse BVH2 to BVH8
/// Phase 3 : Compress BVH8
/// </summary>

class WideBVH
{
public:
	const static uint WIDTH = 6;

	struct alignas(64) Node
	{
		union Data
		{
			struct
			{
				uint32_t is_int : 1;
				uint32_t num_prims : 2;
				uint32_t prim_index : 29;
			};
			struct
			{
				uint32_t : 3;
				uint32_t child_index : 29;
			};
		};

		Data data[WIDTH];
		AABB aabb[WIDTH];
		bool is_valid(uint i) const { return data[i].is_int || data[i].num_prims > 0; }
		uint num_aabb() const
		{
			uint count = 0;
			for(uint i = 0; i < WIDTH; ++i)
				if(is_valid(i)) count++;
			return count;
		}
	};

#ifndef __riscv
	std::vector<Node> nodes;
	std::vector<uint> indices;

public:
	WideBVH(const BVH2& bvh2, std::vector<BVH2::BuildObject>& build_objects)
	{
		printf("Building Wide BVH\n");

		uint max_forest_size = WIDTH - 1;
		uint leaf_prim_count = 3;

		decisions.resize(bvh2.nodes.size() * max_forest_size);
		nodes.emplace_back();
		calculate_cost(bvh2, decisions, 0, bvh2.nodes[0].aabb.surface_area(), max_forest_size, leaf_prim_count);
		collapse(bvh2, 0, 0, max_forest_size);

		std::vector<BVH2::BuildObject> temp_build_objects(build_objects);
		for(uint i = 0; i < build_objects.size(); ++i)
			build_objects[i] = temp_build_objects[indices[i]];

		printf("Built Wide BVH\n");
	}

	~WideBVH() = default;

private:
	/// <summary>
	/// Struct defines what a decision nodes holds, we use these decisions to build the cost tree for wide bvh
	/// </summary>
	struct Decision
	{
		enum struct Type : char
		{
			LEAF,
			INTERNAL,
			DISTRIBUTE
		}
		type;

		char distribute_left;
		char distribute_right;
		float cost;
	};

	std::vector<Decision> decisions; // array to store cost and meta data for the collapse algorithm

	//Subroutines to build decision tree
	static int calculate_cost(const BVH2& bvh2, std::vector<Decision>& decisions, int node_index, float root_surface_area, const int max_forest_size, const int leaf_prim_count)
	{
		///starts with root node for SBVH 
		const BVH2::Node& node = bvh2.nodes[node_index];
		int num_primitives = 0;

		if(node.data.is_leaf)
		{
			num_primitives = node.data.num_prims + 1;
			assert(num_primitives == 1); //for wide bvh collapse the bvh2 should be constrained to 1 primitive per leaf node

			//SAH cost for leaf
			float cost_leaf = node.aabb.surface_area() * float(num_primitives);

			//initialize the forest to default value if leaf node
			for(int i = 0; i < max_forest_size; i++)
			{
				decisions[node_index * max_forest_size + i].type = Decision::Type::LEAF;
				decisions[node_index * max_forest_size + i].cost = cost_leaf;
			}
		}
		else
		{
			//post order recursive traverse to calculate total primitives in this subtree
			num_primitives =
				//recurse left child
				calculate_cost(bvh2, decisions, node.data.child_index, node.aabb.surface_area(), max_forest_size, leaf_prim_count)
				+
				//recurse right child
				calculate_cost(bvh2, decisions, node.data.child_index + 1, node.aabb.surface_area(), max_forest_size, leaf_prim_count);

			//Case for choosing a single node (i == 1 from paper)
			//use min(Cprim, Cinternal)
			{
				float cost_leaf = INFINITY;

				if(num_primitives <= leaf_prim_count)
				{
					cost_leaf = node.aabb.surface_area() * float(num_primitives);
				}

				float cost_distribute = INFINITY;
				char  distribute_left = INVALID_NODE;
				char  distribute_right = INVALID_NODE;

				//Pick min from permutation of costs from left and right subtree
				for(int k = 0; k < max_forest_size; k++)
				{
					float cost =
						decisions[(node.data.child_index) * max_forest_size + k].cost +
						decisions[(node.data.child_index + 1) * max_forest_size + (max_forest_size - 1) - k].cost;

					if(cost < cost_distribute)
					{
						cost_distribute = cost;
						distribute_left = k;
						distribute_right = (max_forest_size - 1) - k;
					}
				}

				float cost_internal = cost_distribute + node.aabb.surface_area();

				//Pick the min cost
				if(cost_leaf < cost_internal)
				{
					decisions[node_index * max_forest_size].type = Decision::Type::LEAF;
					decisions[node_index * max_forest_size].cost = cost_leaf;
				}
				else
				{
					decisions[node_index * max_forest_size].type = Decision::Type::INTERNAL;
					decisions[node_index * max_forest_size].cost = cost_internal;
				}

				decisions[node_index * max_forest_size].distribute_left = distribute_left;
				decisions[node_index * max_forest_size].distribute_right = distribute_right;

			}


			//Create wide bvh root node for a subtree
			//Case for 1 > i <= 7 ( from paper)
			{
				for(int i = 1; i < max_forest_size; i++)
				{
					//propagate cheapest option
					float cost_distribute = decisions[node_index * max_forest_size + (i - 1)].cost;
					char distribute_left = INVALID_NODE;
					char distribute_right = INVALID_NODE;

					for(int k = 0; k < i; k++)
					{
						float cost = decisions[(node.data.child_index) * max_forest_size + k].cost +
							decisions[(node.data.child_index + 1) * max_forest_size + i - k - 1].cost;

						if(cost < cost_distribute)
						{
							cost_distribute = cost;
							distribute_left = k;
							distribute_right = i - k - 1;
						}
					}

					decisions[node_index * max_forest_size + i].cost = cost_distribute;

					if(distribute_left != INVALID_NODE)
					{
						decisions[node_index * max_forest_size + i].type = Decision::Type::DISTRIBUTE;
						decisions[node_index * max_forest_size + i].distribute_left = distribute_left;
						decisions[node_index * max_forest_size + i].distribute_right = distribute_right;
					}
					else
					{
						decisions[node_index * max_forest_size + i] = decisions[node_index * max_forest_size + i - 1];
					}
				}
			}
		}
		return num_primitives;
	}

	//Recursive count of triangles in a subtree
	static uint count_primitives(const BVH2& bvh2, std::vector<uint>& indices, uint node_index)
	{
		const BVH2::Node bvh2node = bvh2.nodes[node_index];

		if(bvh2node.data.is_leaf)
		{
			int count = bvh2node.data.num_prims + 1;
			assert(count == 1);

			for(uint32_t i = 0; i < count; i++)
			{
				indices.push_back(bvh2node.data.prim_index + i);
			}

			return count;
		}

		return
			count_primitives(bvh2, indices, bvh2node.data.child_index) +
			count_primitives(bvh2, indices, bvh2node.data.child_index + 1);
	}

	//Get potential child nodes based on decision tree
	static void get_children(const BVH2& bvh2, std::vector<Decision>& decisions, int node_index, int* children, int& child_count, int i, const int max_forest_size)
	{
		const BVH2::Node& bvh2node = bvh2.nodes[node_index];

		if(bvh2node.data.is_leaf)
		{
			children[child_count++] = node_index; //Return self index if leaf node
			return;
		}

		char distribute_left = decisions[node_index * max_forest_size + i].distribute_left;
		char distribute_right = decisions[node_index * max_forest_size + i].distribute_right;

		assert(distribute_left >= 0 && distribute_left < max_forest_size);
		assert(distribute_right >= 0 && distribute_right < max_forest_size);

		//Recurse on left child if it needs to distribute
		if(decisions[bvh2node.data.child_index * max_forest_size + distribute_left].type == Decision::Type::DISTRIBUTE)
		{
			get_children(bvh2, decisions, bvh2node.data.child_index, children, child_count, distribute_left, max_forest_size);
		}
		else
		{
			children[child_count++] = bvh2node.data.child_index;
		}

		//Recurse on right child if it needs to distribute
		if(decisions[(bvh2node.data.child_index + 1) * max_forest_size + distribute_right].type == Decision::Type::DISTRIBUTE)
		{
			get_children(bvh2, decisions, bvh2node.data.child_index + 1, children, child_count, distribute_right, max_forest_size);
		}
		else
		{
			children[child_count++] = bvh2node.data.child_index + 1;
		}
	}

	//generate a n-ary-sz branch factor wide bvh from a bvh2
	void collapse(const BVH2& bvh2, int node_index_wbvh, int node_index_bvh2, const int max_forest_size)
	{
		Node& wbvh_node = nodes[node_index_wbvh];
		const BVH2::Node& bvh2Node = bvh2.nodes[node_index_bvh2];

		int children[WIDTH];
		for(int i = 0; i < WIDTH; i++) { children[i] = INVALID_NODE; }

		//Get child nodes for this node based on the decision array costs
		int child_count = 0;
		get_children(bvh2, decisions, node_index_bvh2, children, child_count, 0, max_forest_size);
		assert(child_count <= WIDTH);

		int index = 0;
		int num_internal = 0;
		for(int i = 0; i < WIDTH; i++)
		{
			int child_index = children[i];
			if(child_index == INVALID_NODE)
			{
				wbvh_node.data[index].is_int = 0;
				wbvh_node.data[index].num_prims = 0;
				continue;
			}

			switch(decisions[child_index * max_forest_size].type)
			{
				//Caution: This wide bvh leaf node might have more than 1 leaf node
			case Decision::Type::LEAF:
				wbvh_node.data[index].is_int = 0;
				wbvh_node.data[index].prim_index = indices.size();
				wbvh_node.data[index].num_prims = count_primitives(bvh2, indices, child_index);
				break;

			case Decision::Type::INTERNAL:
				wbvh_node.data[index].is_int = 1;
				wbvh_node.data[index].num_prims = 1;
				wbvh_node.data[index].child_index = nodes.size() + num_internal++;
				break;

			default:
				assert(false);
				break;
			}

			wbvh_node.aabb[index] = bvh2.nodes[child_index].aabb;
			index++;
		}

		for(uint i = 0; i < num_internal; ++i)
			nodes.emplace_back();

		index = 0;
		for(int i = 0; i < WIDTH; i++)
		{
			int child_index = children[i];
			if(child_index == INVALID_NODE) continue;

			if(nodes[node_index_wbvh].data[index].is_int)
				collapse(bvh2, nodes[node_index_wbvh].data[index].child_index, child_index, max_forest_size);

			index++;
		}
	}
#endif
};

class CompressedWideBVH
{
public:
	const static uint WIDTH = WideBVH::WIDTH;

	struct alignas(64) Node
	{
		struct CompressedData
		{
			uint8_t is_int : 1;
			uint8_t num_prims : 2;
			uint8_t offset : 5;
		};

		//Quantized aabb
		struct CompressedAABB
		{
			struct
			{
				uint8_t x;
				uint8_t y;
				uint8_t z;
			}
			min;

			struct
			{
				uint8_t x;
				uint8_t y;
				uint8_t z;
			}
			max;
		};

		uint64_t base_child_index : 28; //base offset in node array
		uint64_t base_triangle_index : 28; //base offset in primitive array
		uint64_t e0 : 8;
		glm::vec3 p;
		uint8_t min_x[WIDTH];
		uint8_t max_x[WIDTH];
		uint8_t min_y[WIDTH];
		uint8_t max_y[WIDTH];
		uint8_t min_z[WIDTH];
		uint8_t max_z[WIDTH];
		CompressedData cdata[WIDTH];
		uint8_t e1;
		uint8_t e2;

		Node() : p(0.0f, 0.0f, 0.0f), e0{0}, e1{0}, e2{0}, base_child_index(0), base_triangle_index(0)
		{
			for(int i = 0; i < WIDTH; i++)
			{
				cdata[i].is_int = 0u;
				cdata[i].num_prims = 0u;
				cdata[i].offset = 0u;
				min_x[i] = 0u;
				min_y[i] = 0u;
				min_z[i] = 0u;
				max_x[i] = 0u;
				max_y[i] = 0u;
				max_z[i] = 0u;
			}
		};
		~Node() = default;

		WideBVH::Node::Data data(uint i) const
		{
			WideBVH::Node::Data data;
			data.is_int = cdata[i].is_int;
			if(data.is_int)
			{
				data.child_index = base_child_index + cdata[i].offset;
			}
			else
			{
				data.num_prims = cdata[i].num_prims;
				data.prim_index = base_triangle_index + cdata[i].offset;
			}
			return data;
		}
	};

	std::vector<Node> nodes;
	std::vector<uint8_t> treelets;

public:
	CompressedWideBVH(const WideBVH& wbvh)
	{
		printf("Building Compressed Wide BVH\n");

		assert(wbvh.nodes.size() != 0);

		nodes.clear();
		for(const WideBVH::Node& wnode : wbvh.nodes)
		{
			AABB wnode_aabb;
			uint base_index_child = ~0u;
			uint base_triangle_index = ~0u;
			for(uint i = 0; i < WIDTH; ++i)
			{
				if(!wnode.is_valid(i)) continue;

				wnode_aabb.add(wnode.aabb[i]);
				if(wnode.data[i].is_int)
				{
					base_index_child = glm::min(base_index_child, wnode.data[i].child_index);
				}
				else
				{
					base_triangle_index = glm::min(base_triangle_index, wnode.data[i].prim_index);
				}
			}

			nodes.emplace_back();
			CompressedWideBVH::Node& cwnode = nodes.back();

			cwnode.p = wnode_aabb.min;
			constexpr int Nq = 8;
			constexpr float denom = 1.0f / float((1 << Nq) - 1);

			const AABB& aabb = wnode_aabb;
			glm::vec3 e(
				exp2f(ceilf(log2f((aabb.max.x - aabb.min.x) * denom))),
				exp2f(ceilf(log2f((aabb.max.y - aabb.min.y) * denom))),
				exp2f(ceilf(log2f((aabb.max.z - aabb.min.z) * denom)))
			);

			glm::vec3 one_over_e = glm::vec3(1.0f / e.x, 1.0f / e.y, 1.0f / e.z);

			uint32_t u_ex = {};
			uint32_t u_ey = {};
			uint32_t u_ez = {};

			memcpy(&u_ex, &e.x, sizeof(float));
			memcpy(&u_ey, &e.y, sizeof(float));
			memcpy(&u_ez, &e.z, sizeof(float));

			assert((u_ex & 0b10000000011111111111111111111111) == 0);
			assert((u_ey & 0b10000000011111111111111111111111) == 0);
			assert((u_ez & 0b10000000011111111111111111111111) == 0);

			//Store 8 bit exponent
			cwnode.e0 = u_ex >> 23;
			cwnode.e1 = u_ey >> 23;
			cwnode.e2 = u_ez >> 23;

			cwnode.base_child_index = base_index_child;
			cwnode.base_triangle_index = base_triangle_index;

			uint32_t num_triangles = 0;
			uint32_t num_children = 0;

			//Loop over all the uncompressed child nodes
			for(int i = 0; i < WIDTH; i++)
			{
				if(!wnode.is_valid(i))
				{
					cwnode.cdata[i].is_int = 0;
					cwnode.cdata[i].num_prims = 0;
					continue;
				}

				cwnode.min_x[i] = uint8_t(floorf((wnode.aabb[i].min.x - cwnode.p.x) * one_over_e.x));
				cwnode.min_y[i] = uint8_t(floorf((wnode.aabb[i].min.y - cwnode.p.y) * one_over_e.y));
				cwnode.min_z[i] = uint8_t(floorf((wnode.aabb[i].min.z - cwnode.p.z) * one_over_e.z));

				cwnode.max_x[i] = uint8_t(ceilf((wnode.aabb[i].max.x - cwnode.p.x) * one_over_e.x));
				cwnode.max_y[i] = uint8_t(ceilf((wnode.aabb[i].max.y - cwnode.p.y) * one_over_e.y));
				cwnode.max_z[i] = uint8_t(ceilf((wnode.aabb[i].max.z - cwnode.p.z) * one_over_e.z));

				cwnode.cdata[i].is_int = wnode.data[i].is_int;
				cwnode.cdata[i].num_prims = wnode.data[i].num_prims;

				if(wnode.data[i].is_int)
				{
					cwnode.cdata[i].offset = num_children++;
				}
				else
				{
					cwnode.cdata[i].offset = wnode.data[i].prim_index - base_triangle_index;
				}
			}
		}

		printf("Built Compressed Wide BVH\n");
	}

	~CompressedWideBVH() = default;
};

inline void __intersect(const glm::vec3& ood, const glm::vec3& rcpd, float t_min, float t_max, const CompressedWideBVH::Node& node, float* t_out)
{
	__m256 px = _mm256_set1_ps(node.p.x);
	__m256 py = _mm256_set1_ps(node.p.y);
	__m256 pz = _mm256_set1_ps(node.p.z);

	__m256 ex = _mm256_castsi256_ps(_mm256_set1_epi32(node.e0 << 23));
	__m256 ey = _mm256_castsi256_ps(_mm256_set1_epi32(node.e1 << 23));
	__m256 ez = _mm256_castsi256_ps(_mm256_set1_epi32(node.e2 << 23));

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
	float _t_max[8];
	_mm256_store_ps(t_out, _mm256_max_ps(_mm256_max_ps(_mm256_min_ps(r0_x, r1_x), _mm256_min_ps(r0_y, r1_y)), _mm256_max_ps(_mm256_min_ps(r0_z, r1_z), ray_t_min)));
	_mm256_store_ps(_t_max, _mm256_min_ps(_mm256_min_ps(_mm256_max_ps(r0_x, r1_x), _mm256_max_ps(r0_y, r1_y)), _mm256_min_ps(_mm256_max_ps(r0_z, r1_z), ray_t_max)));

	for(uint i = 0; i < 6; ++i)
		if(t_out[i] > _t_max[i] || isnan(t_out[i])) t_out[i] = t_max;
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

	if(gn_dot_d > 0.0f) bc = -bc;
	if(bc[0] < 0.0f || bc[1] < 0.0f || bc[2] < 0.0f) return false;

	float t = glm::dot(gn, tri.vrts[0] - ray.o) / gn_dot_d;
	if(t < ray.t_min || t > hit.t || isnan(t)) return false;

	hit.t = t;
	hit.bc = glm::vec2(bc) / (bc[0] + bc[1] + bc[2]);
	hit.id = index;
	hit.ff = gn_dot_d <= 0.0f;
	return true;
}

inline bool __intersect(const Ray& ray, const std::vector<CompressedWideBVH::Node>& packed_nodes, const Mesh& mesh, Hit& hit)
{
	struct NodeStackEntry
	{
		union
		{
			struct
			{
				float               hit_t;
				WideBVH::Node::Data node_data;
			};
			uint64_t _u64;
		};
		bool operator <(const NodeStackEntry& other) const { return hit_t < other.hit_t; }
	};

	uint node_stack_size = 1u; NodeStackEntry node_stack[32 * 3];
	node_stack[0].hit_t = ray.t_min;
	node_stack[0].node_data.is_int = 1;
	node_stack[0].node_data.child_index = 0;

	glm::vec3 rcpd = 1.0f / ray.d;
	glm::vec3 ood = ray.o / ray.d;

	bool is_hit = false;
	do
	{
		NodeStackEntry current_entry = node_stack[--node_stack_size];
		if(current_entry.hit_t >= hit.t) continue;

		if(current_entry.node_data.is_int)
		{
			uint insert_depth = node_stack_size;
			const CompressedWideBVH::Node& node = packed_nodes[current_entry.node_data.child_index];
			float t[8]; __intersect(ood, rcpd, ray.t_min, ray.t_max, node, t);
			for(uint i = 0; i < CompressedWideBVH::WIDTH; ++i)
			{
				if(!node.cdata[i].is_int && node.cdata[i].num_prims == 0 || t[i] >= hit.t) continue;

				uint j = node_stack_size++;
				for(; j > insert_depth; --j)
				{
					if(node_stack[j - 1].hit_t > t[i]) break;
					node_stack[j]._u64 = node_stack[j - 1]._u64;
				}

				node_stack[j].hit_t = t[i];
				node_stack[j].node_data = node.data(i);
			}
		}
		else
		{
			for(uint i = 0; i < current_entry.node_data.num_prims; ++i)
				is_hit |= __intersect(ray, mesh, current_entry.node_data.child_index + i, hit);
		}
	}
	while(node_stack_size);

	return is_hit;
}