#pragma once

#include "stdafx.hpp"
#include "bvh.hpp"
#include "ray.hpp"
#include "mesh.hpp"

enum Flags
{
	CULL_BACK = 1 << 0,
	CULL_FRONT = 1 << 1,
	ACCEPT_FIRST = 1 << 2
};

constexpr uint INVALID_NODE = ~0x0;

class WideBVH
{
public:
	const static uint WIDTH = 8;
	const static uint MAX_FOREST_SIZE = WIDTH - 1;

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

	std::vector<Node> nodes;

public:
	WideBVH(const BVH2& bvh2, std::vector<BVH2::BuildObject>& build_objects)
	{
		printf("Building Wide BVH\n");

		std::vector<Decision> decisions; // array to store cost and meta data for the collapse algorithm
		decisions.resize(bvh2.nodes.size() * MAX_FOREST_SIZE);
		calculate_cost(bvh2, 0, decisions);

		std::vector<uint> indices;
		nodes.emplace_back();
		collapse(bvh2, decisions, 0, 0, indices);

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

	static bool has_shared_edge(const glm::uvec3& a, const  glm::uvec3& b)
	{
		uint count = 0;
		for(uint i = 0; i < 3; ++i)
			for(uint j = 0; j < 3; ++j)
				if(a[i] == b[j])
					++count;
		return count == 2;
	}

	//Subroutines to build decision tree
	int calculate_cost(const BVH2& bvh2, uint node_index, std::vector<Decision>& decisions)
	{
		const float root_surface_area = bvh2.nodes[0].aabb.surface_area();

		///starts with root node for BVH2
		const BVH2::Node& node = bvh2.nodes[node_index];

		int num_primitives = 0;
		if(node.data.is_leaf)
		{
			num_primitives = node.data.num_prims + 1;
			assert(num_primitives == 1); //for wide bvh collapse the bvh2 should be constrained to 1 primitive per leaf node

			//SAH cost for leaf
			float cost_leaf = node.aabb.surface_area() * float(num_primitives);

			//initialize the forest to default value if leaf node
			for(int i = 0; i < MAX_FOREST_SIZE; i++)
			{
				decisions[node_index * MAX_FOREST_SIZE + i].type = Decision::Type::LEAF;
				decisions[node_index * MAX_FOREST_SIZE + i].cost = cost_leaf;
			}
		}
		else
		{
			//post order recursive traverse to calculate total primitives in this subtree
			num_primitives =
				calculate_cost(bvh2, node.data.child_index + 0, decisions) +
				calculate_cost(bvh2, node.data.child_index + 1, decisions);

			//Case for choosing a single node (i == 1 from paper)
			//use min(Cprim, Cinternal)
			{
				float cost_leaf = INFINITY;
				if(num_primitives <= 1)
					cost_leaf = node.aabb.surface_area() * float(num_primitives);

				float cost_distribute = INFINITY;
				char  distribute_left = INVALID_NODE;
				char  distribute_right = INVALID_NODE;

				//Pick min from permutation of costs from left and right subtree
				for(int k = 0; k < MAX_FOREST_SIZE; k++)
				{
					float cost =
						decisions[(node.data.child_index) * MAX_FOREST_SIZE + k].cost +
						decisions[(node.data.child_index + 1) * MAX_FOREST_SIZE + (MAX_FOREST_SIZE - 1) - k].cost;

					if(cost < cost_distribute)
					{
						cost_distribute = cost;
						distribute_left = k;
						distribute_right = (MAX_FOREST_SIZE - 1) - k;
					}
				}

				float cost_internal = cost_distribute + node.aabb.surface_area();

				//Pick the min cost
				if(cost_leaf < cost_internal)
				{
					decisions[node_index * MAX_FOREST_SIZE].type = Decision::Type::LEAF;
					decisions[node_index * MAX_FOREST_SIZE].cost = cost_leaf;
				}
				else
				{
					decisions[node_index * MAX_FOREST_SIZE].type = Decision::Type::INTERNAL;
					decisions[node_index * MAX_FOREST_SIZE].cost = cost_internal;
				}

				decisions[node_index * MAX_FOREST_SIZE].distribute_left = distribute_left;
				decisions[node_index * MAX_FOREST_SIZE].distribute_right = distribute_right;

			}

			//Create wide bvh root node for a subtree
			//Case for 1 > i <= 7 ( from paper)
			{
				for(int i = 1; i < MAX_FOREST_SIZE; i++)
				{
					//propagate cheapest option
					float cost_distribute = decisions[node_index * MAX_FOREST_SIZE + (i - 1)].cost;
					char distribute_left = INVALID_NODE;
					char distribute_right = INVALID_NODE;

					for(int k = 0; k < i; k++)
					{
						float cost = decisions[(node.data.child_index) * MAX_FOREST_SIZE + k].cost +
							decisions[(node.data.child_index + 1) * MAX_FOREST_SIZE + i - k - 1].cost;

						if(cost < cost_distribute)
						{
							cost_distribute = cost;
							distribute_left = k;
							distribute_right = i - k - 1;
						}
					}

					decisions[node_index * MAX_FOREST_SIZE + i].cost = cost_distribute;

					if(distribute_left != INVALID_NODE)
					{
						decisions[node_index * MAX_FOREST_SIZE + i].type = Decision::Type::DISTRIBUTE;
						decisions[node_index * MAX_FOREST_SIZE + i].distribute_left = distribute_left;
						decisions[node_index * MAX_FOREST_SIZE + i].distribute_right = distribute_right;
					}
					else
					{
						decisions[node_index * MAX_FOREST_SIZE + i] = decisions[node_index * MAX_FOREST_SIZE + i - 1];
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
				indices.push_back(bvh2node.data.prim_index + i);

			return count;
		}

		return
			count_primitives(bvh2, indices, bvh2node.data.child_index + 0) +
			count_primitives(bvh2, indices, bvh2node.data.child_index + 1);
	}

	//Get potential child nodes based on decision tree
	static void get_children(const BVH2& bvh2, const std::vector<Decision>& decisions, int node_index, int* children, int& child_count, int i)
	{
		const BVH2::Node& bvh2node = bvh2.nodes[node_index];

		if(bvh2node.data.is_leaf)
		{
			children[child_count++] = node_index; //Return self index if leaf node
			return;
		}

		char distribute_left = decisions[node_index * MAX_FOREST_SIZE + i].distribute_left;
		char distribute_right = decisions[node_index * MAX_FOREST_SIZE + i].distribute_right;

		assert(distribute_left >= 0 && distribute_left < MAX_FOREST_SIZE);
		assert(distribute_right >= 0 && distribute_right < MAX_FOREST_SIZE);

		//Recurse on left child if it needs to distribute
		if(decisions[bvh2node.data.child_index * MAX_FOREST_SIZE + distribute_left].type == Decision::Type::DISTRIBUTE)
		{
			get_children(bvh2, decisions, bvh2node.data.child_index, children, child_count, distribute_left);
		}
		else
		{
			children[child_count++] = bvh2node.data.child_index;
		}

		//Recurse on right child if it needs to distribute
		if(decisions[(bvh2node.data.child_index + 1) * MAX_FOREST_SIZE + distribute_right].type == Decision::Type::DISTRIBUTE)
		{
			get_children(bvh2, decisions, bvh2node.data.child_index + 1, children, child_count, distribute_right);
		}
		else
		{
			children[child_count++] = bvh2node.data.child_index + 1;
		}
	}

	//generate a n-ary-sz branch factor wide bvh from a bvh2
	void collapse(const BVH2& bvh2, const std::vector<Decision>& decisions, int node_index_wbvh, int node_index_bvh2, std::vector<uint>& indices)
	{
		Node& wbvh_node = nodes[node_index_wbvh];
		const BVH2::Node& bvh2Node = bvh2.nodes[node_index_bvh2];

		int children[WIDTH];
		for(int i = 0; i < WIDTH; i++) { children[i] = INVALID_NODE; }

		//Get child nodes for this node based on the decision array costs
		int child_count = 0;
		get_children(bvh2, decisions, node_index_bvh2, children, child_count, 0);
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

			switch(decisions[child_index * MAX_FOREST_SIZE].type)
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
				collapse(bvh2, decisions, nodes[node_index_wbvh].data[index].child_index, child_index, indices);

			index++;
		}
	}
};

static float f32_to_bf24(float f)
{
	uint u = *(uint*)&f;
	if(f < 0) u += 255;
	u &= 0xffffff00;
	return *(float*)&u;
}

static uint f32_to_u32(float f)
{
	return *(uint*)&f;
}

static float u32_to_f32(uint u)
{
	return *(float*)&u;
}

class CompressedWideBVH
{
public:
	const static uint WIDTH = WideBVH::WIDTH;

	struct alignas(64) Node
	{
		union
		{
			struct
			{
				uint32_t is_int : 1;  //node type
				uint32_t        : 31; //base offset in node array
			};
			struct
			{
				//Interior Node
				uint32_t              : 1;
				uint32_t width        : 3;
				uint32_t child_index0 : 28;
				struct
				{
					uint32_t exp    : 8;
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
				Triangle tri;
			};
		};

		Node() {};
		Node(const Mesh& mesh, uint prim_id) : prim_id(prim_id)
		{
			is_int = 0;
			glm::uvec3 inds = mesh.vertex_indices[prim_id];
			tri = Triangle(mesh.vertices[inds[0]], mesh.vertices[inds[1]], mesh.vertices[inds[2]]);
		}
		Node(const WideBVH::Node& wnode, uint child_index0) : child_index0(child_index0)
		{
			is_int = 1;

			AABB aabb;
			for(uint i = 0; i < WIDTH; ++i)
			{
				if(!wnode.is_valid(i)) continue;
				aabb.add(wnode.aabb[i]);
			}

			glm::vec3 p = aabb.min;
			p = glm::vec3(f32_to_bf24(p.x), f32_to_bf24(p.y), f32_to_bf24(p.z));

			constexpr int Nq = 8;
			constexpr float denom = 1.0f / float((1 << Nq) - 1);

			glm::vec3 e(
				exp2f(ceilf(log2f((aabb.max.x - p.x) * denom))),
				exp2f(ceilf(log2f((aabb.max.y - p.y) * denom))),
				exp2f(ceilf(log2f((aabb.max.z - p.z) * denom)))
			);

			exts[0].anchor = f32_to_u32(p[0]) >> 8;
			exts[1].anchor = f32_to_u32(p[1]) >> 8;
			exts[2].anchor = f32_to_u32(p[2]) >> 8;
			exts[0].exp = f32_to_u32(e[0]) >> 23;
			exts[1].exp = f32_to_u32(e[1]) >> 23;
			exts[2].exp = f32_to_u32(e[2]) >> 23;

			float f = u32_to_f32(exts[0].anchor << 8);
			assert(f == p[0]);
			f = u32_to_f32(exts[0].exp << 23);
			assert(f == e[0]);

			//Loop over all the uncompressed child nodes
			const glm::vec3 one_over_e = glm::vec3(1.0f / e.x, 1.0f / e.y, 1.0f / e.z);
			uint target_index = 0;
			for(uint i = 0; i < WIDTH; ++i)
			{
				if(!wnode.is_valid(i)) continue;
				min_x[target_index] = uint8_t(floorf((wnode.aabb[i].min.x - p.x) * one_over_e.x));
				min_y[target_index] = uint8_t(floorf((wnode.aabb[i].min.y - p.y) * one_over_e.y));
				min_z[target_index] = uint8_t(floorf((wnode.aabb[i].min.z - p.z) * one_over_e.z));
				max_x[target_index] = uint8_t(ceilf((wnode.aabb[i].max.x - p.x) * one_over_e.x));
				max_y[target_index] = uint8_t(ceilf((wnode.aabb[i].max.y - p.y) * one_over_e.y));
				max_z[target_index] = uint8_t(ceilf((wnode.aabb[i].max.z - p.z) * one_over_e.z));
				target_index++;
			}
			width = target_index - 1;
			for(; target_index < WIDTH; ++target_index)
			{
				max_x[target_index] = 0;
				max_y[target_index] = 0;
				max_z[target_index] = 0;
				min_x[target_index] = 0;
				min_y[target_index] = 0;
				min_z[target_index] = 0;
			}
		}
		~Node() = default;
	};

	std::vector<Node> nodes;
	std::vector<uint8_t> treelets;

public:
	CompressedWideBVH(const WideBVH& wbvh, const Mesh& mesh)
	{
		printf("Building Compressed Wide BVH\n");

		assert(wbvh.nodes.size() != 0);
		nodes.clear();

		std::vector<uint> wnode_map; wnode_map.resize(wbvh.nodes.size());
		std::vector<uint> tri_map; tri_map.resize(mesh.vertex_indices.size(), ~0u);
		wnode_map[0] = nodes.size(); nodes.emplace_back();
		for(uint wni = 0; wni < wbvh.nodes.size(); ++wni)
		{
			uint cwni = wnode_map[wni];
			const WideBVH::Node& wnode = wbvh.nodes[wni];
			nodes[cwni] = Node(wnode, nodes.size());

			//map the children into the node array
			for(uint i = 0; i < WIDTH; ++i)
			{
				if(!wnode.is_valid(i)) continue;
				if(wnode.data[i].is_int)
				{
					wnode_map[wnode.data[i].child_index] = nodes.size(); nodes.emplace_back();
				}
				else
				{
					nodes.emplace_back(mesh, wnode.data[i].prim_index);
				}
			}
		}

		printf("Built Compressed Wide BVH\n");
	}

	~CompressedWideBVH() = default;
};

inline __m256 intersect(const CompressedWideBVH::Node& node, const glm::vec3& ood, const glm::vec3& rcpd, float t_min, float t_max)
{
	__m256 px = _mm256_set1_ps(u32_to_f32(node.exts[0].anchor << 8));
	__m256 py = _mm256_set1_ps(u32_to_f32(node.exts[1].anchor << 8));
	__m256 pz = _mm256_set1_ps(u32_to_f32(node.exts[2].anchor << 8));
	__m256 ex = _mm256_set1_ps(u32_to_f32(node.exts[0].exp << 23));
	__m256 ey = _mm256_set1_ps(u32_to_f32(node.exts[1].exp << 23));
	__m256 ez = _mm256_set1_ps(u32_to_f32(node.exts[2].exp << 23));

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

inline bool intersect(const Triangle& tri, const Ray& ray, Hit& hit, uint flags)
{
	const glm::vec3 e0 = tri.vrts[2] - tri.vrts[1];
	const glm::vec3 e1 = tri.vrts[0] - tri.vrts[2];
	const glm::vec3 e2 = tri.vrts[1] - tri.vrts[0];

	glm::vec3 gn = glm::cross(e0, e1);
	float gn_dot_d = glm::dot(gn, ray.d);

	if(abs(gn_dot_d) < 1.0e-6f) return false;
	if((flags & CULL_BACK) && gn_dot_d > 0.0f) return false;
	if((flags & CULL_FRONT) && gn_dot_d < 0.0f) return false;

	glm::vec3 bc;
	bc[0] = glm::dot(glm::cross(e0, tri.vrts[1] - ray.o), ray.d);
	bc[1] = glm::dot(glm::cross(e1, tri.vrts[2] - ray.o), ray.d);
	bc[2] = glm::dot(glm::cross(e2, tri.vrts[0] - ray.o), ray.d);

	if(gn_dot_d > 0.0f) bc = -bc;
	if(bc[0] < 0.0f || bc[1] < 0.0f || bc[2] < 0.0f) return false;

	float t = glm::dot(gn, tri.vrts[0] - ray.o) / gn_dot_d;
	if(t <= ray.t_min || t >= hit.t) return false;

	hit.t = t;
	hit.bc = glm::vec2(bc) / (bc[0] + bc[1] + bc[2]);
	hit.ff = gn_dot_d <= 0.0f;
	hit.gn = glm::normalize(hit.ff ? gn : -gn);
	return true;
}

inline bool intersect(const CompressedWideBVH::Node* packed_nodes, const Ray& ray, Hit& hit, uint flags = 0)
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

	uint node_stack_size = 1u; NodeStackEntry node_stack[32 * 7];
	node_stack[0].hit_t = ray.t_min;
	node_stack[0].index = 0;

	glm::vec3 rcpd = 1.0f / ray.d;
	glm::vec3 ood = ray.o / ray.d;

	bool is_hit = false;
	do
	{
		NodeStackEntry current_entry = node_stack[--node_stack_size];
		if(current_entry.hit_t >= hit.t) continue;

		const CompressedWideBVH::Node node = packed_nodes[current_entry.index];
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
					if(node_stack[j - 1].hit_t > t_i) break;
					node_stack[j]._u64 = node_stack[j - 1]._u64;
				}

				node_stack[j].hit_t = t_i;
				node_stack[j].index = node.child_index0 + i;
			}
		}
		else
		{
			if(intersect(node.tri, ray, hit, flags))
			{
				if(flags & ACCEPT_FIRST) return true;
				is_hit = true;
				hit.id = node.prim_id;
			}
		}
	}
	while(node_stack_size);

	return is_hit;
}