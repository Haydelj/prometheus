#pragma once
#include "stdafx.hpp"

#include "aabb.hpp"

constexpr uint max_children = 8;

#define BVH_SPLITS 1
#define BVH_FACTOR (1 << BVH_SPLITS)
#define USE_PACKED_NODES

struct BuildObject
{
	AABB  aabb;
	float cost;
	uint  index;
	uint64_t morton_code;
};

class BVH
{
public:
	struct NodeData
	{
		uint32_t is_leaf : 1;
		uint32_t lst_chld_ofst : 3;
		uint32_t fst_chld_ind : 28;
	};

	struct alignas(32) Node
	{
		AABB     aabb;
		NodeData data;
		uint32_t _pad;
	};

	float cost{1.0f};
	std::vector<Node> nodes;

private:
	class _BuildObjectComparatorSpacial
	{
	public:
		_BuildObjectComparatorSpacial(uint axis) : _axis(axis) {}
		bool operator()(const BuildObject& a, const BuildObject& b) { return a.aabb.centroid()[_axis] < b.aabb.centroid()[_axis]; };
	private:
		uint _axis;
	};

	struct _BuildEvent
	{
		uint start{0};
		uint end{0};
		uint node_index{~0u};

		uint split_build_objects(BuildObject* build_objects);
		uint split_build_objects_sah(BuildObject* build_objects);
		uint split_build_objects_radix(BuildObject* build_objects);
	};

public:
	BVH() = default;
	void build(std::vector<BuildObject>& objects, uint splits = 2);
};

