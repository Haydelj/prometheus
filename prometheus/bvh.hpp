#pragma once
#include "stdafx.hpp"

#include "aabb.hpp"

constexpr uint max_children = 8;

#define BVH_SPLITS 2
#define BVH_FACTOR (1 << BVH_SPLITS)
#define USE_PACKED_NODES

struct BuildObject
{
	AABB  aabb;
	float cost;
	uint  index;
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

		uint split_build_objects(AABB aabb, BuildObject* build_objects);
	};

public:
	BVH(std::vector<BuildObject>& objects);

};

