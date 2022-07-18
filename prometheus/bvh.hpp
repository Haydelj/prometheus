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
		BuildObject* build_objects{nullptr};
		uint num_build_objects{0};
		uint absolute_offset{0};
		bool is_leaf{false};

		uint split_build_objects(AABB aabb);
	};

public:
	BVH(std::vector<BuildObject>& objects);

private:
	float _build(_BuildEvent& build_event, uint node_index);
	float _build_leaf(_BuildEvent& build_event, uint node_index);
};

