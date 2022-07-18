#include "bvh.hpp"

BVH::BVH(std::vector<BuildObject>& build_objects)
{
	printf("Building BVH\r");

	_BuildEvent build_event;
	build_event.num_build_objects = build_objects.size();
	build_event.build_objects = build_objects.data();

	nodes.clear(); nodes.emplace_back();
	cost = _build(build_event, 0u) + nodes[0].aabb.cost();

	printf("BVH Built: %.2f\n", cost);
}

uint BVH::_BuildEvent::split_build_objects(AABB aabb)
{
	uint best_axis = 0;
	uint best_spliting_index = 0;
	float best_spliting_cost = FLT_MAX;

	//uint axis = aabb.longest_axis();
	for (uint axis = 0; axis < 3; ++axis)
	{
		_BuildObjectComparatorSpacial comparator(axis);
		std::sort(build_objects, build_objects + num_build_objects, comparator);

		std::vector<float> cost_left = { 0.0f };
		{
			AABB temp_aabb;
			float object_cost_sum = 0.0f;
			for (uint i = 0; i < num_build_objects; ++i)
			{
				object_cost_sum += build_objects[i].cost;
				temp_aabb.add(build_objects[i].aabb);
				float cost = object_cost_sum * temp_aabb.surface_area() / aabb.surface_area();
				cost_left.push_back(cost);
			}
		}

		std::vector<float> cost_right = { 0.0f };
		{
			AABB temp_aabb;
			float object_cost_sum = 0.0f;
			for (uint i = num_build_objects - 1u; i != ~0u; --i)
			{
				object_cost_sum += build_objects[i].cost;
				temp_aabb.add(build_objects[i].aabb);
				float cost = object_cost_sum * temp_aabb.surface_area() / aabb.surface_area();
				cost_right.push_back(cost);
			}
			std::reverse(cost_right.begin(), cost_right.end());
		}

		for (uint i = 0; i < cost_left.size(); ++i)
		{
			float cost = aabb.cost() + cost_left[i] + cost_right[i];
			if (cost < best_spliting_cost)
			{
				best_spliting_index = i;
				best_spliting_cost = cost;
				best_axis = axis;
			}
		}
	}

	_BuildObjectComparatorSpacial comparator(best_axis);
	std::sort(build_objects, build_objects + num_build_objects, comparator);

	if (best_spliting_index == 0)
	{
		if (num_build_objects <= max_children)
		{
			is_leaf = true;
			return ~0;
		}
		else return num_build_objects / 2;
	}

	return best_spliting_index;
}

float BVH::_build_leaf(_BuildEvent& build_event, uint node_index)
{
	assert(build_event.num_build_objects <= max_children && build_event.num_build_objects >= 1);

	AABB aabb;
	float cost = 0.0f;
	for (uint i = 0; i < build_event.num_build_objects; ++i)
	{
		aabb.add(build_event.build_objects[i].aabb);
		cost += build_event.build_objects[i].cost;
	}
	//cost += aabb.cost();

	nodes[node_index].aabb = aabb;
	nodes[node_index].data.is_leaf = 1;
	nodes[node_index].data.lst_chld_ofst = build_event.num_build_objects - 1;
	nodes[node_index].data.fst_chld_ind = build_event.absolute_offset;

	return cost;
}

float BVH::_build(_BuildEvent& build_event, uint node_index)
{
	AABB aabb;
	for(uint i = 0; i < build_event.num_build_objects; ++i)
		aabb.add(build_event.build_objects[i].aabb);

	std::vector<_BuildEvent> build_events = {build_event};
	for(uint i = 0; i < BVH_SPLITS; ++i)
	{
		std::vector<_BuildEvent> new_build_events;
		for(auto& build_event : build_events)
		{
			uint splitting_index = build_event.split_build_objects(aabb);
			if(splitting_index != ~0)
			{
				{
					_BuildEvent new_event;
					new_event.build_objects = build_event.build_objects;
					new_event.num_build_objects = splitting_index;
					new_event.absolute_offset = build_event.absolute_offset;
					new_build_events.push_back(new_event);
				}
				{
					_BuildEvent new_event;
					new_event.build_objects = build_event.build_objects + splitting_index;
					new_event.num_build_objects = build_event.num_build_objects - splitting_index;
					new_event.absolute_offset = build_event.absolute_offset + splitting_index;
					new_build_events.push_back(new_event);
				}
			}
			else
			{
				new_build_events.push_back(build_event);
			}
		}
		if(new_build_events.size() == build_events.size()) break;
		build_events.clear();
		build_events = new_build_events;
	}

	//didn't do any splitting meaning this build event can become a leaf node
	if(build_events.size() == 1) return _build_leaf(build_event, node_index);
	else
	{
		nodes[node_index].aabb = aabb;
		nodes[node_index].data.is_leaf = 0;
		nodes[node_index].data.lst_chld_ofst = build_events.size() - 1;
		nodes[node_index].data.fst_chld_ind = nodes.size();

		uint first_child_index = nodes.size();
		//uint num_children_reserved = BVH_FACTOR;

		float cost = aabb.cost();
		for(uint i = 0; i < build_events.size(); ++i) nodes.emplace_back();
		for(uint i = 0; i < build_events.size(); ++i)
		{
			float temp_cost = 0.0f;
			uint child_index = first_child_index + i;
			if(build_events[i].is_leaf) temp_cost = _build_leaf(build_events[i], child_index);
			else                        temp_cost = _build(build_events[i], child_index);
			cost += temp_cost * nodes[child_index].aabb.surface_area() / aabb.surface_area();
		}
		return cost;
	}
}