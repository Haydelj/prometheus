#include "bvh.hpp"

BVH::BVH(std::vector<BuildObject>& build_objects)
{
	printf("Building BVH\r");
	nodes.clear();

	std::vector<_BuildEvent> event_stack;
	event_stack.emplace_back();
	event_stack.back().start = 0;
	event_stack.back().end = build_objects.size();
	event_stack.back().node_index = 0; nodes.emplace_back();

	while(!event_stack.empty())
	{
		_BuildEvent current_build_event = event_stack.back(); event_stack.pop_back();

		//printf("Start:%d \tEnd:%d \tNode:%d\n", current_build_event.start, current_build_event.end, current_build_event.node_index);

		AABB aabb;
		for(uint i = current_build_event.start; i < current_build_event.end; ++i)
			aabb.add(build_objects[i].aabb);

		std::vector<_BuildEvent> build_events = {current_build_event};
		for(uint i = 0; i < BVH_SPLITS; ++i)
		{
			std::vector<_BuildEvent> new_build_events;
			for(auto& build_event : build_events)
			{
				uint splitting_index = build_event.split_build_objects(aabb, build_objects.data());
				if(splitting_index != ~0)
				{
					{
						_BuildEvent new_event;
						new_event.start = build_event.start;
						new_event.end = splitting_index;
						new_build_events.push_back(new_event);
					}
					{
						_BuildEvent new_event;
						new_event.start = splitting_index;
						new_event.end = build_event.end;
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
		if(build_events.size() == 1)
		{
			uint size = current_build_event.end - current_build_event.start;
			assert(size <= max_children && size >= 1);

			nodes[current_build_event.node_index].aabb = aabb;
			nodes[current_build_event.node_index].data.is_leaf = 1;
			nodes[current_build_event.node_index].data.lst_chld_ofst = size - 1;
			nodes[current_build_event.node_index].data.fst_chld_ind = current_build_event.start;
		}
		else
		{
			nodes[current_build_event.node_index].aabb = aabb;
			nodes[current_build_event.node_index].data.is_leaf = 0;
			nodes[current_build_event.node_index].data.lst_chld_ofst = build_events.size() - 1;
			nodes[current_build_event.node_index].data.fst_chld_ind = nodes.size();

			for(uint i = 0; i < build_events.size(); ++i)
				build_events[i].node_index = nodes.size(), nodes.emplace_back();

			for(uint i = build_events.size() - 1; i < build_events.size(); --i)
				event_stack.push_back(build_events[i]);
		}
	}

	printf("BVH Built: %.2f\n", cost);
}

uint BVH::_BuildEvent::split_build_objects(AABB aabb, BuildObject* build_objects)
{
	uint size = end - start;
	if(size <= 1) return ~0u;

	uint best_axis = 0;
	uint best_spliting_index = 0;
	float best_spliting_cost = FLT_MAX;

	float inv_aabb_sa = 1.0f / aabb.surface_area();

	uint axis = aabb.longest_axis();
	for (axis = 0; axis < 3; ++axis)
	{
		_BuildObjectComparatorSpacial comparator(axis);
		std::sort(build_objects + start, build_objects + end, comparator);

		std::vector<float> cost_left(size);
		std::vector<float> cost_right(size);

		AABB left_aabb, right_aabb;
		float left_cost_sum = 0.0f, right_cost_sum = 0.0f;

		for (uint i = 0; i < size; ++i)
		{
			cost_left[i] = left_cost_sum * left_aabb.surface_area() * inv_aabb_sa;
			left_cost_sum += build_objects[start + i].cost;
			left_aabb.add(build_objects[start + i].aabb);

		}
		cost_left[0] = 0.0f;

		for(uint i = size - 1; i < size; --i)
		{
			right_cost_sum += build_objects[start + i].cost;
			right_aabb.add(build_objects[start + i].aabb);
			cost_right[i] = right_cost_sum * right_aabb.surface_area() * inv_aabb_sa;
		}

		for (uint i = 0; i < size; ++i)
		{
			float cost = aabb.cost() + cost_left[i] + cost_right[i];
			if (cost < best_spliting_cost)
			{
				best_spliting_index = start + i;
				best_spliting_cost = cost;
				best_axis = axis;
			}
		}
	}
	if(axis == 3) axis = 2;

	if(axis != best_axis)
	{
		_BuildObjectComparatorSpacial comparator(best_axis);
		std::sort(build_objects + start, build_objects + end, comparator);
	}

	if (best_spliting_index == start)
	{
		if (start - end <= max_children) return ~0;
		else                             return (start + end) / 2;
	}

	return best_spliting_index;
}