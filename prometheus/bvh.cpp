#include "bvh.hpp"


uint BVH::_BuildEvent::split_build_objects(BuildObject* build_objects)
{
#if 1
	uint size = end - start;
	if(size < 64) return split_build_objects_sah(build_objects);
	else          return split_build_objects_radix(build_objects);
#else
	return split_build_objects_sah(build_objects);
#endif
}

uint BVH::_BuildEvent::split_build_objects_sah(BuildObject* build_objects)
{
	uint size = end - start;
	if(size <= 1) return ~0u;

	uint best_axis = 0;
	uint best_spliting_index = start;
	float best_spliting_cost = FLT_MAX;

	uint axis;
	for(axis = 0; axis < 3; ++axis)
	{
		_BuildObjectComparatorSpacial comparator(axis);
		std::sort(build_objects + start, build_objects + end, comparator);

		std::vector<float> cost_left(size);
		std::vector<float> cost_right(size);

		AABB left_aabb, right_aabb;
		float left_cost_sum = 0.0f, right_cost_sum = 0.0f;

		for(uint i = 0; i < size; ++i)
		{
			cost_left[i] = left_cost_sum * left_aabb.surface_area();
			left_cost_sum += build_objects[start + i].cost;
			left_aabb.add(build_objects[start + i].aabb);

		}
		cost_left[0] = 0.0f;

		for(uint i = size - 1; i < size; --i)
		{
			right_cost_sum += build_objects[start + i].cost;
			right_aabb.add(build_objects[start + i].aabb);
			cost_right[i] = right_cost_sum * right_aabb.surface_area();
		}

		float inv_aabb_sa = 1.0f / left_aabb.surface_area();

		for(uint i = 0; i < size; ++i)
		{
			float cost = 2.0f * AABB::cost() + (cost_left[i] + cost_right[i]) * inv_aabb_sa;
			if(i == 0) cost = left_cost_sum;
			if(cost < best_spliting_cost)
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

	if(best_spliting_index == start)
	{
		if(size <= max_children) return ~0;
		else                     return (start + end) / 2;
	}

	return best_spliting_index;
}

uint  BVH::_BuildEvent::split_build_objects_radix(BuildObject* build_objects)
{
	uint size = end - start;
	if(size <= 1) return ~0u;

	uint64_t common_prefix = build_objects[start].morton_code;
	uint64_t common_prefix_size = 64;
	for(uint i = start; i < end; ++i)
	{
		uint64_t mask = common_prefix ^ build_objects[i].morton_code;
		common_prefix_size = std::min(common_prefix_size, _lzcnt_u64(mask));
	}

	//All keys are identical. An arbitrary split
	if(common_prefix_size == 64)
	{
		if(size <= max_children) return ~0u;
		else                     return (start + end) / 2;
	}

	uint64_t sort_bit_mask = 1ull << (63 - common_prefix_size);
	uint head = start;
	uint tail = end - 1;

	while(head != tail)
	{
		if(!(build_objects[head].morton_code & sort_bit_mask))
		{
			head++;
			continue;
		}

		if((build_objects[tail].morton_code & sort_bit_mask))
		{
			tail--;
			continue;
		}

		std::swap(build_objects[head], build_objects[tail]);
	}

	return head;
}

void BVH::build(std::vector<BuildObject>& build_objects, uint splits)
{
	printf("BVH%d Building\n", 1 << splits);
	nodes.clear();

	//Build morton codes for build objects
	AABB cent_aabb;
	for(auto& build_object : build_objects)
		cent_aabb.add(build_object.aabb.centroid());

	glm::vec3 scale = (cent_aabb.max + (1.0f / (1 << 20))) - cent_aabb.min;
	for(auto& build_object : build_objects)
	{
		glm::vec3 cent = build_object.aabb.centroid();
		cent = (cent - cent_aabb.min) / scale;

		uint64_t x = cent.x * (1ull << 20);
		uint64_t y = cent.y * (1ull << 20);
		uint64_t z = cent.z * (1ull << 20);

		build_object.morton_code = 0;
		build_object.morton_code |= _pdep_u64(x, 0b001001001001001001001001001001001001001001001001001001001001ull);
		build_object.morton_code |= _pdep_u64(y, 0b010010010010010010010010010010010010010010010010010010010010ull);
		build_object.morton_code |= _pdep_u64(z, 0b100100100100100100100100100100100100100100100100100100100100ull);
	}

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
		for(uint i = 0; i < splits; ++i)
		{
			std::vector<_BuildEvent> new_build_events;
			for(auto& build_event : build_events)
			{
				uint splitting_index = build_event.split_build_objects(build_objects.data());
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

	std::vector<float> costs(nodes.size(), AABB::cost());
	for(int i = nodes.size() - 1; i >= 0; --i)
	{
		if(nodes[i].data.is_leaf)
		{
			for(uint j = 0; j <= nodes[i].data.lst_chld_ofst; ++j)
			{
				uint ci = nodes[i].data.fst_chld_ind + j;
				costs[i] += build_objects[ci].cost;
			}
		}
		else
		{
			for(uint j = 0; j <= nodes[i].data.lst_chld_ofst; ++j)
			{
				uint ci = nodes[i].data.fst_chld_ind + j;
				if(costs[ci] > 1.0f)
					costs[i] += costs[ci] * nodes[ci].aabb.surface_area() / nodes[i].aabb.surface_area();
			}
		}
	}

	cost = costs[0];

	printf("BVH%d Built: %.2f\n", 1 << splits, cost);
}
