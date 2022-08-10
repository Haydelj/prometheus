#pragma once
#include "stdafx.hpp"

#include "scene.hpp"
#include "camera.hpp"
#include "intersect-opt0.hpp"

#define TILE_SIZE 8u

class PathTracer
{
public:
	struct alignas(8) Tile
	{
		uint16_t x;
		uint16_t y;
		uint32_t morton;
		bool operator<(const Tile& other) const { return morton < other.morton; }
	};

	union alignas(64) ThreadStats
	{
		struct
		{
			uint64_t ray_count;
		};
		uint64_t counters[8];
	};

	bool ray_cast{true};
	bool done;
	std::vector<Tile> tiles;
	std::vector<bool> tile_update_mask;
	PackedBVHNode* packed_nodes;

private:
	uint _samples_per_pixel;
	float _inv_samples_per_pixel;
	uint _max_bounces;

	std::vector<std::thread*> _threads;
	std::vector<ThreadStats> _thread_stats;
	std::barrier<std::_No_completion_function> _barrier;

	std::atomic_uint _current_tile;
	bool _render;
	bool _continuing;

	Scene* _scene;
	Camera* _camera;

public:
	PathTracer(Scene* scene, Camera* camera);
	~PathTracer();
	void render();
	void generate_tiles();
	void set_samples_per_pixel(uint samples) { _samples_per_pixel = samples; _inv_samples_per_pixel = 1.0f / samples; }
	void set_max_bounces(uint bounces) { _max_bounces = bounces; }
	ThreadStats get_stats()
	{
		ThreadStats stats;
		for (uint j = 0; j < 8; ++j)
			stats.counters[j] = 0;

		for (uint i = 0; i < _threads.size(); ++i)
			for (uint j = 0; j < 8; ++j)
				stats.counters[j] += _thread_stats[i].counters[j];

		return stats;
	}

private:
	void _trace_tile(uint tile_x, uint tile_y, uint thread_index);
	void _cast_tile(uint tile_x, uint tile_y, uint thread_index);
	void _thread_work(uint thread_index);
};