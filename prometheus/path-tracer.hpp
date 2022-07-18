#pragma once
#include "stdafx.hpp"

#include "scene.hpp"
#include "camera.hpp"
#include "intersect.hpp"

class PathTracer
{
public:
	bool ray_cast{true};
	std::atomic_bool done;

private:
	struct _Tile
	{
		uint x;
		uint y;
	};

	struct ThreadStats
	{
		uint64_t ray_count;
	};

	uint _samples_per_pixel;
	float _inv_samples_per_pixel;
	uint _max_bounces;

	uint _tile_size;
	std::vector<_Tile> _tiles;
	std::vector<std::thread*> _threads;
	std::vector<ThreadStats> _thread_stats;
	std::barrier<std::_No_completion_function> _barrier;

	std::atomic_uint _current_tile;
	std::atomic_bool _render;
	std::atomic_bool _continuing;

	Scene* _scene;
	Camera* _camera;
	BVH* _bvh;

public:
	PathTracer(Scene* scene, Camera* camera);
	~PathTracer();
	void render();
	void generate_tiles();
	void set_samples_per_pixel(uint samples) { _samples_per_pixel = samples; _inv_samples_per_pixel = 1.0f / samples; }
	void set_max_bounces(uint bounces) { _max_bounces = bounces; }

private:
	void _trace_pixel(uint x, uint y);
	void _cast_pixel(uint x, uint y);
	void _thread_work(uint thread_index);
};