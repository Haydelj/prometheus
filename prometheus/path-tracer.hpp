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

	std::atomic_uint64_t ray_count{0};
	bool done{false};

	bool use_nee{true};
	uint frames_accumulated{0};
	bool ray_cast{false};
	std::vector<Tile> tiles;
	std::vector<bool> tile_update_mask;

private:
	uint _samples_per_pixel;
	uint _max_bounces;

	Scene* _scene;
	Camera* _camera;

public:
	PathTracer(Scene* scene, Camera* camera);
	~PathTracer();
	void render();
	void generate_tiles();
	void set_samples_per_pixel(uint samples) { _samples_per_pixel = samples; }
	void set_max_bounces(uint bounces) { _max_bounces = bounces; }

private:
	void _trace();
	void _cast();

	void _trace_tile(uint tile_x, uint tile_y);
	void _cast_tile(uint tile_x, uint tile_y);
};