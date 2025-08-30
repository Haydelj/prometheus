#pragma once
#include "stdafx.hpp"

#include "scene.hpp"
#include "camera.hpp"
#include "tbb/tbb.h"


class PathTracer
{
public:
	enum Mode
	{
		CAST,
		TRACE,
	};

	struct Tile
	{
		const static uint WIDTH = 8u;
		const static uint HEIGHT = 8u;
		const static uint SIZE = WIDTH * HEIGHT;

		uint16_t x;
		uint16_t y;
	};

	std::atomic_uint32_t tiles_rendered{0};
	std::atomic_uint64_t rays_traced{0};
	uint frames_accumulated{0};

	bool use_nee{true};
	uint samples_per_pixel{16};
	uint max_bounces{16};

private:
	Scene* _scene;
	Camera* _camera;

public:
	PathTracer(Scene* scene, Camera* camera);
	~PathTracer();

	void render(uint mode, uint8_t* frame_buffer);

private:
	void _cast_tile(uint8_t* frame_buffer, Tile tile);
	void _path_trace_tile(uint8_t* frame_buffer, Tile tile);
};