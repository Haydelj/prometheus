#pragma once
#include "stdafx.hpp"

#include "scene.hpp"
#include "camera.hpp"
#include "tbb/tbb.h"

const static std::string mode_name[] =
{
	"CAST",
	"PT",
	"BPT",
	"RIS",
	"ReSTIR",
};

class PathTracer
{
public:
	enum Mode
	{
		CAST,
		PT,
		BPT,
		RIS,
		RESTIR,
		NUM_MODES,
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

	uint samples_per_pixel{16};
	uint max_bounces{16};

	struct Sample
	{
		glm::vec3 p{0.0f};
		float W{0.0f};
	};

	struct Reservoir
	{
		Sample y;
		float w_sum{0.0f}; //sum of all weights
		uint c{0};
		bool add_sample(const Sample& xi, float wi, RandomNumberGenerator& rng, uint ci = 1)
		{
			c += ci;
			w_sum += wi;
			if(rng.randf() < wi / w_sum)
			{
				y = xi;
				return true;
			}
			return false;
		}
		bool is_valid() { return w_sum > 0.0f; }
	};

	struct G
	{
		glm::vec3 p{0.0f};
		glm::vec3 n{0.0f};
		Reservoir r{};
	};

	G* g_buffer0;
	const G* g_buffer1;

private:
	Scene* _scene;
	Camera* _camera;

public:
	PathTracer(Scene* scene, Camera* camera);
	~PathTracer();

	void render(uint mode, uint8_t* frame_buffer);

private:
	void _ray_cast(uint8_t* frame_buffer, uint x, uint y);
	void _restir(uint8_t* frame_buffer, uint x, uint y, bool use_restir, MeshLight::Sample* samples);
	void _path_trace(uint8_t* frame_buffer, uint x, uint y, bool use_nee, uint& ray_cnt);
};