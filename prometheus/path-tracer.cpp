#include "path-tracer.hpp"


typedef struct MyData {
	int val1;
	int val2;
} MYDATA, * PMYDATA;



PathTracer::PathTracer(Scene* scene, Camera* camera) : _scene(scene), _camera(camera),
#ifdef _DEBUG
	_threads(1, nullptr),
#else
	_threads(std::thread::hardware_concurrency(), nullptr),
#endif
	_barrier(_threads.size())
{
	set_samples_per_pixel(16);

	_continuing = true;
	_render = false;
	done = true;

	generate_tiles();

	for (uint i = 0; i < _threads.size(); ++i)
		_threads[i] = _new std::thread(&PathTracer::_thread_work, this, i);

	_thread_stats.resize(_threads.size());

	packed_nodes = _new PackedBVHNode[_scene->mesh.bvh->nodes.size()];
	gen_packed_bvh_4(*_scene->mesh.bvh, packed_nodes);
}

PathTracer::~PathTracer()
{
	_continuing = false;

	for(std::thread* thread : _threads)
		thread->join();

	for(std::thread* thread : _threads)
		delete thread;

	delete[] packed_nodes;
}

void PathTracer::generate_tiles()
{
	tiles.clear();
	for(uint y = 0; y < _camera->sensor_res.y; y += TILE_SIZE)
		for (uint x = 0; x < _camera->sensor_res.x; x += TILE_SIZE)
		{
			uint32_t morton = 0x0;
			for (uint i = 0; i < 16; ++i)
				morton |= (((x >> i) & 0x1) | (((y >> i) & 0x1) << 1)) << (i * 2);

			tiles.emplace_back(x, y, morton);
		}

	std::sort(tiles.begin(), tiles.end());

	tile_update_mask.resize(tiles.size(), false);
}

void PathTracer::render()
{
	_current_tile = 0u;
	_render = true;
	done = false;

	//while(!_done) std::this_thread::yield();
}

void PathTracer::_thread_work(uint thread_index)
{
	while (1)
	{
		while (!_render)
		{
			if (!_continuing) return;
			_mm_pause();
		}

		if (ray_cast) SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);

		_barrier.arrive_and_wait();
		_render = false;

		for (uint j = 0; j < 8; ++j)
			_thread_stats[thread_index].counters[j] = 0;

		uint tile;
		while ((tile = _current_tile.fetch_add(1)) < tiles.size())
		{
			if (ray_cast) _cast_tile(tiles[tile].x, tiles[tile].y, thread_index);
			else
			{
				_trace_tile(tiles[tile].x, tiles[tile].y, thread_index);
				std::atomic_thread_fence(std::memory_order_acq_rel);
				tile_update_mask[tile] = true;
			}
		}

		_barrier.arrive_and_wait();
		done = true;

		SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_NORMAL);
	}
}

void PathTracer::_cast_tile(uint tile_x, uint tile_y, uint thread_index)
{
	glm::vec3 tile_frame_buffer[TILE_SIZE * TILE_SIZE];
	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint frame_x = tile_x + x;
			uint frame_y = tile_y + y;
			uint frame_index = frame_y * _camera->sensor_res.x + frame_x;
			RandomNumberGenerator rng(frame_index);

			Ray ray = _camera->generate_ray({ frame_x, frame_y }, rng, false);
			Hit hit; hit.t = ray.t_max;

			glm::vec3 color(0.0f); _thread_stats[thread_index].ray_count++;
			if(intersect(ray, packed_nodes, _scene->mesh, hit))
			{
				glm::vec3 wo = -glm::normalize(ray.d);
				SurfaceInteraction interaction = _scene->gen_interaction(hit);
				color += interaction.emission + interaction.albedo * glm::dot(wo, interaction.n);
			}

			uint tile_index = y * TILE_SIZE + x;
			tile_frame_buffer[tile_index] = color;
		}
	}

	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint tile_index = y * TILE_SIZE + x;
			uint frame_index = (tile_y + y) * _camera->sensor_res.x + (tile_x + x);
			_camera->frame_buffer[frame_index] = tile_frame_buffer[tile_index];
		}
	}
}

#include "volume.hpp"

void PathTracer::_trace_tile(uint tile_x, uint tile_y, uint thread_index)
{
	Volume volume;
	volume.max_density = 0.5f;
	
	glm::vec3 tile_frame_buffer[TILE_SIZE * TILE_SIZE];
	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint frame_x = tile_x + x;
			uint frame_y = tile_y + y;
			uint frame_index = frame_y * _camera->sensor_res.x + frame_x;
			RandomNumberGenerator rng(frame_index);

			glm::vec3 color(0.0f);
			for (uint i = 0; i < _samples_per_pixel; ++i)
			{
				float throughput = 1.0f, radiance = 0.0f;
				uint lambda = rng.sample_spectrum();
				Ray ray = _camera->generate_ray({ frame_x, frame_y }, rng);
				ray.d = glm::normalize(ray.d);

				float nee_weight = 0.0f;
				for (uint j = 0; j < _max_bounces; ++j)
				{
					Hit hit; hit.t = ray.t_max;
					_thread_stats[thread_index].ray_count++;
					if (intersect(ray, packed_nodes, _scene->mesh, hit)) 
					{
						glm::vec3 pos, wi, wo = -ray.d;
						//if (volume.intersect(ray, hit, rng))
						//{
						//	VolumeInteraction interaction; interaction.albedo = glm::vec3(1.0f);
						//	throughput *= interaction.sample_bsdf(wo, lambda, rng, wi);
						//
						//	pos = ray.o + ray.d * hit.t;
						//}
						//else
						{
							SurfaceInteraction interaction = _scene->gen_interaction(hit);
							if (nee_weight < 1.0f) radiance += (1.0f - nee_weight) * throughput * interaction.sample_radiance(lambda);

							pos = ray.o + ray.d * hit.t;

							/*
							//nee_weight = 0.0f;
							if (nee_weight > 0.0f)
							{
								Hit light_hit;
								float light_prob = _scene->sample_mesh_light(pos, rng, light_hit, wi);
								Ray light_ray(pos, ray.t_min, wi, light_hit.t); uint light_id = light_hit.id;
								light_hit.t = light_ray.t_max;
								intersect(light_ray, packed_nodes, _scene->mesh, light_hit); _thread_stats[thread_index].ray_count++;
								if (light_id == light_hit.id && !volume.intersect(light_ray, light_hit, rng))
								{
									SurfaceInteraction light_interaction = _scene->gen_interaction(light_hit);
									radiance += throughput * nee_weight * light_prob * interaction.evaluate_bsdf(wo, wi, lambda) * light_interaction.sample_radiance(lambda);
								}
							}
							*/

							throughput *= interaction.sample_bsdf(wo, lambda, rng, wi);
						}
						
						ray.o = pos;
						ray.d = wi;

						if (throughput == 0.0f) break;
					}
					else
					{
						//radiance += throughput * _scene->sample_background(ray.d, lambda);
						break;
					}
				}

				color += Camera::sensor_response(lambda) * radiance;
			}

			uint tile_index = y * TILE_SIZE + x;
			tile_frame_buffer[tile_index] = color * _inv_samples_per_pixel;
		}
	}

	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint tile_index = y * TILE_SIZE + x;
			uint frame_index = (tile_y + y) * _camera->sensor_res.x + (tile_x + x);
			_camera->frame_buffer[frame_index] = tile_frame_buffer[tile_index];
		}
	}
}