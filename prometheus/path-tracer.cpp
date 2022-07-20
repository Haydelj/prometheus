#include "path-tracer.hpp"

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

	_tile_size = 8u;
	for(uint y = 0; y < _camera->sensor_res.y; y += _tile_size)
		for(uint x = 0; x < _camera->sensor_res.x; x += _tile_size)
			_tiles.emplace_back(x, y);

	for(uint i = 0; i < _threads.size(); ++i)
		_threads[i] = _new std::thread(&PathTracer::_thread_work, this, i);

	_thread_stats.resize(_threads.size());
}

PathTracer::~PathTracer()
{
	_continuing = false;

	for(std::thread* thread : _threads)
		thread->join();

	for(std::thread* thread : _threads)
		delete thread;
}

void PathTracer::generate_tiles()
{
	_tiles.clear();
	for(uint y = 0; y < _camera->sensor_res.y; y += _tile_size)
		for(uint x = 0; x < _camera->sensor_res.x; x += _tile_size)
			_tiles.emplace_back(x, y);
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
	while(_continuing)
	{
		if(_render)
		{
			_thread_stats[thread_index].ray_count = 0;
			
			_barrier.arrive_and_wait();
			_render.store(false, std::memory_order_relaxed);

			uint tile;
			while((tile = _current_tile.fetch_add(1)) < _tiles.size())
			{
				uint64_t num_rays = 0;
				for(uint y = 0; y < _tile_size; ++y)
					for(uint x = 0; x < _tile_size; ++x)
						if(ray_cast) _cast_pixel(_tiles[tile].x + x, _tiles[tile].y + y);
						else         _trace_pixel(_tiles[tile].x + x, _tiles[tile].y + y);
			}

			_barrier.arrive_and_wait();
			done.store(true, std::memory_order_relaxed);
		}
		else std::this_thread::yield();
	}
	return;
}

void PathTracer::_cast_pixel(uint x, uint y)
{
	uint index = y * _camera->sensor_res.x + x;
	RandomNumberGenerator rng(index);

	glm::vec3 color(0.0f);

	uint lambda = rng.sample_spectrum();
	Ray ray = _camera->generate_ray({x, y}, rng, false);
	ray.d = glm::normalize(ray.d);

	Hit hit; hit.t = ray.t_max;
	if(intersect(ray, *_scene->mesh.bvh, _scene->mesh, hit))
	{
		glm::vec3 wo = -ray.d;
		glm::vec3 pos = ray.o + ray.d * hit.t;
		SurfaceInteraction interaction = _scene->gen_interaction(hit);

		//color += glm::vec3(interaction.sample_bsdf(wo, lambda, rng).w);
		color += interaction.emission + interaction.albedo * glm::dot(wo, interaction.n);
	}

	_camera->frame_buffer[index] = color;
}


void PathTracer::_trace_pixel(uint x, uint y)
{
	uint index = y * _camera->sensor_res.x + x;
	RandomNumberGenerator rng(index);

	glm::vec3 color(0.0f);
	for(uint i = 0; i < _samples_per_pixel; ++i)
	{
		float throughput = 1.0f, radiance = 0.0f;
		uint lambda = rng.sample_spectrum();
		Ray ray = _camera->generate_ray({x, y}, rng);
		ray.d = glm::normalize(ray.d);

		float nee_weight = 0.0f;
		for(uint j = 0; j < _max_bounces; ++j)
		{
			Hit hit; hit.t = ray.t_max;
			if(intersect(ray, *_scene->mesh.bvh, _scene->mesh, hit))
			{
				glm::vec3 wo = -ray.d;
				glm::vec3 pos = ray.o + ray.d * hit.t;
				SurfaceInteraction interaction = _scene->gen_interaction(hit);
				if(nee_weight < 1.0f) radiance += (1.0f - nee_weight) * throughput * interaction.sample_radiance(lambda);

				nee_weight = 1.0f;

				glm::vec3 wi;
				if(nee_weight > 0.0f)
				{
					Hit light_hit; 
					float light_prob = _scene->sample_mesh_light(pos, rng, light_hit, wi);
					Ray light_ray(pos, ray.t_min, wi, light_hit.t); uint light_id = light_hit.id;
					light_hit.t = light_ray.t_max;
					intersect(light_ray, *_scene->mesh.bvh, _scene->mesh, light_hit);
					if(light_id == light_hit.id)
					{
						SurfaceInteraction light_interaction = _scene->gen_interaction(light_hit);
						radiance += throughput * nee_weight * light_prob * interaction.evaluate_bsdf(wo, wi, lambda) * light_interaction.sample_radiance(lambda);
					}
				}

				throughput *= interaction.sample_bsdf(wo, lambda, rng, wi);
				ray.o = pos;
				ray.d = wi;

				if(throughput == 0.0f) break;
			}
			else
			{
				//radiance += throughput * _scene->sample_background(ray.d, lambda);
				break;
			}
		}

		color += Camera::sensor_response(lambda) * radiance;
	}
	_camera->frame_buffer[index] = color * _inv_samples_per_pixel;

	/*
	uint index = y * _width + x;
	uint64_t num_rays_traced = 0;
	for (uint i = 0; i < _samples_per_pixel; ++i)
	{
		Path path(index + i * 1024 * 1024 * 4);

		_scene->camera->generate_path({x, y}, path);

		for(path.depth = 0; path.depth < 16; ++path.depth)
		{
			path.hit.t = path.ray.t_max; path.ray.inv_d = 1.0f / path.ray.d;
			_scene->intersect(path.ray, path.hit); ++num_rays_traced;

			if(path.get_volume()->scatter(path))
			{

			}
			else if (path.hit.t < path.ray.t_max)
			{
				if(!path.hit.surface->scatter(path)) break;
			}
			else 
			{
				_scene->background->sample(path);
				break;
			}
			//if(russian_roulette(path)) break;
		}

		_scene->camera->sensor->accumulate_exposure(path.radiance, path.lambda0, {x, y});
	}

	_scene->camera->sensor->normalize_exposure({x, y}, _samples_per_pixel);
	return num_rays_traced;
	*/
}