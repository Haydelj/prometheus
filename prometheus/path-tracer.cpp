#include "path-tracer.hpp"


typedef struct MyData {
	int val1;
	int val2;
} MYDATA, * PMYDATA;



PathTracer::PathTracer(Scene* scene, Camera* camera) : _scene(scene), _camera(camera),
#ifdef _DEBUG
	_threads(1, nullptr),
#else
	_threads(std::thread::hardware_concurrency() - 1, nullptr),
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

			if(__intersect(ray, _scene->packed_nodes, _scene->mesh, hit))
			{
				glm::vec3 wo = -glm::normalize(ray.d);
				Interaction interaction = _scene->gen_interaction(ray, hit);
				//color += interaction.n * 0.5f + 0.5f;
				color += interaction.albedo * glm::dot(wo, interaction.n) + interaction.emission;
			}

			uint tile_index = y * TILE_SIZE + x;
			tile_frame_buffer[tile_index] = lrgb_to_xyz(color);
		}
	}

	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint tile_index = y * TILE_SIZE + x;
			uint frame_index = (tile_y + y) * _camera->sensor_res.x + (tile_x + x);
			_camera->clean_data_buffer[frame_index] = tile_frame_buffer[tile_index];
		}
	}
}

#include "volume.hpp"

/*
float PathTracer::preform_nee(const Interaction& interaction, const glm::vec3& pos, const glm::vec3 wo, uint lambda, RandomNumberGenerator& rng)
{
	Hit light_hit;
	glm::vec3 wi;
	float light_pdf = _scene->sample_mesh_light(pos, rng, light_hit, wi);
	Ray light_ray(pos, ray.t_min, wi, light_hit.t); uint light_id = light_hit.id;
	light_hit.t = light_ray.t_max;
	intersect(light_ray, packed_nodes, _scene->mesh, light_hit); _thread_stats[thread_index].ray_count++;
	if (light_id == light_hit.id && !volume.intersect(light_ray, light_hit, rng))
	{
		Interaction light_interaction = _scene->gen_interaction(light_ray, light_hit);
		return interaction.evaluate_bsdf(wo, wi, lambda) * light_interaction.sample_radiance(lambda) / light_pdf;
	}
	return 0.0f;
}
*/

static inline float compute_weight(float pdf0, float pdf1)
{
	float n = pdf0 * pdf0;
	float d = pdf1 * pdf1 + n;
	float w = n / d;
	return w > 0.0f ? w : 0.0f; //catch nan
}

void PathTracer::_trace_tile(uint tile_x, uint tile_y, uint thread_index)
{
	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint frame_x = tile_x + x;
			uint frame_y = tile_y + y;
			uint frame_index = frame_y * _camera->sensor_res.x + frame_x;
			RandomNumberGenerator rng(((uint)frame_index + 314159u * frames_accumulated));

			//allow samples 2 stops above clipping_point
			glm::vec3 radiance_clamp = std::exp2f(2.0f) * glm::vec3(1.0f) * (4.0f * 100.0f / _camera->_iso);

			uint num_primary_samples = 0;
			glm::vec3 color(0.0f), albedo(0.0f);
			for (uint i = 0; i < _samples_per_pixel; ++i)
			{
				float throughput = 1.0f, radiance = 0.0f, brdf_pdf = 1.0f, light_pdf = 0.0f, lambda_pdf = 1.0f, light_weight = 0.0f;
				Ray ray;  Hit hit; uint lambda = _scene->gen_lambda(rng, lambda_pdf);

				ray = _camera->generate_ray({ frame_x, frame_y }, rng);
				ray.d = glm::normalize(ray.d);

				const float diffusion_strength = 0.05f;
				if(diffusion_strength > 0.0f) 
				{
					Interaction interaction;
					interaction.type = VOLUME;
					interaction.albedo = glm::vec3(1.0f);
					interaction.emission = glm::vec3(0.0f);
					interaction.phase = MEI;
					interaction.anisotropy = 0.95f;

					glm::vec3 pos = ray.o, wo = -ray.d, wi;
					float bsdf_throughput = 0.0f;
					do
						bsdf_throughput = interaction.sample_bsdf(wo, lambda, rng, wi, brdf_pdf);
					while(glm::dot(wo, wi) > 0.0f); //ignore backscattering
					brdf_pdf *= diffusion_strength;

				#if 1
					Hit light_hit; glm::vec3 lwi;
					_scene->sample_mesh_light(pos, rng, light_hit, lwi, light_pdf);
					light_weight = compute_weight(light_pdf, brdf_pdf);

					Ray light_ray(pos, ray.t_min, lwi, light_hit.t); uint light_id = light_hit.id;
					__intersect(light_ray, _scene->packed_nodes, _scene->mesh, light_hit); _thread_stats[thread_index].ray_count++;

					if(light_id == light_hit.id && glm::dot(wo, lwi) < 0.0f) radiance += diffusion_strength * light_weight * throughput * interaction.evaluate_bsdf(wo, lwi, lambda) *
						_scene->volume.compute_attenuation(light_hit.t, lambda) * _scene->gen_interaction(light_ray, light_hit).sample_radiance(lambda) / light_pdf;
					else light_weight = light_pdf = 0.0f;
				#endif

					if(rng.randf() < diffusion_strength)
					{
						throughput *= bsdf_throughput; //should be 1
						ray.o = pos;
						ray.d = wi;
					}
				}
				
				for (uint j = 0; j < _max_bounces; ++j)
				{
					if (std::isnan(glm::length2(ray.d))) break; //TODO find where nan is coming from

					hit.t = ray.t_max;
					bool instersected = __intersect(ray, _scene->packed_nodes, _scene->mesh, hit); _thread_stats[thread_index].ray_count++;

					if(j == 0)
					{
						if(instersected)
						{
							Interaction interaction = _scene->gen_interaction(ray, hit);
							albedo += lrgb_to_xyz(interaction.albedo + interaction.emission);
						}
						else
						{
							//background
						}
					}

					instersected |= _scene->volume.intersect(ray, lambda, hit, rng);

					if (instersected)
					{
						Interaction interaction = _scene->gen_interaction(ray, hit);
						if(interaction.type == VOLUME) radiance += throughput * interaction.sample_radiance(lambda);
						else
						{
							float brdf_weight = 1.0f - light_weight;
							radiance += brdf_weight * throughput * interaction.sample_radiance(lambda);
						}

						glm::vec3 pos = ray.o + ray.d * hit.t, wo = -ray.d, wi;
						float bsdf_throughput = interaction.sample_bsdf(wo, lambda, rng, wi, brdf_pdf);

					#if 1
						Hit light_hit; glm::vec3 lwi;
						_scene->sample_mesh_light(pos, rng, light_hit, lwi, light_pdf);
						light_weight = compute_weight(light_pdf, brdf_pdf);

						Ray light_ray(pos, ray.t_min, lwi, light_hit.t); uint light_id = light_hit.id;
						__intersect(light_ray, _scene->packed_nodes, _scene->mesh, light_hit); _thread_stats[thread_index].ray_count++;

						if (light_id == light_hit.id) radiance += light_weight * throughput * interaction.evaluate_bsdf(wo, lwi, lambda) *
							 _scene->volume.compute_attenuation(light_hit.t, lambda) * _scene->gen_interaction(light_ray, light_hit).sample_radiance(lambda) / light_pdf;
						else light_weight = light_pdf = 0.0f;
					#endif
								
						throughput *= bsdf_throughput;
						ray.o = pos;
						ray.d = wi;

						if (throughput < 0.001f) break;
					}
					else
					{
						radiance += throughput * _scene->sample_background(ray.d, lambda);
						break;
					}
				}

				if (!std::isnan(radiance)) //TODO: track down where the nans are propagating from
					color += glm::clamp(Camera::sensor_response(lambda) * radiance / lambda_pdf, glm::vec3(0.0f), radiance_clamp);
			}

			if(frames_accumulated > 0)
			{
				float sample_weight = 1.0f / (1.0f + frames_accumulated);
				_camera->clean_data_buffer[frame_index] = glm::mix(_camera->clean_data_buffer[frame_index], color / static_cast<float>(_samples_per_pixel), sample_weight);
			}
			else
			{
				_camera->albedo_buffer[frame_index] = glm::clamp(albedo / static_cast<float>(_samples_per_pixel), 0.0f, 1.0f);
				_camera->clean_data_buffer[frame_index] = color / static_cast<float>(_samples_per_pixel);
			}
		}
	}
}