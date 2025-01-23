#include "path-tracer.hpp"
#include "tbb/tbb.h"

PathTracer::PathTracer(Scene* scene, Camera* camera) : _scene(scene), _camera(camera)
{
	set_samples_per_pixel(16);
	generate_tiles();
}

PathTracer::~PathTracer()
{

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

			tiles.emplace_back();
			tiles.back().x = x;
			tiles.back().y = y;
			tiles.back().morton = morton;
		}

	std::sort(tiles.begin(), tiles.end());

	tile_update_mask.resize(tiles.size(), false);
}

void PathTracer::render()
{
	if(ray_cast) _cast();
	else         _trace();
}

void PathTracer::_cast()
{
	tbb::parallel_for(tbb::blocked_range<int>::blocked_range(0, (int)tiles.size()), [&](tbb::blocked_range<int> r)
	{
		for(uint tile = r.begin(); tile < r.end(); ++tile)
		{
			_cast_tile(tiles[tile].x, tiles[tile].y);
		}
	});

	ray_count = _camera->sensor_res.x * _camera->sensor_res.y;
}

void PathTracer::_trace()
{
	tbb::parallel_for(tbb::blocked_range<int>::blocked_range(0, (int)tiles.size()), [&](tbb::blocked_range<int> r)
	{
		for(uint tile = r.begin(); tile < r.end(); ++tile)
		{
			_trace_tile(tiles[tile].x, tiles[tile].y);
			tile_update_mask[tile] = true;
		}
	});

	done = true;
}

void PathTracer::_cast_tile(uint tile_x, uint tile_y)
{
	uint tile_ray_count = 0;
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

			glm::vec3 color(0.0f); tile_ray_count++;

			if(__intersect(ray, _scene->packed_nodes, _scene->mesh, hit))
			{
				glm::vec3 wo = -glm::normalize(ray.d);
				Interaction interaction = _scene->gen_interaction(ray, hit, rng);
				//color += interaction.n * 0.5f + 0.5f;
				color += interaction.albedo * glm::dot(wo, interaction.n);
			}
			else
			{
				color += _scene->sample_enviornment(glm::normalize(ray.d));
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

static inline float compute_weight(float pdf0, float pdf1)
{
	float n = pdf0 * pdf0;
	float d = pdf1 * pdf1 + n;
	float w = n / d;
	return w > 0.0f ? w : 0.0f; //catch nan
}

void PathTracer::_trace_tile(uint tile_x, uint tile_y)
{
	uint tile_ray_count = 0;
	for (uint y = 0; y < TILE_SIZE; ++y)
	{
		for (uint x = 0; x < TILE_SIZE; ++x)
		{
			uint frame_x = tile_x + x;
			uint frame_y = tile_y + y;
			uint frame_index = frame_y * _camera->sensor_res.x + frame_x;
			RandomNumberGenerator rng(((uint)frame_index + 314159u * frames_accumulated));
			RandomNumberGenerator rng_alt(((uint)frame_index + 314159u * frames_accumulated));

			//allow samples 2 stops above clipping_point
			float radiance_clamp = std::exp2f(4.0f) * (4.0f * 100.0f / _camera->_iso);

			constexpr int _max_output_buckets = 1;
			glm::vec3 output_buckets[_max_output_buckets];
			for(uint i = 0; i < _max_output_buckets; ++i)
				output_buckets[i] = glm::vec3(0.0f);

			glm::vec3 albedo(0.0f);
			for (uint i = 0; i < _samples_per_pixel; ++i)
			{
				float throughput = 1.0f, radiance = 0.0f, brdf_pdf = 1.0f, ml_pdf = 0.0f, ev_pdf = 0.0f, lambda_pdf = 1.0f, ml_weight = 0.0f, ev_weight = 0.0f;;
				Ray ray;  Hit hit; uint lambda = _scene->gen_lambda(rng, lambda_pdf);

				ray = _camera->generate_ray({ frame_x, frame_y }, rng);
				ray.d = glm::normalize(ray.d);

				for (uint j = 0; j < _max_bounces; ++j)
				{
					//if (std::isnan(glm::length2(ray.d))) __debugbreak();

					hit.t = ray.t_max;
					bool instersected = __intersect(ray, _scene->packed_nodes, _scene->mesh, hit); tile_ray_count++;

					Interaction interaction;
					if(j == 0)
					{
						if(instersected)
						{
							Interaction interaction = _scene->gen_interaction(ray, hit, rng_alt);
							albedo += lrgb_to_xyz(interaction.albedo);
						}
						else
						{
							//background
							albedo += lrgb_to_xyz(_scene->sample_enviornment(ray.d));
						}

						//float diffusion_strength = 0.0f;
						//if(rng.randf() < diffusion_strength)
						//{
						//	interaction.type = MEI;
						//	interaction.albedo = glm::vec3(1.0f);
						//	interaction.anisotropy = 0.98f;
						//
						//	hit.t = ray.t_min;
						//
						//	instersected = true;
						//	goto DIFFUSION_SKIP;
						//}
					}

					instersected |= _scene->volume.intersect(ray, lambda, hit, rng);

					if(instersected)
					{
						interaction = _scene->gen_interaction(ray, hit, rng);
						if(interaction.type == EMISIVE)
						{
							float brdf_weight = 1.0f - ml_weight;
							radiance += brdf_weight * throughput * interaction.sample_radiance(lambda);
							break;
						}

						if(j + 1 >= _max_bounces) break;

					DIFFUSION_SKIP:
						glm::vec3 pos = ray.o + ray.d * hit.t, wo = -ray.d, wi;
						float bsdf_throughput = interaction.sample_bsdf(wo, lambda, rng, wi, brdf_pdf);

						if(use_nee)
						{
						#if 0
							//mesh light NEE
							Hit ml_hit; glm::vec3 ml_wi;
							_scene->sample_mesh_light(pos, rng, ml_hit, ml_wi, ml_pdf);
							ml_weight = compute_weight(ml_pdf, brdf_pdf);
							if(ml_weight > 0.0f && glm::dot(interaction.n, ml_wi) > 0.0f)
							{
								Ray ml_ray = {pos, ray.t_min, ml_wi, ml_hit.t}; uint light_id = ml_hit.id;

								__intersect(ml_ray, _scene->packed_nodes, _scene->mesh, ml_hit); tile_ray_count++;
								if(light_id == ml_hit.id)
								{
									radiance += ml_weight * throughput *
										interaction.evaluate_bsdf(wo, ml_wi, lambda) *
										_scene->volume.compute_attenuation(ml_hit.t, lambda) *
										_scene->gen_interaction(ml_ray, ml_hit, rng).sample_radiance(lambda) / ml_pdf;
								}
							}
						#endif

						#if 1
							//ev map NEE
							glm::vec3 ev_value; glm::vec3 ev_wi;
							_scene->sample_enviorment_light(rng, ev_value, ev_wi, ev_pdf);
							ev_weight = compute_weight(ev_pdf, brdf_pdf);
							if(ev_weight > 0.0f && glm::dot(interaction.n, ev_wi) > 0.0f)
							{
								Ray ev_ray = {pos, ray.t_min, ev_wi, ray.t_max};
								Hit ev_hit; ev_hit.t = ray.t_max;

								tile_ray_count++;
								if(!__intersect(ev_ray, _scene->packed_nodes, _scene->mesh, ev_hit))
								{
									radiance += ev_weight * throughput *
										interaction.evaluate_bsdf(wo, ev_wi, lambda) *
										//_scene->volume.compute_attenuation(ev_hit.t, lambda) *
										d65[lambda] * glm::dot(ev_value, bias_rgb[lambda]) / ev_pdf;
								}
							}
						#endif
						}
								
						throughput *= bsdf_throughput;
						ray.o = pos;
						ray.d = wi;

						if(brdf_pdf <= 0.0f) break;
						if (throughput <= 0.0f) break;
					}
					else
					{
						float brdf_weight = 1.0f - ev_weight;
						radiance += brdf_weight * throughput * 
							d65[lambda] * glm::dot(_scene->sample_enviornment(ray.d), bias_rgb[lambda]);
						break;
					}
				}

				//if(std::isnan(radiance)) __debugbreak(); //TODO: track down where the nans are propagating from
				glm::vec3 sample_color = Camera::sensor_response(lambda) * radiance / lambda_pdf;
				sample_color = glm::clamp(sample_color, 0.0f, radiance_clamp);
				output_buckets[i % _max_output_buckets] += sample_color;
			}

			if(frames_accumulated > 0)
			{
				float sample_weight = 1.0f / (1.0f + frames_accumulated);
				_camera->clean_data_buffer[frame_index] = glm::mix(_camera->clean_data_buffer[frame_index], output_buckets[0], sample_weight);
			}
			else
			{
				_camera->albedo_buffer[frame_index] = glm::clamp(albedo / static_cast<float>(_samples_per_pixel), 0.0f, 1.0f);

				if(_samples_per_pixel >= _max_output_buckets)
				{
					for(uint i = 0; i < _max_output_buckets; ++i)
					{
						uint _samples = (_samples_per_pixel + _max_output_buckets - i - 1) / _max_output_buckets;
						output_buckets[i] /= _samples;
					}
					
					std::sort(output_buckets, output_buckets + _max_output_buckets, [](const glm::vec3& a, const glm::vec3& b) -> bool { 
						glm::vec3 weights(1.0f, 1.0f, 1.0f);
						return glm::dot(a, weights) > glm::dot(b, weights); });

					_camera->clean_data_buffer[frame_index] = output_buckets[_max_output_buckets / 2];
				}
				else
				{
					_camera->clean_data_buffer[frame_index] = output_buckets[0] / static_cast<float>(_samples_per_pixel);
				}
			}
		}
	}

	ray_count += tile_ray_count;
}