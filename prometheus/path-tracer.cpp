#include "path-tracer.hpp"

PathTracer::PathTracer(Scene* scene, Camera* camera) : _scene(scene), _camera(camera)
{

}

PathTracer::~PathTracer()
{

}

void PathTracer::render(uint mode, uint8_t* frame_buffer)
{
	const uint num_tiles_x = _camera->sensor_res.x / Tile::WIDTH;
	const uint num_tiles_y = _camera->sensor_res.y / Tile::HEIGHT;
	const uint num_tiles = num_tiles_x * num_tiles_y;
	
	rays_traced = 0;
	tiles_rendered = 0;
	tbb::parallel_for(tbb::blocked_range<int>::blocked_range(0, num_tiles), [&](tbb::blocked_range<int> r)
	{
		for(uint tile_index = r.begin(); tile_index < r.end(); ++tile_index)
		{
			Tile tile;
			tile.x = tile_index / num_tiles_y;
			tile.y = tile_index % num_tiles_y;
			tile.x *= Tile::WIDTH;
			tile.y *= Tile::HEIGHT;

			switch(mode)
			{
			case CAST:
				_cast_tile(frame_buffer, tile);
				break;
			case TRACE:
				_path_trace_tile(frame_buffer, tile);
				break;
			};

			tiles_rendered++;
		}
	});
}

glm::vec3 static tonemap(const glm::vec3& lrgb)
{
	//tonemap
	glm::vec3 out = lrgb * 0.5f;
	out = glm::max(glm::vec3(0.0f), out - glm::vec3(0.004f));
	out = (out * (6.2f * out + 0.5f)) / (out * (6.2f * out + 1.7f) + 0.06f);
	out = clamp(out, 0.0f, 1.0f);
	return out;
}

static inline void copy_pixel(glm::vec3 in, uint8_t out[4])
{
	//encode
	out[0] = (uint8_t)(in[0] * 255.0f + 0.5f);
	out[1] = (uint8_t)(in[1] * 255.0f + 0.5f);
	out[2] = (uint8_t)(in[2] * 255.0f + 0.5f);
	out[3] = (uint8_t)(1.0f * 255.0f + 0.5f);
}

void PathTracer::_cast_tile(uint8_t* frame_buffer, Tile tile)
{
	uint tile_ray_count = 0;
	for (uint y = 0; y < Tile::HEIGHT; ++y)
	{
		for (uint x = 0; x < Tile::WIDTH; ++x)
		{
			uint frame_x = tile.x + x;
			uint frame_y = tile.y + y;
			uint frame_index = frame_y * _camera->sensor_res.x + frame_x;
			RandomNumberGenerator rng(frame_index);

			Ray ray = _camera->generate_ray({ frame_x, frame_y }, rng, false);
			Hit hit; hit.t = ray.t_max;

			hit.steps = 0;
			glm::vec3 color(0.0f); tile_ray_count++;
			if(__intersect(ray, _scene->nodes, _scene->mesh, hit))
			{
				glm::vec3 wo = -glm::normalize(ray.d);
				Interaction interaction = _scene->gen_interaction(ray, hit, rng);
				color += interaction.albedo * glm::dot(wo, interaction.n);
			}
			else
			{
				color += _scene->sample_enviornment(glm::normalize(ray.d));
			}
			//color = (float)hit.steps * glm::vec3(1.0 / 256.0f);
			copy_pixel(tonemap(color), &frame_buffer[frame_index * 4]);
		}
	}
	rays_traced += tile_ray_count;
}

#include "volume.hpp"

static inline float compute_weight(float pdf0, float pdf1)
{
	float n = pdf0 * pdf0;
	float d = pdf1 * pdf1 + n;
	float w = n / d;
	return w > 0.0f ? w : 0.0f; //catch nan
}

void PathTracer::_path_trace_tile(uint8_t* frame_buffer, Tile tile)
{
	//allow samples 2 stops above clipping_point
	const float radiance_clamp = 16.0f * 100.0f / _camera->iso;

	uint tile_ray_count = 0;
	for (uint y = 0; y < Tile::HEIGHT; ++y)
	{
		for (uint x = 0; x < Tile::WIDTH; ++x)
		{
			uint frame_x = tile.x + x;
			uint frame_y = tile.y + y;
			uint frame_index = frame_y * _camera->sensor_res.x + frame_x;
			RandomNumberGenerator rng(((uint)frame_index + 314159u * frames_accumulated));

			glm::vec3 sensor_response(0.0f), albedo(0.0f);
			for (uint i = 0; i < samples_per_pixel; ++i)
			{
				float attenuation = 1.0f, radiance = 0.0f, brdf_pdf = 1.0f, ml_pdf = 0.0f, ev_pdf = 0.0f, lambda_pdf = 1.0f, ml_weight = 0.0f, ev_weight = 0.0f;;
				Ray ray = _camera->generate_ray({ frame_x, frame_y }, rng); ray.d = glm::normalize(ray.d); //must be normalized to preform volume intersection
				uint lambda = _camera->generate_lambda({frame_x, frame_y}, rng, lambda_pdf);
				

				Hit hit;
				for (uint j = 0; j < max_bounces; ++j)
				{
					hit.t = ray.t_max;
					bool instersected = __intersect(ray, _scene->nodes, _scene->mesh, hit); tile_ray_count++;

					Interaction interaction;
					if(j == 0)
					{
						if(instersected)
						{
							Interaction interaction = _scene->gen_interaction(ray, hit, rng);
							albedo += lrgb_to_xyz(interaction.albedo);
						}
						else
						{
							//background
							albedo += lrgb_to_xyz(_scene->sample_enviornment(ray.d));
						}
					}

					if(_scene->volume.intersect(ray, lambda, hit, rng))
					{
						j = std::max(j, max_bounces - 4);
						instersected = true;
					}

					if(instersected)
					{
						interaction = _scene->gen_interaction(ray, hit, rng);
						if(interaction.type == EMISIVE)
						{
							float brdf_weight = 1.0f - ml_weight;
							radiance += brdf_weight * attenuation * interaction.sample_radiance(lambda);
							break;
						}

						if(j + 1 >= max_bounces) break;

						glm::vec3 pos = ray.o + ray.d * hit.t, wo = -ray.d, wi;
						float bsdf_attenuation = interaction.sample_bsdf(wo, lambda, rng, wi, brdf_pdf);

						if(use_nee)
						{
						#if 0
							//mesh light NEE
							Hit ml_hit; glm::vec3 ml_wi;
							_scene->sample_mesh_light(pos, rng, ml_hit, ml_wi, ml_pdf);
							ml_weight = compute_weight(ml_pdf, brdf_pdf);
							ml_weight = 1.0;
							if(ml_weight > 0.0f && glm::dot(interaction.n, ml_wi) > 0.0f)
							{
								Ray ml_ray = {pos, ray.t_min, ml_wi, ml_hit.t}; uint light_id = ml_hit.id;


								__intersect(ml_ray, _scene->nodes, _scene->mesh, ml_hit); tile_ray_count++;
								if(light_id == ml_hit.id)
								{
									Interaction l_interaction = _scene->gen_interaction(ml_ray, ml_hit, rng);
									radiance += ml_weight * attenuation *
										interaction.evaluate_bsdf(wo, ml_wi, lambda) *
										//_scene->volume.compute_attenuation(ml_hit.t, lambda) *
										l_interaction.sample_radiance(lambda) / ml_pdf;
								}
							}
						#endif

						#if 0
							//ev map NEE
							glm::vec3 ev_value; glm::vec3 ev_wi;
							_scene->sample_enviorment_light(rng, ev_value, ev_wi, ev_pdf);
							ev_weight = compute_weight(ev_pdf, brdf_pdf);
							if(ev_weight > 0.0f && glm::dot(interaction.n, ev_wi) >= 0.0f)
							{
								Ray ev_ray = {pos, ray.t_min, ev_wi, ray.t_max};
								Hit ev_hit; ev_hit.t = ray.t_max;

								tile_ray_count++;
								if(!__intersect(ev_ray, _scene->nodes, _scene->mesh, ev_hit))
								{
									radiance += ev_weight * attenuation *
										interaction.evaluate_bsdf(wo, ev_wi, lambda) *
										//_scene->volume.compute_attenuation(ev_hit.t, lambda) *
										d65[lambda] * glm::dot(ev_value, bias_rgb[lambda]) / ev_pdf;
								}
							}
						#endif
						}
								
						attenuation *= bsdf_attenuation;
						ray.o = pos;
						ray.d = wi;

						if(brdf_pdf <= 0.0f) break;
						if (attenuation <= 0.0f) break;
					}
					else
					{
						float brdf_weight = 1.0f - ev_weight;
						radiance += brdf_weight * attenuation * d65[lambda] * 
							glm::dot(_scene->sample_enviornment(ray.d), bias_rgb[lambda]);
						break;
					}
				}

				sensor_response += _camera->linear_sensor_response(radiance / lambda_pdf, lambda);
			}

			if(frames_accumulated > 0)
			{
				float sample_weight = 1.0f / (1.0f + frames_accumulated);
				_camera->sensor_response_buffer[frame_index] = glm::mix(_camera->sensor_response_buffer[frame_index], sensor_response, sample_weight);
			}
			else
			{
				_camera->albedo_buffer[frame_index] = glm::clamp(albedo / static_cast<float>(samples_per_pixel), 0.0f, 1.0f);
				_camera->sensor_response_buffer[frame_index] = sensor_response / static_cast<float>(samples_per_pixel);
			}

			if(frame_buffer) _camera->copy_pixel(frame_index, &frame_buffer[frame_index * 4]);
		}
	}
	rays_traced += tile_ray_count;
}