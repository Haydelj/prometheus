#include "path-tracer.hpp"

PathTracer::PathTracer(Scene* scene, Camera* camera) : _scene(scene), _camera(camera)
{
	g_buffer0 = _new G[_camera->res.x * _camera->res.y];
	g_buffer1 = _new G[_camera->res.x * _camera->res.y];
}

PathTracer::~PathTracer()
{
	delete[] g_buffer0;
	delete[] g_buffer1;
}

void PathTracer::render(uint mode, uint8_t* frame_buffer)
{
	const uint num_tiles_x = _camera->res.x / Tile::WIDTH;
	const uint num_tiles_y = _camera->res.y / Tile::HEIGHT;
	const uint num_tiles = num_tiles_x * num_tiles_y;

	rays_traced = 0;

	if(mode == CAST)
	{
		tbb::parallel_for(tbb::blocked_range<int>::blocked_range(0, num_tiles), [&](tbb::blocked_range<int> r)
		{
			for(uint tile_index = r.begin(); tile_index < r.end(); ++tile_index)
			{
				Tile tile;
				tile.x = tile_index / num_tiles_y;
				tile.y = tile_index % num_tiles_y;
				tile.x *= Tile::WIDTH;
				tile.y *= Tile::HEIGHT;

				for(uint yo = 0; yo < Tile::HEIGHT; ++yo)
					for(uint xo = 0; xo < Tile::WIDTH; ++xo)
						_ray_cast(frame_buffer, tile.x + xo, tile.y + yo);
			}
		});
	}
	else if(mode == RESTIR)
	{
		const G* tmp = g_buffer1;
		g_buffer1 = g_buffer0;
		g_buffer0 = (G*)tmp;

		RandomNumberGenerator rng(frames_accumulated);
		tbb::parallel_for(tbb::blocked_range<int>::blocked_range(0, num_tiles), [&](tbb::blocked_range<int> r)
		{
			MeshLight::Sample samples[64];
			for(uint i = 0; i < 64; ++i)
				samples[i] = _scene->mesh_light.sample(rng);

			for(uint tile_index = r.begin(); tile_index < r.end(); ++tile_index)
			{
				Tile tile;
				tile.x = tile_index / num_tiles_y;
				tile.y = tile_index % num_tiles_y;
				tile.x *= Tile::WIDTH;
				tile.y *= Tile::HEIGHT;
				for(uint yo = 0; yo < Tile::HEIGHT; ++yo)
					for(uint xo = 0; xo < Tile::WIDTH; ++xo)
						_restir(frame_buffer, tile.x + xo, tile.y + yo, samples);
			}
		});

		_camera->get_frustum(_frustrum);
	}
	else if(mode == TRACE)
	{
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
				for(uint yo = 0; yo < Tile::HEIGHT; ++yo)
					for(uint xo = 0; xo < Tile::WIDTH; ++xo)
						_path_trace(frame_buffer, tile.x + xo, tile.y + yo);

				tiles_rendered++;
			}
		});
	}
}


static inline float balance_heuristic(float pdf0, float pdf1, uint m0 = 1, uint m1 = 1)
{
	float n = pdf0;
	float d = m0 * pdf0 + m1 * pdf1;
	if(d <= 0.0f) return 0.0f;
	return n / d;
}


static inline float power_heuristic(float pdf0, float pdf1, uint m0 = 1, uint m1 = 1)
{
	pdf0 *= pdf0;
	pdf1 *= pdf1;
	return balance_heuristic(pdf0, pdf1, m0, m1);
}

static inline void copy_pixel(glm::vec3 in, uint8_t out[4])
{
	//encode
	out[0] = (uint8_t)(in[0] * 255.0f + 0.5f);
	out[1] = (uint8_t)(in[1] * 255.0f + 0.5f);
	out[2] = (uint8_t)(in[2] * 255.0f + 0.5f);
	out[3] = (uint8_t)(1.0f * 255.0f + 0.5f);
}

void PathTracer::_ray_cast(uint8_t* frame_buffer, uint x, uint y)
{
	Camera& camera = *_camera;
	Scene& scene = *_scene;

	uint index = x + y * camera.res.x;
	RandomNumberGenerator rng(index);
	Ray ray = camera.generate_ray({x, y}, &rng, false, true); ray.d = glm::normalize(ray.d);
	Hit hit(ray);

	glm::vec3 color(0.0f);
	bool intersected = scene.intersect(ray, hit);
	if(intersected)
	{
		Interaction interaction = scene.get_interaction(ray, hit);
		if(interaction.type == EMISIVE) color += interaction.radiance();
		else color += interaction.color * glm::dot(-ray.d, interaction.n);
	}
	else
	{
		color += scene.ev_map.sample(ray.d).radiance();
	}

	copy_pixel(camera.tonemap(color), &frame_buffer[index * 4]);
}

void PathTracer::_restir(uint8_t* frame_buffer, uint x, uint y, MeshLight::Sample* samples)
{
	Camera& camera = *_camera;
	Scene& scene = *_scene;

	uint index = x + y * camera.res.x;
	RandomNumberGenerator rng(index + frames_accumulated * 27644437);

	uint lambda = camera.generate_lambda(rng);
	Ray ray = camera.generate_ray({x, y}); ray.d = glm::normalize(ray.d); //must be normalized to preform volume intersection
	Hit hit(ray);

	bool intersected = scene.intersect(ray, hit);

	glm::vec3 radiance(0.0f);
	if(intersected)
	{
		Interaction interaction = scene.get_interaction(ray, hit);
		if(interaction.type != EMISIVE)
		{
			glm::vec3 p = ray.o + ray.d * hit.t;
			glm::vec3 wo = -ray.d;

			constexpr uint m_brdf = 1;
			constexpr uint m_lights = 1;
			constexpr uint m_spatial = 0;
			constexpr uint  c_cap = 16;

			Reservoir r0;
			float p_hat_p0_s0 = 0.0f;

			const MeshLight& light = scene.mesh_light;
			//Generate initial brdf candidates
			for(uint i = 0; i < m_brdf; ++i)
			{
				Sample xi;
				glm::vec3 wi = interaction.sample(wo, rng);

				Hit h;
				light.intersect(Ray(p, wi), h);
				xi.p = p + h.t * wi;

				MeshLight::Light l = light.light(h);
				float p_hat = l.radiance(0) * interaction.reflectance(wo, wi, 0);
				if(p_hat == 0.0f) continue;

				float pdf0 = interaction.pdf(wo, wi);
				float pdf1 = l.pdf * (h.t * h.t) / abs(glm::dot(h.gn, wi));
				float m = balance_heuristic(pdf0, pdf1, m_brdf, m_lights);
				float w = m * p_hat / pdf0;
				if(w == INFINITY) __debugbreak();
				if(r0.add_sample(xi, w, rng))
					p_hat_p0_s0 = p_hat;
			}

			//Generate initial light candidates
			for(uint i = 0; i < m_lights; ++i)
			{
				MeshLight::Sample s = light.sample(rng);
				//MeshLight::Sample s = samples[rng.randi() & 0x3f];

				Sample xi;
				xi.p = s.p;
				glm::vec3 wi = glm::normalize(s.p - p);

				float p_hat = s.radiance(0) * interaction.reflectance(wo, wi, 0);
				if(p_hat == 0.0f) continue;

				float pdf0 = s.pdf * glm::length2(s.p - p) / abs(glm::dot(s.gn, wi));
				float pdf1 = interaction.pdf(wo, wi);
				float m = balance_heuristic(pdf0, pdf1, m_lights, m_brdf);
				float w = m * p_hat / pdf0;
				if(r0.add_sample(xi, w, rng))
					p_hat_p0_s0 = p_hat;
			}

			r0.c = 1;
			
			if(use_nee)
			{
				//Visibility pass
				if(r0.w_sum > 0.0f)
				{
					glm::vec3 wi = glm::normalize(r0.y.p - p);

					Hit h;
					if(!light.intersect(Ray(p, wi), h) || scene.intersect(Ray(p, wi), h, ACCEPT_FIRST))
						p_hat_p0_s0 = 0.0f;
				}

				//Temporal reuse
				for(uint i = 0; i < 1; ++i)
				{
					glm::vec2 tr_offset(0.0f);
					glm::ivec2 tr_pos = glm::ivec2(x, y) + glm::ivec2(tr_offset);
					uint tr_index = tr_pos.x + tr_pos.y * camera.res.x;
					if(tr_pos.x < 0 || tr_pos.y < 0 || tr_pos.x >= camera.res.x || tr_pos.y >= camera.res.y) continue;

					glm::vec3 p1 = g_buffer1[tr_index].p;
					Reservoir r1 = g_buffer1[tr_index].r;
					if(!r1.is_valid()) continue;

					glm::vec3 wi_p1_s1 = glm::normalize(r1.y.p - p1);
					Hit h_p1_s1;
					light.intersect(Ray(p1, wi_p1_s1), h_p1_s1);

					float p_hat_p1_s0 = p_hat_p0_s0;
					float p_hat_p1_s1 = light.light(h_p1_s1).radiance(0) * interaction.reflectance(wo, wi_p1_s1, 0);
					float p_hat_p0_s1 = p_hat_p1_s1;

					float m0 = balance_heuristic(p_hat_p0_s0 * r0.c, p_hat_p1_s0 * r1.c);
					float m1 = balance_heuristic(p_hat_p1_s1 * r1.c, p_hat_p0_s1 * r0.c);

					r0.w_sum *= m0;
					float w1 = m1 * p_hat_p0_s1 * r1.y.W;
					if(r0.add_sample(r1.y, w1, rng, r1.c))
						p_hat_p0_s0 = p_hat_p0_s1;
				}

				r0.c = std::min(r0.c, c_cap);

				//Spatial reuse
				for(uint i = 0; i < m_spatial; ++i)
				{
					//glm::vec2 sr_offset = rng.sample_circle() * 32.0f;
					//glm::ivec2 sr_pos = glm::ivec2(x, y) + glm::ivec2(sr_offset);
					//uint sr_index = sr_pos.x + sr_pos.y * camera.res.x;
					//if(sr_pos.x < 0 || sr_pos.y < 0 || sr_pos.x >= camera.res.x || sr_pos.y >= camera.res.y) continue;
					
					//glm::vec3 p1 = g_buffer1[sr_index].p;
					//glm::vec3 n1 = g_buffer1[sr_index].n;
					//Reservoir r1 = g_buffer1[sr_index].r;
					//if(glm::dot(interaction.n, n1) < 0.9f || !r1.is_valid()) continue;
					
					//glm::vec3 wi_p0_s1 = glm::normalize(r1.y.p - p);
					//glm::vec3 wi_p1_s0 = glm::normalize(r0.y.p - p1);
					//glm::vec3 wi_p1_s1 = glm::normalize(r1.y.p - p1);

					//MeshLight::Hit h_p0_s1 = light.intersect(p, wi_p0_s1);
					//MeshLight::Hit h_p1_s0 = light.intersect(p1, wi_p1_s0);
					//MeshLight::Hit h_p1_s1 = light.intersect(p1, wi_p1_s1);

					//float p_hat_p0_s1 = h_p0_s1.radiance(0) * interaction.reflectance(wo, wi_p0_s1, 0) * glm::abs(glm::dot(wi_p0_s1, h_p0_s1.gn)) / (h_p0_s1.t * h_p0_s1.t);
					//float p_hat_p1_s0 = h_p1_s0.radiance(0) * interaction.reflectance(wo, wi_p1_s0, 0) * glm::abs(glm::dot(wi_p1_s0, h_p1_s0.gn)) / (h_p1_s0.t * h_p1_s0.t);
					//float p_hat_p1_s1 = h_p1_s1.radiance(0) * interaction.reflectance(wo, wi_p1_s1, 0) * glm::abs(glm::dot(wi_p1_s1, h_p1_s1.gn)) / (h_p1_s1.t * h_p1_s1.t);

					//if(h_p0_s1.pdf == 0.0f) p_hat_p0_s1 = 0.0f;
					//if(h_p1_s0.pdf == 0.0f) p_hat_p1_s0 = 0.0f;
					//if(h_p1_s1.pdf == 0.0f) p_hat_p1_s1 = 0.0f;

					//float m0 = balance_heuristic(p_hat_p0_s0 * r0.c, p_hat_p1_s0 * r1.c);
					//float m1 = balance_heuristic(p_hat_p1_s1 * r1.c, p_hat_p0_s1 * r0.c);

					//r0.w_sum *= m0;
					//float w1 = m1 * p_hat_p0_s1 * r1.y.W;
					//if(r0.add_sample(r1.y, w1, rng, r1.c))
					//	p_hat_p0_s0 = p_hat_p0_s1;
				}

				r0.c = std::min(r0.c, c_cap);
			}

			//Shade
			if(r0.is_valid() && p_hat_p0_s0 != 0.0f)
			{
				glm::vec3 wi = glm::normalize(r0.y.p - p);

				Hit h;
				if(light.intersect(Ray(p, wi), h) && !scene.intersect(Ray(p, wi), h, ACCEPT_FIRST))
				{
					r0.y.W = (1.0f / p_hat_p0_s0) * r0.w_sum;
					radiance += r0.y.W * light.light(h).radiance() * interaction.reflectance(wo, wi);
				}
				else r0 = Reservoir();
			}

			if(frames_accumulated == 0 || !use_nee) r0 = Reservoir();
			g_buffer0[index].p = p;
			g_buffer0[index].n = interaction.n;
			g_buffer0[index].r = r0;
		}
		else
		{
			radiance += interaction.radiance();
			g_buffer0[index] = G();
		}
	}
	else
	{
		radiance += scene.ev_map.sample(ray.d).radiance();
		g_buffer0[index] = G();
	}

	//copy_pixel(camera.tonemap(radiance), &frame_buffer[index * 4]);

	radiance = rgb_to_xyz(radiance);
	//if(frames_accumulated > 0)
	if(false)
	{
		float sample_weight = 1.0f / (frames_accumulated + 1);
		camera.sensor_response_buffer[index] = glm::mix(camera.sensor_response_buffer[index], radiance, sample_weight);
	}
	else
	{
		camera.sensor_response_buffer[index] = radiance;
	}

	if(frame_buffer) camera.copy_pixel(index, &frame_buffer[index * 4]);
}

#include "volume.hpp"

void PathTracer::_path_trace(uint8_t* frame_buffer, uint x, uint y)
{
	Camera& camera = *_camera;
	Scene& scene = *_scene;
	const Volume& volume = scene.volume;
	const MeshLight& light = scene.mesh_light;
	const EVMap& ev  = scene.ev_map;

	uint index = x + y * camera.res.x;
	RandomNumberGenerator rng(index + frames_accumulated * 27644437);

	glm::vec3 sensor_response(0.0f);
	for (uint i = 0; i < samples_per_pixel; ++i)
	{
		glm::vec3 attenuation(1.0f), radiance(0.0f);
		float bsdf_pdf = 1.0f;
		Ray ray = camera.generate_ray({ x, y}, &rng); ray.d = glm::normalize(ray.d); //must be normalized to preform volume intersection
		//uint lambda = camera.generate_lambda(rng);

		for (uint j = 0; true; ++j)
		{
			Hit hit(ray);
			bool intersected = scene.intersect(ray, hit);
			//if(j == 0)
			//{
			//	Interaction interaction = scene.get_interaction(ray, hit);
			//	camera.albedo_buffer[index] = glm::mix(glm::vec3(1.0f), interaction.color, volume.attenuation(hit.t));
			//}
			intersected = volume.intersect(ray, hit, rng) || intersected;
			if(intersected)
			{
				Interaction interaction = scene.get_interaction(ray, hit);
				if(interaction.type == EMISIVE)
				{
					float weight = 1.0f;
					if(use_nee && j > 0)
					{
						Hit h; light.intersect(Ray(ray.o, ray.d), h);
						float pdf_light = light.light(h).pdf * (h.t * h.t) / abs(glm::dot(h.gn, ray.d));;
						weight = balance_heuristic(bsdf_pdf, pdf_light);
					}
					radiance += weight * attenuation * interaction.radiance();
					break;
				}

				if(j + 1 >= max_bounces) break;

				glm::vec3 wo = -ray.d;
				glm::vec3 p = ray.o + ray.d * hit.t;
				glm::vec3 wi = interaction.sample(wo, rng);
				bsdf_pdf = interaction.pdf(wo, wi);
				
				if(use_nee && light.valid)
				{
					MeshLight::Sample s = light.sample(rng);
					glm::vec3 swi = glm::normalize(s.p - p);
					if(glm::length2(interaction.n) == 0.0f || glm::dot(interaction.n, swi) > 0.0f)
					{
						Hit h;
						if(light.intersect(Ray(p, swi), h, s.node_id) && !scene.intersect(Ray(p, swi), h, ACCEPT_FIRST))
						{
							float pdf = s.pdf * (h.t * h.t) / abs(glm::dot(h.gn, swi));
							float weight = balance_heuristic(pdf, interaction.pdf(wo, swi));
							radiance += weight * attenuation * volume.attenuation(hit.t) *
								interaction.reflectance(wo, swi) * s.radiance() / pdf;
						}
					}
				}
				if(use_nee && ev.valid)
				{
					EVMap::Sample s = ev.sample(rng);
					if(glm::dot(interaction.n, s.wi) > 0.0f)
					{
						Hit h;
						if(!scene.intersect(Ray(p, s.wi), h, ACCEPT_FIRST))
						{
							float weight = balance_heuristic(s.pdf, interaction.pdf(wo, s.wi));
							radiance += weight * attenuation * volume.attenuation(hit.t) *
								interaction.reflectance(wo, s.wi) * s.radiance() / s.pdf;
						}
					}
				}

				if(bsdf_pdf <= 0.0f) break;

				attenuation *= interaction.reflectance(wo, wi) / bsdf_pdf;

				ray.o = p;
				ray.d = wi;
			}
			else
			{
				EVMap::Sample sample = scene.ev_map.sample(ray.d);
				float weight = (use_nee && j > 0) ? balance_heuristic(bsdf_pdf, sample.pdf) : 1.0f;
				radiance += weight * attenuation * sample.radiance();
				break;
			}
		}

		sensor_response += camera.sensor_response(radiance);
	}
	sensor_response *= 1.0f / samples_per_pixel;

	if(frames_accumulated > 0)
	{
		float sample_weight = 1.0f / (frames_accumulated + 1);
		camera.sensor_response_buffer[index] = glm::mix(camera.sensor_response_buffer[index], sensor_response, sample_weight);
	}
	else
	{
		camera.sensor_response_buffer[index] = sensor_response;
	}

	if(frame_buffer) camera.copy_pixel(index, &frame_buffer[index * 4]);
}