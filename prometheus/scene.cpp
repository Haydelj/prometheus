#include "scene.hpp"

static inline Scene::Sample sample_pdf(const std::vector<float>& cdf, const std::vector<float>& pdf, RandomNumberGenerator& rng)
{
	uint start = 0;
	uint end = cdf.size();

	float rand = rng.randf();
	while((start + 1) != end)
	{
		uint middle = (start + end) / 2;
		if(rand >= cdf[middle]) start = middle;
		else                    end   = middle;
	}

	return {start, pdf[start]};
}

Scene::Scene(std::string file_path, std::string file_name, std::string texture_path, std::string ev_file_path) : mesh(file_path, file_name), ev_map(texture_path + ev_file_path)
{
	if(mesh.mtl_lib != "") load_mtl((file_path + mesh.mtl_lib).c_str(), texture_path);

	std::vector<BVH2::BuildObject> build_objects;
	for(uint i = 0; i < mesh.size(); ++i)
		build_objects.push_back(mesh.get_build_object(i));

	BVH2 bvh("bvh.cache", build_objects, 2);
	WideBVH wbvh(bvh, build_objects);
	mesh.reorder(build_objects);

	CompressedWideBVH cwbvh(wbvh, mesh);
	nodes = cwbvh.nodes;

	volume_materials.resize(16);

	volume.density = 0.05;
	volume.id = 0x0ffffff0 + 0;

	volume_materials[0].model = RAYLEIGH;
	volume_materials[0].anisotropy = 0.95f;
	volume_materials[0].albedo = glm::vec3(1.0f);

	float ml_pdf_sum = 0.0f;
	ml_area = 0.0f;
	for(uint i = 0; i < mesh.material_indices.size(); ++i)
	{
		if(surface_materials[mesh.material_indices[i]].model == EMISIVE) //zero coresponds to zero vector luminance
		{
			glm::uvec3 vi = mesh.vertex_indices[i];
			Triangle tri(mesh.vertices[vi[0]], mesh.vertices[vi[1]], mesh.vertices[vi[2]]);

			float area = tri.area();
			SurfaceMaterial mat = surface_materials[mesh.material_indices[i]];
			glm::vec3 emission = textures[mat.albedo_index].sample({0.0f, 0.0f}) * mat.emmission;
			float intens = glm::dot(glm::vec3(0.299f, 0.587f, 0.114f), emission);
			float pdf = area * intens;
			ml_area += area;

			ml_cdf.push_back(ml_pdf_sum);
			ml_pdf.push_back(pdf);
			ml_pdf_sum += pdf;

			mesh_light_indices.push_back(i);
		}
	}

	for(uint i = 0; i < ml_cdf.size(); ++i)
	{
		ml_cdf[i] /= ml_pdf_sum;
		ml_pdf[i] /= ml_pdf_sum;
		//ml_pdf[i] *= ml_pdf.size(); //this will cancel out once we convert to samples / area
	}

	float ev_pdf_sum = 0.0f;
	if(ev_file_path != "")
	{
		for(uint i = 0; i < ev_map._width * ev_map._height; ++i)
		{
			float y = ((i / ev_map._width) + 0.5f) / (float)ev_map._height;
			float r = std::abs(sin(y * PI_F));
			glm::vec3 value = *(glm::vec3*)&ev_map._pixels[i];
			float pdf = glm::dot(glm::vec3(0.299f, 0.587f, 0.114f), value) * r;

			ev_cdf.push_back(ev_pdf_sum);
			ev_pdf.push_back(pdf);
			ev_pdf_sum += pdf;
		}

		for(uint i = 0; i < ev_cdf.size(); ++i)
		{
			ev_cdf[i] /= ev_pdf_sum;
			ev_pdf[i] /= ev_pdf_sum;
			ev_pdf[i] *= ev_pdf.size();
		}
	}

	float lambda_pdf_total = 0.0f;
	//glm::vec3 t = lrgb_to_xyz(glm::vec3(0.299, 0.587, 0.114));
	for(uint i = 0; i < 391; ++i)
	{
		uint lambda = i + 390;
		float pdf = d65[lambda];
		//float pdf = 1.0f;
		lambda_cdf.push_back(lambda_pdf_total);
		lambda_pdf.push_back(pdf);
		lambda_pdf_total += pdf;
	}

	for(uint i = 0; i < lambda_cdf.size(); ++i)
	{
		lambda_cdf[i] /= lambda_pdf_total;
		lambda_pdf[i] /= lambda_pdf_total;
		lambda_pdf[i] *= lambda_pdf.size();
	}

	printf("%f\n", lambda_pdf_total);
}

static inline void consume_line(char* data, size_t& index)
{
	while(data[index] != '\n') index++;
	index++; //consume endline
}

static inline glm::vec3 read_vec(char* data, size_t& index)
{
	glm::vec3 v;
	for(uint i = 0; i < 3; ++i)
	{
		uint start = index;
		while(data[index] != ' ' && data[index] != '\n') index++;
		char c = data[index];
		data[index] = '\0';
		v[i] = std::atof(&data[start]);
		data[index] = c;

		if(c == '\n') break; //can't consume endline outside of consume line by convetion
		index++;
	}

	return v;
}

static inline uint read_uint(char* data, size_t& index)
{
	uint v;

	uint start = index;
	while(data[index] != ' ' && data[index] != '\n') index++;
	char c = data[index];
	data[index] = '\0';
	v = std::atoi(&data[start]);
	data[index] = c;

	return v;
}

static inline float read_float(char* data, size_t& index)
{
	float v;

	uint start = index;
	while(data[index] != ' ' && data[index] != '\n') index++;
	char c = data[index];
	data[index] = '\0';
	v = std::atof(&data[start]);
	data[index] = c;

	return v;
}

static inline std::string read_str(char* data, size_t& index)
{
	std::string str = "";
	while(data[index] != '\n')
	{
		str += data[index];
		index++;
	}
	if(str.back() == '\r') str.pop_back();
	return str;
}

static inline std::string swap_path(std::string current_path, std::string new_path)
{
	int i = 0;
	for(i = current_path.size() - 2; i >= 0; --i)
		if(current_path.at(i) == '/')
			break;

	return new_path + current_path.substr(i + 1);;
}

static inline std::string to_string(glm::vec3 v)
{
	return std::to_string(v[0]) + " " + std::to_string(v[1]) + " " + std::to_string(v[2]);
}

bool Scene::load_mtl(std::string file_path, std::string texture_path)
{
	printf("Loading: %s\r", file_path.c_str());

	std::ifstream is(file_path);
	if(!is.is_open()) return false;

	is.seekg(0, std::ios_base::end);
	std::size_t size = is.tellg();
	is.seekg(0, std::ios_base::beg);

	std::vector<char> vec(size);
	is.read((char*)&vec[0], size);
	vec.push_back('\n');
	is.close();

	char* data = vec.data();
	size = vec.size() - 1;

	//simple hashes for switch statement
	constexpr uint8_t newmtl = 'n' + 'e';

	constexpr uint8_t Ns = 'N' + 's';
	constexpr uint8_t Ka = 'K' + 'a';
	constexpr uint8_t Kd = 'K' + 'd';
	constexpr uint8_t Ks = 'K' + 's';
	constexpr uint8_t Ke = 'K' + 'e';
	constexpr uint8_t Ni = 'N' + 'i';

	constexpr uint8_t d = 'd' + ' ';
	constexpr uint8_t illum = 'i' + 'l';

	constexpr uint8_t map_x = 'm' + 'a';
	constexpr uint8_t refl = 'r' + 'e';

	std::unordered_map<std::string, uint> texture_index_map;
	std::unordered_map<std::string, uint> material_index_map;

	texture_index_map[to_string(glm::vec3(0.0f))] = 0;
	textures.push_back(LDRTexture(glm::vec3(0.0f)));

	texture_index_map[to_string(glm::vec3(1.0f))] = 1;
	textures.push_back(LDRTexture(glm::vec3(1.0f)));

	size_t index = 0;
	size_t line_number = 0;
	while(index < size)
	{
		if(data[index] == '\0')
			break;

		if(data[index] == '\n')
		{
			index++;
			line_number++;
			continue;
		}

		if(data[index] == '#')
		{
			consume_line(data, index);
			line_number++;
			continue;
		}

		//simple hash of first two characters on the line
		uint8_t type = data[index] + data[index + 1];

		//advance to start of data
		while(data[index] != ' ') index++;
		while(data[index] == ' ') index++;

		switch(type)
		{
		case newmtl:
		{
			material_index_map[read_str(data, index)] = surface_materials.size();
			surface_materials.emplace_back();
			break;
		}

		case Ns:
		{
			float v = read_vec(data, index)[0];
			v = 1.0f - fast_sqrtf(v / 1000.0f);
			std::string str = std::to_string(v);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.emplace_back(v);
			}
			surface_materials.back().roughness_index = texture_index_map[str];
			break;
		}

		case Kd:
		{
			glm::vec3 v = read_vec(data, index);
			std::string str = to_string(v);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.emplace_back(v);
			}
			surface_materials.back().albedo_index = texture_index_map[str];
			break;
		}

		case Ke:
		{
			glm::vec3 v = read_vec(data, index);
			float maxv = glm::max(glm::max(v[0], v[1]), v[2]);
			if(maxv == 0.0f) break;

			v /= maxv;
			surface_materials.back().emmission = maxv;

			std::string str = to_string(v);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.emplace_back(v);
			}
			surface_materials.back().albedo_index = texture_index_map[str];
			surface_materials.back().model = EMISIVE;
			break;
		}

		case illum: //na
		{
			uint model = read_uint(data, index);
			if(surface_materials.back().model == EMISIVE) break;
			switch(model)
			{
			case 1:
				surface_materials.back().model = LAMBERTIAN;
				break;
			case 2: //dielectric
				surface_materials.back().model = MICROFACET;
				surface_materials.back().metalness_index = 0;
				break;
			case 3: //metalic
				surface_materials.back().model = MICROFACET;
				surface_materials.back().metalness_index = 1;
				break;
			case 4: //transparent
				surface_materials.back().model = MICROFACET_VOLUME;
				break;
			default:
				surface_materials.back().model = LAMBERTIAN;
			}
			break;
		}

		case map_x: //na
		{
			if(data[index - 2] == 'd') //map_Kd
			{
				std::string str = swap_path(read_str(data, index), texture_path);
				if (texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.emplace_back(str, true);
				}

				surface_materials.back().albedo_index = texture_index_map[str];
			}
			else if(data[index - 2] == 's') //map_Ns
			{
				std::string str = swap_path(read_str(data, index), texture_path);
				if (texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.emplace_back(str, false);
				}

				surface_materials.back().roughness_index = texture_index_map[str];
			}
			else if(data[index - 2] == 'l') //map_refl
			{
				std::string str = swap_path(read_str(data, index), texture_path);
				if(texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.emplace_back(str, false);
				}

				surface_materials.back().metalness_index = texture_index_map[str];
			}
			else if (data[index - 2] == 'p') //map_Bump
			{
				if(data[index] == '-')
				{
					index+=4;
					while(data[index++] != ' ');
				}

				std::string str = swap_path(read_str(data, index), texture_path);
				if (texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.emplace_back(str, false);
				}
			
				surface_materials.back().normal_index = texture_index_map[str];
			}
			break;
		}

	#if 0
		case refl:
		{
			std::string str = swap_path(read_str(data, index), texture_path);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.emplace_back(str);
			}
			surface_materials.back().metalness_index = texture_index_map[str];
			break;
		}
	#endif


		case Ks: //na
		case Ka: //na
		case Ni: //na
			surface_materials.back().ior = read_float(data, index);
			break;
		case d:  //na
			break;

		default:
			printf("\nInvalid line: %lld\n", line_number);
			//return false;
			break;
		}

		consume_line(data, index);
		line_number++;
	}

	std::vector<uint> material_reassignment_map(mesh.material_names.size());
	for(uint i = 0; i < mesh.material_names.size(); ++i)
	{
		std::string name = mesh.material_names[i];
		uint new_index = material_index_map[name];
		material_reassignment_map[i] = new_index;
	}

	for(uint i = 0; i < mesh.material_indices.size(); ++i)
		mesh.material_indices[i] = material_reassignment_map[mesh.material_indices[i]];

	printf("Loaded: %s \n", file_path.c_str());

	return true;
}



uint Scene::gen_lambda(RandomNumberGenerator& rng, float& pdf)
{
	Sample sample = sample_pdf(lambda_cdf, lambda_pdf, rng);
	uint lambda = sample.index + 390;
	pdf = sample.pdf;
	return lambda;
}

void Scene::sample_mesh_light(const glm::vec3& pos, RandomNumberGenerator& rng, Hit& hit, glm::vec3& wi, float& pdf)
{
	if(ml_cdf.size() == 0)
	{
		pdf = 0.0f;
		return;
	}
	
	Sample sample = sample_pdf(ml_cdf, ml_pdf, rng);
	float r = fast_sqrtf(rng.randf());
	hit.id = mesh_light_indices[sample.index];
	hit.bc = glm::vec2(1.0f - r, rng.randf() * r);

	glm::uvec3 vi = mesh.vertex_indices[hit.id];
	Triangle tri(mesh.vertices[vi[0]], mesh.vertices[vi[1]], mesh.vertices[vi[2]]);
	glm::vec3 gn = glm::normalize(glm::cross(tri.vrts[1] - tri.vrts[0], tri.vrts[2] - tri.vrts[0]));
	glm::vec3 spos = tri.vrts[0] * hit.bc[0] + tri.vrts[1] * hit.bc[1] + tri.vrts[2] * (1.0f - hit.bc[0] - hit.bc[1]);
	glm::vec3 dir = spos - pos;
	float area = tri.area();

	hit.t = glm::length(dir);
	hit.ff = (glm::dot(gn, dir) <= 0.0f);
	if(!hit.ff) gn *= -1.0f;

	float r2 = glm::length2(dir);
	wi = glm::normalize(dir);
	pdf = sample.pdf * r2 / (abs(glm::dot(gn, -wi)) * area);
}

 void Scene::sample_enviorment_light(RandomNumberGenerator& rng, glm::vec3& value, glm::vec3& wi, float& pdf)
{
	 if(ev_cdf.size() == 0)
	 {
		 pdf = 0.0f;
		 return;
	 }

	Sample sample = sample_pdf(ev_cdf, ev_pdf, rng);

	glm::vec2 uv(sample.index % ev_map._width, sample.index / ev_map._width);
	uv += rng.randv2();
	glm::vec2 st(uv.x /ev_map._width, uv.y / ev_map._height);
	glm::vec2 pc(st.x * 2.0f * PI_F, st.y * PI_F);

	wi.x = sin(pc.y) * cos(pc.x);
	wi.z = sin(pc.y) * sin(pc.x);
	wi.y = -cos(pc.y);

	pdf = sample.pdf / (4.0f * PI_F);
	value = ev_map.sample(st);
}

 //miss shader
glm::vec3 Scene::sample_enviornment(const glm::vec3& wi)
{ 
	if(ev_cdf.size() == 0) return glm::vec3(0.0f);

	glm::vec3 uv;
	uv.x = glm::atan(wi.z, wi.x) * (1.0f / (2.0f * PI_F));
	uv.y = glm::acos(-wi.y) * (1.0f / PI_F);
	return ev_map.sample(uv);
}

static void fix_normal(const glm::vec3& d, glm::vec3& n)
{
	constexpr float EPS_NORMAL_CORRECTION = 0.01f;
	float dot = glm::dot(d, n);
	if(dot <= -EPS_NORMAL_CORRECTION)
	{
	}
	else
	{
		//shading normal is close to or below the surface.
		glm::vec3 tmp = n - glm::dot(d, n) * d;
		float numer = fast_sqrtf(1.0f - EPS_NORMAL_CORRECTION * EPS_NORMAL_CORRECTION);
		float denom = fast_sqrtf(glm::dot(tmp, tmp));
		n = EPS_NORMAL_CORRECTION * d;
		n += (numer * denom) * tmp;
	}
}

//shlick fresnel term
inline static float f_schlick_r0(float theta, float r0)
{
	return r0 + (1.0f - r0) * powf(1.0f - theta, 5.0f);
}

//hit shader
Interaction Scene::gen_interaction(const Ray& ray, const Hit& hit, RandomNumberGenerator& rng)
{
	Interaction interaction;
	if (hit.id < 0x0ffffff0)
	{
		uint mi = mesh.material_indices[hit.id];
		SurfaceMaterial material = surface_materials[mi];

		glm::uvec3 ti = mesh.tex_coord_indices[hit.id];
		glm::vec2 uv = mesh.tex_coords[ti[0]] * hit.bc[0] + mesh.tex_coords[ti[1]] * hit.bc[1] + mesh.tex_coords[ti[2]] * (1.0f - hit.bc[0] - hit.bc[1]);

		glm::uvec3 ni = mesh.normal_indices[hit.id];
		if(material.normal_index != 0)
		{
			glm::uvec3 tgi = mesh.tangent_indices[hit.id];
			interaction.n = glm::normalize(textures[material.normal_index].sample(uv) * 2.0f - 1.0f);

			glm::vec3 n = glm::normalize(mesh.normals[ni[0]] * hit.bc[0] + mesh.normals[ni[1]] * hit.bc[1] + mesh.normals[ni[2]] * (1.0f - hit.bc[0] - hit.bc[1]));
			glm::vec3 t = mesh.tangents[tgi[0]] * hit.bc[0] + mesh.tangents[tgi[1]] * hit.bc[1] + mesh.tangents[tgi[2]] * (1.0f - hit.bc[0] - hit.bc[1]);
			t = glm::normalize(t - n * glm::dot(t, n));
			glm::vec3 b = glm::cross(n, t);

			interaction.n = glm::mat3(t, b, n) * interaction.n;
		}
		else interaction.n = glm::normalize(mesh.normals[ni[0]] * hit.bc[0] + mesh.normals[ni[1]] * hit.bc[1] + mesh.normals[ni[2]] * (1.0f - hit.bc[0] - hit.bc[1]));

		if(!hit.ff) interaction.n = -interaction.n;
		fix_normal(ray.d, interaction.n);

		interaction.type = material.model;
		if(interaction.type == EMISIVE)
		{
			//is emmisive 
			interaction.albedo = textures[material.albedo_index].sample(uv) * material.emmission;
		}
		else if(interaction.type == MICROFACET)
		{
			interaction.albedo = textures[material.albedo_index].sample(uv);
			interaction.roughness = textures[material.roughness_index].sample(uv)[0];
			interaction.metalness = textures[material.metalness_index].sample(uv)[0];
			interaction.ior_o = 1.0f;
			interaction.ior_i = material.ior;
			if(!hit.ff) std::swap(interaction.ior_o, interaction.ior_i);
		}
		else if(interaction.type == MICROFACET_VOLUME)
		{
			interaction.albedo = glm::vec3(1.0f);
			interaction.roughness = textures[material.roughness_index].sample(uv)[0];
			interaction.metalness = 0.0f;
			interaction.ior_o = 1.0f;
			interaction.ior_i = material.ior;
			interaction.depth = 0.0f;
			if(!hit.ff)
			{
				interaction.depth = hit.t;
				std::swap(interaction.ior_o, interaction.ior_i);
			}
		}
		else
		{
			interaction.albedo = textures[material.albedo_index].sample(uv);
		}
	}
	else
	{
		interaction.n = glm::vec3(0.0);
		VolumeMaterial material = volume_materials[hit.id - 0x0ffffff0];
		interaction.type = material.model;
		if(interaction.type == RAYLEIGH)
		{
			interaction.albedo = material.albedo;
		}
		else if(interaction.type == MEI)
		{
			interaction.albedo = material.albedo;
			interaction.anisotropy = material.anisotropy;
		}

	}
	return interaction;
}