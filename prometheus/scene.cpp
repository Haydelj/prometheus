#include "scene.hpp"

Scene::Scene(std::string file_path, std::string file_name, std::string texture_path, std::string ev_file_path) : 
	mesh(file_path, file_name), ev_map(ev_file_path)
{
	if(mesh.mtl_lib != "") load_mtl((file_path + mesh.mtl_lib).c_str(), texture_path);

	std::vector<glm::vec3> radiances;
	std::vector<BVH2::BuildObject> build_objects;
	for(uint i = 0; i < mesh.size(); ++i)
	{
		build_objects.push_back(mesh.get_build_object(i));
		SurfaceMaterial mat = surface_materials[mesh.material_indices[i]];
		if(mat.model == EMISIVE) radiances.push_back(mat.color);
		else                     radiances.push_back(glm::vec3(0.0f));
	}

	mesh_light.build(mesh, radiances);

	BVH2 bvh2("bvh.cache", build_objects);
	WideBVH wbvh(bvh2, build_objects);
	mesh.reorder(build_objects);
	CompressedWideBVH cwbvh(wbvh, mesh);
	nodes = cwbvh.nodes;

	volume_materials.resize(16);
	volume.density = 0.03f;
	volume.id = 0xfffffff0;
	volume_materials[0].model = MEI;
	volume_materials[0].anisotropy = 0.9f;
	volume_materials[0].albedo = glm::vec3(1.0f);
}

void MeshLight::build(const Mesh& mesh, const std::vector<glm::vec3>& radiance)
{
	Mesh mesh_cpy(mesh);
	std::vector<BVH2::BuildObject> build_objects;
	for(uint i = 0; i < mesh_cpy.size(); ++i)
		if(glm::length2(radiance[i]) > 0.0f)
			build_objects.push_back(mesh.get_build_object(i));

	if(build_objects.empty()) return;

	BVH2 bvh2(build_objects);
	WideBVH wbvh(bvh2, build_objects);
	for(uint32_t i = 0; i < build_objects.size(); ++i)
	{
		uint index = build_objects[i].index;
		glm::uvec3 vi = mesh.vertex_indices[index];
		Triangle tri(mesh.vertices[vi[0]], mesh.vertices[vi[1]], mesh.vertices[vi[2]]);

		_lights.emplace_back();
		_lights.back().color = radiance[index];
	}

	mesh_cpy.reorder(build_objects);
	CompressedWideBVH cwbvh(wbvh, mesh_cpy);
	_nodes = cwbvh.nodes;

	for(uint i = 0; i < cwbvh.nodes.size(); ++i)
	{
		if(cwbvh.nodes[i].is_int) continue;
		uint index = cwbvh.nodes[i].prim_id;
		_lights[index].node_id = i;
	}	

	float pdf_sum = 0.0f;
	for(uint i = 0; i < _lights.size(); ++i)
	{
		float area = _nodes[_lights[i].node_id].tri.area();
		float pdf = area * ::luminance(_lights[i].color);

		_lights[i].pdf = pdf;
		_cdf.push_back(pdf_sum);
		pdf_sum += pdf;
	}

	for(uint i = 0; i < _lights.size(); ++i)
	{
		float area = _nodes[_lights[i].node_id].tri.area();
		_cdf[i] *= 1.0f / pdf_sum;
		_lights[i].pdf *= 1.0f / (pdf_sum * area);
	}

	valid = true;
}

MeshLight::Sample MeshLight::sample(RandomNumberGenerator& rng) const
{
	if(!valid) Sample();

	uint index = rng.sample_cdf(_cdf);

	glm::vec2 r = rng.randv2();
	float sr0 = fast_sqrtf(r[0]);
	glm::vec2 bc(1.0 - sr0, r[1] * sr0);

	const Triangle& tri = _nodes[_lights[index].node_id].tri;
	glm::vec3 sp = tri.vrts[0] * bc[0] + tri.vrts[1] * bc[1] + tri.vrts[2] * (1.0f - bc[0] - bc[1]);

	Sample s;
	s.color = _lights[index].color;
	s.p = sp;
	s.gn = tri.gn();
	s.node_id = _lights[index].node_id;
	s.pdf = _lights[index].pdf;
	return s;
}

MeshLight::Light MeshLight::light(const Hit& hit) const
{
	if(!valid || hit.id == ~0u) return Light();
	return _lights[hit.id];
}

bool MeshLight::intersect(const Ray& ray, Hit& hit, uint node_id) const
{
	if(!valid) return false;
	if(node_id != ~0u) return ::intersect(_nodes[node_id].tri, ray, hit, 0);
	return ::intersect(_nodes.data(), ray, hit, 0);
}


EVMap::EVMap(const std::string& file_path) : _map(file_path)
{
	if(file_path == "") return;

	float pdf_sum = 0.0f;
	for(uint i = 0; i < _map._width * _map._height; ++i)
	{
		float y = ((i / _map._width) + 0.5f) / (float)_map._height;
		float r = std::abs(sin(y * PI_F));
		glm::vec3 value = *(glm::vec3*)&_map._pixels[i];
		float pdf = luminance(value) * r;

		_cdf.push_back(pdf_sum);
		_pdf.push_back(pdf);
		pdf_sum += pdf;
	}

	for(uint i = 0; i < _cdf.size(); ++i)
	{
		_cdf[i] /= pdf_sum;
		_pdf[i] /= pdf_sum;
		_pdf[i] *= _pdf.size();
	}
	valid = true;
}

EVMap::EVMap(const glm::vec3& color) : _map(color)
{
	_cdf.push_back(1.0f);
	_pdf.push_back(1.0f);
	valid = true;
}

EVMap::Sample EVMap::sample(RandomNumberGenerator& rng) const
{
	if(!valid) return Sample();

	uint index = rng.sample_cdf(_cdf);
	glm::vec2 st(index % _map._width, index / _map._width);
	st += rng.randv2();

	glm::vec2 uv(st.x / _map._width, st.y / _map._height);
	glm::vec2 pc(uv.x * 2.0f * PI_F, uv.y * PI_F);

	Sample s;
	s.wi.x = sin(pc.y) * cos(pc.x);
	s.wi.z = sin(pc.y) * sin(pc.x);
	s.wi.y = -cos(pc.y);
	s.color = _map.sample(uv);
	s.pdf = _pdf[index] / (std::abs(std::sin(uv.y * PI_F)) * 2.0f * PI_F * PI_F);
	return s;
}

EVMap::Sample EVMap::sample(const glm::vec3& wi) const
{
	if(!valid) return Sample();

	glm::vec2 uv;
	uv.x = glm::atan(wi.z, wi.x) * (1.0f / (2.0f * PI_F));
	uv.y = glm::acos(-wi.y) * (1.0f / PI_F);

	glm::uvec2 uvi(uv.x * _map._width, uv.y *_map._height);
	uvi.x = uvi.x % _map._width;
	uvi.y = uvi.y % _map._height;
	uint index = uvi.x + _map._width * uvi.y;

	Sample s;
	s.wi = wi;
	s.color = _map.sample(uv);
	s.pdf = _pdf[index] / (std::abs(std::sin(uv.y * PI_F)) * 2.0f * PI_F * PI_F);
	return s;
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
	textures.reserve(64);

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
			float ns = read_vec(data, index)[0];
			float roughness = 1.0f - fast_sqrtf(ns / 1000.0f);
			if(!surface_materials.back().use_rm)
				surface_materials.back().roughness = roughness;
			break;
		}

		case Kd:
		{
			glm::vec3 kd = read_vec(data, index);
			if(!surface_materials.back().use_cm)
				surface_materials.back().color = kd;
			break;
		}

		case Ke:
		{
			glm::vec3 ke = read_vec(data, index);
			if(glm::length2(ke) > 0.0f)
			{
				surface_materials.back().model = EMISIVE;
				surface_materials.back().color = ke;
			} 
			break;
		}

		case illum: //na
		{
			uint model = read_uint(data, index);
			if(surface_materials.back().model == EMISIVE) break;
			switch(model)
			{
			case 1: //diffuse
				surface_materials.back().model = LAMBERTIAN;
				break;
			case 2: //dielectric
				surface_materials.back().model = MICROFACET;
				if(!surface_materials.back().use_mm)
					surface_materials.back().metalness = 0.0f;
				break;
			case 3: //metalic
				surface_materials.back().model = MICROFACET;
				if(!surface_materials.back().use_mm)
					surface_materials.back().metalness = 1.0f;
				break;
			case 4: //glass
				surface_materials.back().model = GLASS;
				break;
			default:
				surface_materials.back().model = LAMBERTIAN;
				break;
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

				surface_materials.back().use_cm = 1;
				surface_materials.back().cm_index = texture_index_map[str];
			}
			else if(data[index - 2] == 's') //map_Ns
			{
				std::string str = swap_path(read_str(data, index), texture_path);
				if (texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.emplace_back(str, false);
				}

				surface_materials.back().use_rm = 1;
				surface_materials.back().rm_index = texture_index_map[str];
			}
			else if(data[index - 2] == 'l') //map_refl
			{
				std::string str = swap_path(read_str(data, index), texture_path);
				if(texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.emplace_back(str, false);
				}

				surface_materials.back().use_mm = 1;
				surface_materials.back().mm_index = texture_index_map[str];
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
			
				surface_materials.back().use_nm = 1;
				surface_materials.back().nm_index = texture_index_map[str];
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

bool Scene::intersect(const Ray& ray, Hit& hit, uint flags)
{
	return ::intersect(nodes.data(), ray, hit, flags);
}

static glm::vec3 fix_normal(const glm::vec3& v, const glm::vec3& n)
{
	constexpr float EPS_NORMAL_CORRECTION = 1e-3f;

	float dot = glm::dot(n, v);
	if(dot < EPS_NORMAL_CORRECTION)
	{
		glm::vec3 n_ortho = n - dot * v;
		float numer = fast_sqrtf(1.0f - EPS_NORMAL_CORRECTION * EPS_NORMAL_CORRECTION);
		float denom = fast_sqrtf(glm::dot(n_ortho, n_ortho));
		return numer / denom * n_ortho + EPS_NORMAL_CORRECTION * v;
	}

	return n;
}

Interaction Scene::get_interaction(const Ray& ray, const Hit& hit)
{
	Interaction interaction;
	if (hit.id < 0xfffffff0)
	{
		glm::vec3 bc(hit.bc[0], hit.bc[1], 1.0f - hit.bc[0] - hit.bc[1]);

		uint mi = mesh.material_indices[hit.id];
		SurfaceMaterial material = surface_materials[mi];
		interaction.type = material.model;

		glm::vec2 uv(0.0f);
		if(material.use_cm || material.use_nm || material.use_rm || material.use_mm)
		{
			glm::uvec3 ti = mesh.tex_coord_indices[hit.id];
			uv = mesh.tex_coords[ti[0]] * bc[0] + mesh.tex_coords[ti[1]] * bc[1] + mesh.tex_coords[ti[2]] * bc[2];
		}
		
		glm::uvec3 ni = mesh.normal_indices[hit.id];
		interaction.n = glm::normalize(mesh.normals[ni[0]] * bc[0] + mesh.normals[ni[1]] * bc[1] + mesh.normals[ni[2]] * bc[2]);

		if(material.use_nm)
		{
			glm::vec3 n = interaction.n;
			glm::uvec3 tgi = mesh.tangent_indices[hit.id];
			glm::vec3 t = mesh.tangents[tgi[0]] * hit.bc[0] + mesh.tangents[tgi[1]] * hit.bc[1] + mesh.tangents[tgi[2]] * bc[2];
			t = glm::normalize(t - n * glm::dot(t, n));
			glm::vec3 b = glm::cross(n, t);
			glm::mat3 tbn(t, b, n);
			interaction.n = tbn * glm::normalize(textures[material.nm_index].sample(uv) * 2.0f - 1.0f);
		}

		if(!hit.ff) interaction.n = -interaction.n;
		interaction.n = fix_normal(-ray.d, interaction.n);

		if(interaction.type == EMISIVE)
		{
			interaction.color = material.color;
		}
		else if(interaction.type == MICROFACET)
		{
			interaction.color = material.color;
			interaction.roughness = material.roughness;
			interaction.metalness = material.metalness;
			if(material.use_cm) interaction.color = textures[material.cm_index].sample(uv);
			if(material.use_rm) interaction.roughness = textures[material.rm_index].sample(uv)[0];
			if(material.use_mm) interaction.metalness = textures[material.mm_index].sample(uv)[0];
			interaction.ior_o = 1.0f;
			interaction.ior_i = material.ior;
			interaction.roughness = glm::mix(0.01f, 1.0f, interaction.roughness);
			if(!hit.ff) std::swap(interaction.ior_o, interaction.ior_i);
		}
		else if(interaction.type == GLASS)
		{
			interaction.color = glm::vec3(0.0f);
			interaction.ior_o = 1.0f;
			interaction.ior_i = material.ior;
			if(!hit.ff) std::swap(interaction.ior_o, interaction.ior_i);
		}
		else
		{
			interaction.color = material.color;
			if(material.use_cm) interaction.color = textures[material.cm_index].sample(uv);
		}
	}
	else
	{
		interaction.n = glm::vec3(0.0);
		VolumeMaterial material = volume_materials[hit.id - 0xfffffff0];
		interaction.type = material.model;
		if(interaction.type == RAYLEIGH)
		{
			interaction.color = material.albedo;
		}
		else if(interaction.type == MEI)
		{
			interaction.color = material.albedo;
			interaction.anisotropy = material.anisotropy;
		}
	}
	return interaction;
}