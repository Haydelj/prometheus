#include "scene.hpp"

Scene::Scene(std::string file_path, std::string file_name) : mesh(file_path, file_name)
{
	if(mesh.mtl_lib != "") load_mtl((file_path + mesh.mtl_lib).c_str());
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

static inline std::string to_string(glm::vec3 v)
{
	return std::to_string(v[0]) + " " + std::to_string(v[1]) + " " + std::to_string(v[2]);
}

bool Scene::load_mtl(const char* file_path)
{
	printf("Loading: %s\r", file_path);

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
	size = vec.size();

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
	textures.push_back(Texture(glm::vec3(0.0f)));
	texture_multiplyers.push_back(1.0f);

	texture_index_map[to_string(glm::vec3(1.0f))] = 1;
	textures.push_back(Texture(glm::vec3(1.0f)));
	texture_multiplyers.push_back(1.0f);

	size_t index = 0;
	size_t line_number = 0;
	while(index < size)
	{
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
			material_index_map[read_str(data, index)] = materials.size();
			materials.emplace_back(0, 0, 0, 0, 0);
			break;
		}

		case Ns:
		{
			float v = read_vec(data, index)[0];
			v = 1.0f - fast_sqrtf(v / 900.0f);
			std::string str = std::to_string(v);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.push_back(Texture(v));
			}
			materials.back().roughness_index = texture_index_map[str];
			break;
		}

		case Kd:
		{
			glm::vec3 v = read_vec(data, index);
			std::string str = to_string(v);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.push_back(Texture(v));
			}
			materials.back().albedo_index = texture_index_map[str];
			break;
		}

		case Ke:
		{
			glm::vec3 v = read_vec(data, index);
			std::string str = to_string(v);

			float intensity = std::max(std::max(v[0], v[1]), v[2]);
			if(intensity != 0.0f) v /= intensity;
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.push_back(Texture(v));
				texture_multiplyers.resize(textures.size(), 1.0f);
				texture_multiplyers.back() = intensity;
			}
			materials.back().emission_index = texture_index_map[str];
			break;
		}

		case illum: //na
		{
			materials.back().model = read_uint(data, index);
			if(materials.back().model == 3)
				materials.back().metalness_index = 1;
			break;
		}

		case map_x: //na
		{
			if(data[index - 2] == 'd') //map_Kd
			{
				std::string str = read_str(data, index);
				if(texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.push_back(Texture(str));
				}
				materials.back().albedo_index = texture_index_map[str];
			}
			else if(data[index - 2] == 's') //map_Ns
			{
				std::string str = read_str(data, index);
				if(texture_index_map.find(str) == texture_index_map.end())
				{
					texture_index_map[str] = textures.size();
					textures.push_back(Texture(str));
				}
				materials.back().roughness_index = texture_index_map[str];
			}
			break;
		}

		case refl:
		{
			std::string str = read_str(data, index);
			if(texture_index_map.find(str) == texture_index_map.end())
			{
				texture_index_map[str] = textures.size();
				textures.push_back(Texture(str));
			}
			materials.back().metalness_index = texture_index_map[str];
			break;
		}

		case Ks: //na
		case Ka: //na
		case Ni: //na
		case d:  //na
			break;

		default:
			printf("\nInvalid line: %lld\n", line_number);
			return false;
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

	mesh_light_area = 0.0f;
	for(uint i = 0; i < mesh.material_indices.size(); ++i)
	{
		if(materials[mesh.material_indices[i]].emission_index) //zero coresponds to zero vector luminance
		{
			mesh_light_cdf.push_back(mesh_light_area);
			glm::uvec3 vi = mesh.vertex_indices[i];
			Triangle tri(mesh.vertices[vi[0]], mesh.vertices[vi[1]], mesh.vertices[vi[2]]);
			mesh_light_area += tri.area();
			mesh_light_indices.push_back(i);
		}
	}

	for(uint i = 0; i < mesh_light_cdf.size(); ++i)
		mesh_light_cdf[i] /= mesh_light_area;

	printf("Loaded: %s \n", file_path);

	return true;
}

float Scene::sample_mesh_light(const glm::vec3& pos, RandomNumberGenerator& rng, Hit& hit, glm::vec3& wi)
{
	uint start = 0;
	uint end = mesh_light_cdf.size();
	float rand = rng.randf();
	while((start + 1) != end)
	{
		uint middle = (start + end) / 2;
		if(rand >= mesh_light_cdf[middle]) start = middle;
		else                               end = middle;
	}

	hit.id = mesh_light_indices[start];
	hit.bc = rng.randv2();
	hit.bc.x = fast_sqrtf(hit.bc.x);
	hit.bc.y *= hit.bc.x;

	glm::uvec3 vi = mesh.vertex_indices[hit.id];
	Triangle tri(mesh.vertices[vi[0]], mesh.vertices[vi[1]], mesh.vertices[vi[2]]);
	glm::vec3 gn = glm::normalize(glm::cross(tri.vrts[1] - tri.vrts[0], tri.vrts[2] - tri.vrts[0]));
	glm::vec3 spos = tri.vrts[0] * hit.bc[0] + tri.vrts[1] * hit.bc[1] + tri.vrts[2] * (1.0f - hit.bc[0] - hit.bc[1]);
	glm::vec3 dir = spos - pos;

	hit.t = glm::length(dir);
	float invt = 1.0f / hit.t;
	wi = dir * invt;

	float prob = glm::dot(gn, wi) * invt * invt;
	hit.ff = prob <= 0.0f;
	if(hit.ff) prob = -prob;

	return prob * mesh_light_area * (1.0f / (PI_F * 2.0f));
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

SurfaceInteraction Scene::gen_interaction(const Hit& hit)
{
	SurfaceInteraction interaction;

	glm::uvec3 ti = mesh.tex_coord_indices[hit.id];
	glm::vec2 uv = mesh.tex_coords[ti[0]] * hit.bc[0] + mesh.tex_coords[ti[1]] * hit.bc[1] + mesh.tex_coords[ti[2]] * (1.0f - hit.bc[0] - hit.bc[1]);

	glm::uvec3 ni = mesh.normal_indices[hit.id];
	interaction.n = glm::normalize(mesh.normals[ni[0]] * hit.bc[0] + mesh.normals[ni[1]] * hit.bc[1] + mesh.normals[ni[2]] * (1.0f - hit.bc[0] - hit.bc[1]));
	if(!hit.ff) interaction.n = -interaction.n;

	uint mi = mesh.material_indices[hit.id];
	SurfaceMaterial material = materials[mi];
	interaction.emission = textures[material.emission_index].sample(uv) * texture_multiplyers[material.emission_index];
	interaction.albedo = textures[material.albedo_index].sample(uv);
	interaction.roughness = textures[material.roughness_index].sample(uv)[0];
	interaction.metalness = textures[material.metalness_index].sample(uv)[0];
	interaction.model = material.model;

	return interaction;
}