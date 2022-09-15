#include "mesh.hpp"

Mesh::Mesh(std::string file_path, std::string file_name) : bvh(nullptr), mtl_lib("")
{
	load_obj((file_path + file_name).c_str());
	build_bvh();
}

Mesh::~Mesh()
{
	delete bvh;
}

void Mesh::build_bvh()
{
	std::vector<BuildObject> build_objects;
	for(uint i = 0; i < size(); ++i)
		build_objects.push_back(get_build_object(i));

	bvh = _new BVH(build_objects);
	reorder(build_objects);
}

static inline void consume_line(char* data, size_t& index)
{
	while(data[index] != '\n') index++;
	index++; //consume endline
}

static inline glm::vec2 read_vec2(char* data, size_t& index)
{
	glm::vec2 v;
	for (uint i = 0; i < 2; ++i)
	{
		uint start = index;
		while (data[index] != ' ' && data[index] != '\n') index++;
		char c = data[index];
		data[index] = '\0';
		v[i] = std::atof(&data[start]);
		data[index] = c;

		if (c == '\n') break; //can't consume endline outside of consume line by convetion
		index++;
	}

	return v;
}

static inline glm::vec3 read_vec3(char* data, size_t& index)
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

static inline void read_face(char* data, size_t& index, glm::uvec3& vrt_inds, glm::uvec3& txcd_inds, glm::uvec3& nrml_inds)
{
	for(uint i = 0; i < 3; ++i)
	{
		char c;
		uint start;

		start = index;
		while(data[index] != '/' && data[index] != ' ' && data[index] != '\n') ++index;
		c = data[index];
		data[index] = '\0';
		vrt_inds[i] = std::atoi(&data[start]) - 1;
		data[index] = c;

		if(c == '\n') break;
		index++;
		if(c == ' ') continue;

		start = index;
		while(data[index] != '/' && data[index] != ' ' && data[index] != '\n') index++;
		c = data[index];
		data[index] = '\0';
		uint txcd_ind = std::atoi(&data[start]);
		if(txcd_ind != 0) txcd_inds[i] = txcd_ind - 1;
		data[index] = c;

		if(c == '\n') break;
		index++;
		if(c == ' ') continue;

		start = index;
		while(data[index] != ' ' && data[index] != '\n') index++;
		c = data[index];
		data[index] = '\0';
		uint nrml_ind = std::atoi(&data[start]);
		if(nrml_ind != 0) nrml_inds[i] = nrml_ind - 1;
		data[index] = c;

		if(c == '\n') break; //can't consume endline outside of consume line by convetion
		index++;
	}
}

bool Mesh::load_obj(char* data, size_t size)
{
	//simple hashes for switch statement
	constexpr uint8_t v = 'v' + ' ';

	constexpr uint8_t vt = 'v' + 't';
	constexpr uint8_t vn = 'v' + 'n';
	constexpr uint8_t vp = 'v' + 'p';

	constexpr uint8_t f = 'f' + ' ';
	constexpr uint8_t l = 'l' + ' ';

	constexpr uint8_t usemtl = 'u' + 's';
	constexpr uint8_t mtllib = 'm' + 't';

	constexpr uint8_t o = 'o' + ' ';
	constexpr uint8_t g = 'g' + ' ';

	constexpr uint8_t s = 's' + ' ';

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
		case v:
			vertices.push_back(read_vec3(data, index));
			break;

		case vt:
			tex_coords.push_back(read_vec2(data, index));
			break;

		case vn:
			normals.push_back(glm::normalize(read_vec3(data, index)));
			break;

		case f:
			vertex_indices.emplace_back(0);
			tex_coord_indices.emplace_back(~0x0u);
			normal_indices.emplace_back(~0x0u);
			material_indices.emplace_back(material_names.size() - 1u);
			read_face(data, index, vertex_indices.back(), tex_coord_indices.back(), normal_indices.back());
			break;

		case mtllib: 
			mtl_lib = read_str(data, index);
			break;

		case usemtl:
			material_names.push_back(read_str(data, index));
			break;

		case vp: //na
		case l:  //na
		case o: //na
		case g: //na
		case s: //na
			break;

		default:
			printf("\nInvalid line: %lld\n", line_number);
			break;
		}

		consume_line(data, index);
		line_number++;
	}

	tex_coords.emplace_back(0.0f, 0.0f);
	for(uint i = 0; i < tex_coord_indices.size(); ++i)
	{
		if(tex_coord_indices[i][0] == ~0x0u)
		{
			tex_coord_indices[i][0] = tex_coord_indices[i][1] = tex_coord_indices[i][2] = tex_coords.size() - 1;
		}
	}

	for(uint i = 0; i < normal_indices.size(); ++i)
	{
		if(normal_indices[i][0] == ~0x0u)
		{
			glm::vec3 gn = glm::normalize(glm::cross(vertices[vertex_indices[i][1]] - vertices[vertex_indices[i][0]], vertices[vertex_indices[i][2]] - vertices[vertex_indices[i][0]]));
			normal_indices[i][0] = normal_indices[i][1] = normal_indices[i][2] = normals.size();
			normals.push_back(gn);
		}
	}

	struct Key
	{
		uint vi;
		uint ti;
		uint ni;

		bool operator==(const Key& other) const {
			return (vi == other.vi) && (ti == other.ti) && (ni == other.ni);
		}
	};

	struct KeyHasher
	{
		std::size_t operator()(const Key& k) const
		{
			return (std::size_t)k.vi << 42 ^ (std::size_t)k.ti << 21 ^ (std::size_t)k.ni;
		}
	};

	std::unordered_map<Key, uint, KeyHasher> vertex_tangent_map;
	tangent_indices.resize(vertex_indices.size(), glm::uvec3(0));
	for (uint i = 0; i < tangent_indices.size(); ++i)
	{
		glm::uvec3 vi = vertex_indices[i];
		glm::vec3 edge1 = vertices[vi[1]] - vertices[vi[0]];
		glm::vec3 edge2 = vertices[vi[2]] - vertices[vi[0]];
	
		glm::uvec3 ti = tex_coord_indices[i];
		glm::vec2 delta_tc1 = tex_coords[ti[1]] - tex_coords[ti[0]];
		glm::vec2 delta_tc2 = tex_coords[ti[2]] - tex_coords[ti[0]];
	
		float r = 1.0f / (delta_tc1.x * delta_tc2.y - delta_tc1.y * delta_tc2.x);
		if (std::abs(r) < 100000.0f)
		{
			glm::vec3 tangent = r * (delta_tc2.y * edge1 - delta_tc1.y * edge2);
			for (uint j = 0; j < 3; ++j)
			{
				uint index;
				Key key = {vi[j], ti[j], normal_indices[i][j]};
				if (vertex_tangent_map.find(key) != vertex_tangent_map.end())
				{
					index = vertex_tangent_map[key];
					tangents[index] += tangent;
				}
				else
				{
					index = tangents.size();
					tangents.push_back(tangent);
					vertex_tangent_map[key] = index;
				}
				tangent_indices[i][j] = index;
			}
		}
	}
	
	//orthagnalize and normalize tangents
	for (uint i = 0; i < tangents.size(); ++i)
		tangents[i] = glm::normalize(tangents[i]);

	return true;
}

bool Mesh::load_obj(const char* file_path)
{
	printf("Loading: %s\r", file_path);

	std::ifstream is(file_path);
	if (!is.is_open()) return false;
	is.seekg(0, std::ios_base::end);
	std::size_t size = is.tellg();
	is.seekg(0, std::ios_base::beg);

	std::vector<char> data(size);
	is.read((char*)&data[0], size);
	data.push_back('\n');
	is.close();

	load_obj(data.data(), data.size());

	printf("Loaded: %s \n", file_path);
	return true;
};

BuildObject Mesh::get_build_object(uint index)
{
	Triangle triangle({ vertices[vertex_indices[index][0]], vertices[vertex_indices[index][1]], vertices[vertex_indices[index][2]] });
	BuildObject build_object;
	build_object.aabb = triangle.aabb();
	build_object.cost = triangle.cost();
	build_object.index = index;
	return build_object;
}

void Mesh::reorder(std::vector<BuildObject>& ordered_build_objects)
{
	assert(ordered_build_objects.size() == vertex_indices.size());
	std::vector<glm::uvec3> tmp_vrt_inds(vertex_indices);
	std::vector<glm::uvec3> tmp_nrml_inds(normal_indices);
	std::vector<glm::uvec3> tmp_txcd_inds(tex_coord_indices);
	std::vector<glm::uvec3> tmp_tang_inds(tangent_indices);
	std::vector<uint>       tmp_mat_inds(material_indices);


	for (uint32_t i = 0; i < ordered_build_objects.size(); ++i)
	{
		vertex_indices[i]    = tmp_vrt_inds [ordered_build_objects[i].index];
		normal_indices[i]    = tmp_nrml_inds[ordered_build_objects[i].index];
		tex_coord_indices[i] = tmp_txcd_inds[ordered_build_objects[i].index];
		tangent_indices[i]   = tmp_tang_inds[ordered_build_objects[i].index];
		material_indices[i]  = tmp_mat_inds [ordered_build_objects[i].index];
	}
}