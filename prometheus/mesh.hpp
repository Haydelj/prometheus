#pragma once

#include "stdafx.hpp"

#include "triangle.hpp"
#include "bvh.hpp"

class Mesh
{
public:
	std::vector<glm::uvec3> vertex_indices;
	std::vector<glm::uvec3> normal_indices;
	std::vector<glm::uvec3> tangent_indices;
	std::vector<glm::uvec3> tex_coord_indices;

	std::vector<glm::vec3> vertices;
	std::vector<glm::vec3> normals;
	std::vector<glm::vec3> tangents;
	std::vector<glm::vec2> tex_coords;

	std::vector<uint> material_indices;
	std::vector<std::string> material_names;
	std::string mtl_lib;

	BVH* bvh;

private:
	float _area{0.0f};

public:
	Mesh(std::string file_path, std::string file_name);
	~Mesh();

	bool load_obj(const char* file_path);
	bool load_obj(char* data, size_t size);
	void build_bvh();

	uint size() { return static_cast<uint>(vertex_indices.size()); }
	void reorder(std::vector<BuildObject>& ordered_build_objects);
	BuildObject get_build_object(uint index);
};