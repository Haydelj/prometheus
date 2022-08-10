#pragma once
#include "stdafx.hpp"

#include "mesh.hpp"
#include "textures.hpp"
#include "interaction.hpp"
#include "ray.hpp"

struct SurfaceMaterial
{
	uint albedo_index;
	uint roughness_index;
	uint metalness_index;
	uint emission_index;
	uint model;
};

class Scene
{
public:
	Mesh mesh;
	std::vector<float> texture_multiplyers;
	std::vector<Texture> textures;
	std::vector<SurfaceMaterial> materials;

	char* data;

private:
	float mesh_light_area;
	std::vector<float> mesh_light_cdf;
	std::vector<uint> mesh_light_indices;

public:
	Scene(std::string file_path, std::string file_name);

	bool load_mtl(const char* file_path);

	SurfaceInteraction gen_interaction(const Hit& hit);

	float sample_mesh_light(const glm::vec3& pos, RandomNumberGenerator& rng, Hit& hit, glm::vec3& wi);

	float sample_background(glm::vec3 wi, uint lambda) { return d65[lambda - 300]; }
};

