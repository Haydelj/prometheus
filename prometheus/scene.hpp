#pragma once
#include "stdafx.hpp"

#include "mesh.hpp"
#include "textures.hpp"
#include "interaction.hpp"
#include "ray.hpp"
#include "volume.hpp"
#include "intersect-opt0.hpp"

struct SurfaceMaterial
{
	uint normal_index;
	uint albedo_index;
	uint roughness_index;
	uint metalness_index;
	uint emission_index;
};

struct VolumeMaterial
{
	glm::vec3 albedo;
	glm::vec3 emission;
	uint phase;
	float anisotropy;
};

class Scene
{
public:
	Mesh mesh;
	Volume volume;
	std::vector<float> texture_multiplyers;
	std::vector<Texture> textures;
	std::vector<SurfaceMaterial> surface_materials;
	std::vector<VolumeMaterial> volume_materials;
	std::vector<PackedBVHNode> packed_nodes;

private:
	float mesh_light_cdf_total;
	std::vector<float> mesh_light_cdf;
	std::vector<uint> mesh_light_indices;

	float illuminant_cdf_total;
	std::vector<float> illuminant_cdf;
	std::vector<float> illuminant_pdf;

public:
	Scene(std::string file_path, std::string file_name);
	bool load_mtl(const char* file_path);

	uint gen_lambda(RandomNumberGenerator& rng, float& pdf);

	Interaction gen_interaction(const Ray& ray, const Hit& hit);

	void sample_mesh_light(const glm::vec3& pos, RandomNumberGenerator& rng, Hit& hit, glm::vec3& wi, float& pdf);
	float sample_background(glm::vec3 wi, uint lambda);
};
