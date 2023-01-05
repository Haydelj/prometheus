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
	uint normal_index{0};
	uint albedo_index{0};
	uint roughness_index{0};
	uint metalness_index{0};
	uint emission_index{0};
};

struct VolumeMaterial
{
	uint phase;
	glm::vec3 albedo;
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

	HDRImageTexture ev_map;

private:
	float mesh_light_cdf_total;
	std::vector<float> mesh_light_cdf;
	std::vector<uint> mesh_light_indices;

	std::vector<float> ev_light_cdf;
	float ev_light_cdf_total;

	float illuminant_cdf_total;
	std::vector<float> illuminant_cdf;
	std::vector<float> illuminant_pdf;

public:
	Scene(std::string file_path, std::string file_name, std::string ev_file_path = "");
	bool load_mtl(const char* file_path);

	uint gen_lambda(RandomNumberGenerator& rng, float& pdf);

	Interaction gen_interaction(const Ray& ray, const Hit& hit, RandomNumberGenerator& rng);

	void sample_mesh_light(const glm::vec3& pos, RandomNumberGenerator& rng, Hit& hit, glm::vec3& wi, float& pdf);
	void sample_enviorment_light(RandomNumberGenerator& rng, glm::vec3& value, glm::vec3& wi, float& pdf);
	glm::vec3 sample_enviornment(const glm::vec3& wi);
};
