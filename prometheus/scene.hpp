#pragma once
#include "stdafx.hpp"

#include "mesh.hpp"
#include "textures.hpp"
#include "interaction.hpp"
#include "ray.hpp"
#include "volume.hpp"
#include "intersect-opt2.hpp"

struct SurfaceMaterial
{
	uint model{LAMBERTIAN};
	uint normal_index{0};
	uint albedo_index{0};
	uint roughness_index{0};
	uint metalness_index{0};
	float ior{1.5f};
	float emmission{0.0f};
};

struct VolumeMaterial
{
	uint model{RAYLEIGH};
	float anisotropy;
	glm::vec3 albedo;
};

class Scene
{
public:
	Mesh mesh;
	Volume volume;
	std::vector<LDRTexture> textures;
	std::vector<SurfaceMaterial> surface_materials;
	std::vector<VolumeMaterial> volume_materials;
	std::vector<CompressedWideBVH::Node> nodes;

	HDRTexture ev_map;

	struct Sample
	{
		uint index;
		float pdf;
	};

private:
	float ml_area;
	std::vector<float> ml_cdf;
	std::vector<float> ml_pdf;
	std::vector<uint> mesh_light_indices;

	std::vector<float> ev_cdf;
	std::vector<float> ev_pdf;

	std::vector<float> lambda_cdf;
	std::vector<float> lambda_pdf;

public:
	Scene(std::string file_path, std::string file_name, std::string texture_path, std::string ev_file_path = "");
	bool load_mtl(std::string file_path, std::string texture_path);

	uint gen_lambda(RandomNumberGenerator& rng, float& pdf);

	Interaction gen_interaction(const Ray& ray, const Hit& hit, RandomNumberGenerator& rng);

	void sample_mesh_light(const glm::vec3& pos, RandomNumberGenerator& rng, Hit& hit, glm::vec3& wi, float& pdf);
	void sample_enviorment_light(RandomNumberGenerator& rng, glm::vec3& value, glm::vec3& wi, float& pdf);
	glm::vec3 sample_enviornment(const glm::vec3& wi);
};
