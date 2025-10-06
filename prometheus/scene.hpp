#pragma once
#include "stdafx.hpp"

#include "mesh.hpp"
#include "textures.hpp"
#include "interaction.hpp"
#include "ray.hpp"
#include "volume.hpp"
#include "intersect-opt.hpp"


class MeshLight
{
public:
	struct Sample
	{
		glm::vec3 color{0.0f};
		glm::vec3 p{0.0f};
		glm::vec3 gn{0.0f};
		float pdf{0.0f};
		uint node_id{~0u};

		float radiance(uint lambda) { return ::radiance(color, lambda); }
		glm::vec3 radiance() { return color; }
	};

	struct Light
	{
		glm::vec3 color{0.0f};
		float pdf{0.0f};
		uint node_id{~0u};

		float radiance(uint lambda) { return ::radiance(color, lambda); }
		glm::vec3 radiance() { return color; }
	};

	bool valid{false};

private:
	std::vector<float> _cdf;
	std::vector<Light> _lights;
	std::vector<CompressedWideBVH::Node> _nodes;

public:
	MeshLight() {};
	void build(const Mesh& mesh, const std::vector<glm::vec3>& radiances);

	Sample sample(RandomNumberGenerator& rng) const;
	bool intersect(const Ray& ray, Hit& hit, uint node_id = ~0u) const;
	Light light(const Hit& hit) const;
};


class EVMap
{
public:
	struct Sample
	{
		glm::vec3 wi{0.0f};
		glm::vec3 color{0.0f};
		float pdf{0.0f};

		float radiance(uint lambda) { return ::radiance(color, lambda); }
		glm::vec3 radiance() { return color; }
	};

	bool valid{false};

private:
	std::vector<float> _cdf;
	std::vector<float> _pdf;
	HDRTexture _map;

public:
	EVMap(const std::string& file_name);
	EVMap(const glm::vec3& color);
	Sample sample(RandomNumberGenerator& rng) const;
	Sample sample(const glm::vec3& wi) const;
};

class Scene
{
public:
	struct alignas(32) SurfaceMaterial
	{
		uint8_t model{LAMBERTIAN};
		uint8_t use_nm : 1;
		uint8_t use_cm : 1;
		uint8_t use_rm : 1;
		uint8_t use_mm : 1;
		uint nm_index;
		union
		{
			glm::vec3 color;
			uint cm_index;
		};
		union
		{
			float roughness;
			uint rm_index;
		};
		union
		{
			float metalness;
			uint mm_index;
		};
		float ior;

		SurfaceMaterial()
		{
			model = LAMBERTIAN;
			use_nm = 0;
			use_cm = 0;
			use_rm = 0;
			use_mm = 0;
			nm_index = 0;
			color = glm::vec3(1.0f);
			roughness = 0.0f;
			metalness = 0.0f;
			ior = 1.52f;
		}
	};

	struct VolumeMaterial
	{
		uint model{RAYLEIGH};
		float anisotropy;
		glm::vec3 albedo;
	};

	Mesh mesh;
	MeshLight mesh_light;
	EVMap ev_map;
	Volume volume;

	std::vector<LDRTexture> textures;
	std::vector<SurfaceMaterial> surface_materials;
	std::vector<VolumeMaterial> volume_materials;
	std::vector<CompressedWideBVH::Node> nodes;

public:
	Scene(std::string file_path, std::string file_name, std::string texture_path, std::string ev_file_path = "");
	bool load_mtl(std::string file_path, std::string texture_path);

	bool intersect(const Ray& ray, Hit& hit, uint flags = 0);
	Interaction get_interaction(const Ray& ray, const Hit& hit);
};
