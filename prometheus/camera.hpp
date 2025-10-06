#pragma once
#include "stdafx.hpp"

#include "ray.hpp"
#include "random-number-generator.hpp"
#include "color.hpp"

class Camera
{
public:
	glm::vec2 sensor_size;
	glm::uvec2 res;
	std::vector<glm::vec3> sensor_response_buffer;
	std::vector<glm::vec3> albedo_buffer;
	float exp{1.0f};
	float iso{100.0f};
	float shutter{1.0e-3f};
	float aperture{1.0f};

private:
	float _focal_depth, _inv_focal_depth, _focal_length;
	glm::vec2 _effective_aperture_size, _focal_plane_size;
	glm::vec3 _position, _x, _y, _z;
	bool _clamped_sensor_response;

	std::vector<float> _lambda_cdf;
	std::vector<float> _lambda_pdf;

	OIDNDevice _device;
	OIDNFilter _filter;

public:
	Camera(glm::uvec2 sensor_res, glm::vec2 sensor_size, float focal_length, float aperture_stops);

	void look_at(const glm::vec3& position, const glm::vec3& target, const glm::vec3& up);
	void set_focal_length(float focal_length);
	void set_aperature(float aperture_stops);
	void set_exp(float exp) { 
		this->exp = powf(2.0f, exp); 
		shutter = 0.1f * this->exp * (aperture * aperture) / iso;
	}
	void set_sensor_res(const glm::uvec2& sensor_res) { 
		this->res = sensor_res; 
		sensor_response_buffer.resize(sensor_res.x * sensor_res.y);
		albedo_buffer.resize(sensor_res.x * sensor_res.y); 
	}

	Ray generate_ray(const glm::uvec2& pixel_pos, RandomNumberGenerator* rng = nullptr, bool sample_pxiel = true, bool sample_aperature = true);
	uint generate_lambda(RandomNumberGenerator& rng, float& pdf);
	uint generate_lambda(RandomNumberGenerator& rng);

	void get_frustum(glm::vec3 f[4])
	{
		glm::vec3 c[4];
		c[0] = glm::normalize(generate_ray({0u, 0u}).d);
		c[2] = glm::normalize(generate_ray({0u, res.y}).d);
		c[3] = glm::normalize(generate_ray(res).d);
		c[1] = glm::normalize(generate_ray({res.x, 0u}).d);
		f[0] = glm::cross(c[0], c[1]);
		f[1] = glm::cross(c[1], c[2]);
		f[2] = glm::cross(c[2], c[3]);
		f[3] = glm::cross(c[3], c[0]);
	}


	glm::vec3 sensor_response(float randiance, uint lambda);
	glm::vec3 sensor_response(const glm::vec3& rgb);
	glm::vec3 tonemap(const glm::vec3& rgb);

	void denoise_sensor();
	void copy_pixel(uint index, uint8_t* target);
	void copy_pixel(uint x, uint y, uint8_t* target);
	void copy_frame_buffer(uint8_t* target);
	void save_frame_buffer(std::string file_name);
};