#pragma once
#include "stdafx.hpp"
#include "color.hpp"



class LDRTexture
{
private:
	struct alignas(4) Texel
	{
		uint8_t r;
		uint8_t g;
		uint8_t b;
		uint8_t a;
	};

	Texel* _pixels{nullptr};
	int _width{0};
	int _height{0};
	bool _use_gamma{false};

	glm::vec3 read(const glm::ivec2& iuv) const
	{
		uint i = iuv.y * _width + iuv.x;
		return glm::vec3(_pixels[i].r, _pixels[i].g, _pixels[i].b) * (1.0f / 255.0f);
	}

	glm::ivec2 get_nearest(const glm::vec2& uv) const
	{
		glm::ivec2 mv = glm::ivec2(_width, _height);
		glm::ivec2 iuv = glm::ivec2(uv) + mv;
		iuv.x = iuv.x % mv.x; iuv.y = iuv.y % mv.y;
		return  iuv;
	}

	glm::vec3 read_nearest(const glm::vec2& uv) const
	{
		glm::vec3 v = read(get_nearest(uv));
		if (_use_gamma) v = gamma_to_linear(v);
		return v;
	}

public:
	LDRTexture(std::string filename, bool srgb = false) : _use_gamma(srgb)
	{
		printf("Loading: %s\r", filename.c_str());
		int comp;
		stbi_set_flip_vertically_on_load(true);
		_pixels = (Texel*)stbi_load(filename.c_str(), &_width, &_height, &comp, STBI_rgb_alpha);
		if(_pixels) printf("Loaded: %s \n", filename.c_str());
		else        printf("Failed: %s \n", filename.c_str());
	}

	LDRTexture(const LDRTexture& other)
	{
		_width = other._width;
		_height = other._height;
		_use_gamma = other._use_gamma;
		_pixels = (Texel*)malloc(sizeof(Texel) * _width * _height);
		if(_pixels && other._pixels)
			std::memcpy(_pixels, other._pixels, sizeof(Texel) * _width * _height);
	}

	~LDRTexture()
	{
		if(_pixels)
			free(_pixels);
	}

	glm::vec3 sample(const glm::vec2& uv) const
	{
		if(_width == 0 && _height == 0) return glm::vec3(0.0f);
		if(_width == 1 && _height == 1) return read({0, 0});

		glm::vec2 _uv  = glm::mod(uv, glm::vec2(1.0f)) * glm::vec2(_width, _height);
		glm::vec3 s00 = read_nearest(_uv + glm::vec2(-0.5f, -0.5f));
		glm::vec3 s10 = read_nearest(_uv + glm::vec2(0.5f, -0.5f));
		glm::vec3 s01 = read_nearest(_uv + glm::vec2(-0.5f, 0.5f));
		glm::vec3 s11 = read_nearest(_uv + glm::vec2(0.5f, 0.5f));

		glm::vec2 ic = glm::fract(_uv + glm::vec2(0.5f));
		glm::vec3 s0 = glm::mix(s00, s01, ic.y);
		glm::vec3 s1 = glm::mix(s10, s11, ic.y);
		return glm::mix(s0, s1, ic.x);
	}

	glm::vec3 sample_bulb(const glm::vec2& uv)
	{
		glm::vec2 _uv = uv * glm::vec2(_width, _height);
		glm::vec2 d = glm::fract(_uv - glm::vec2(0.5f));
		if(glm::length2(d) > (0.2)) return glm::vec3(0.0f);
		else                        return read_nearest(_uv);

	}
};

class HDRTexture
{
public:
	struct Pixel
	{
		float r;
		float g;
		float b;
	};

	Pixel* _pixels;
	int _width;
	int _height;

	glm::vec3 read(const glm::ivec2& iuv) const
	{
		int i = iuv.y * _width + iuv.x;
		return glm::vec3(_pixels[i].r, _pixels[i].g, _pixels[i].b);// *(1.0f / 255.0f);
	}

	glm::ivec2 get_nearest(const glm::vec2& uv) const
	{
		glm::ivec2 mv = glm::ivec2(_width, _height);
		glm::ivec2 iuv = glm::ivec2(uv) + mv;
		iuv.x = iuv.x % mv.x; iuv.y = iuv.y % mv.y;
		return  iuv;
	}

	glm::vec3 read_nearest(const glm::vec2& uv) const
	{
		return read(get_nearest(uv));
	}

	HDRTexture(glm::vec3 value)
	{
		_pixels = (Pixel*)malloc(sizeof(Pixel));
		_width = _height = 1;
		if(_pixels)
		{
			_pixels[0].r = value[0];
			_pixels[0].g = value[1];
			_pixels[0].b = value[2];
		}
	}

	HDRTexture(std::string filename)
	{
		if(filename == "") return;
		printf("Loading: %s\r", filename.c_str());
		int comp; stbi_set_flip_vertically_on_load(true);
		_pixels = (Pixel*)stbi_loadf(filename.c_str(), &_width, &_height, &comp, STBI_rgb);
		if(_pixels) printf("Loaded: %s \n", filename.c_str());
		else        printf("Failed: %s \n", filename.c_str());
	}

	~HDRTexture()
	{
		free(_pixels);
	}

	glm::vec3 sample(const glm::vec2& uv) const
	{
		glm::vec2 _uv = uv * glm::vec2(_width, _height);
		glm::vec3 s00 = read_nearest(_uv + glm::vec2(-0.5f, -0.5f));
		glm::vec3 s10 = read_nearest(_uv + glm::vec2(0.5f, -0.5f));
		glm::vec3 s01 = read_nearest(_uv + glm::vec2(-0.5f, 0.5f));
		glm::vec3 s11 = read_nearest(_uv + glm::vec2(0.5f, 0.5f));

		glm::vec2 ic = glm::fract(_uv + glm::vec2(0.5f));
		glm::vec3 s0 = glm::mix(s00, s01, ic.y);
		glm::vec3 s1 = glm::mix(s10, s11, ic.y);
		return  glm::mix(s0, s1, ic.x);
	}

	glm::vec3 sample_bulb(const glm::vec2& uv)
	{
		glm::vec2 _uv = uv * glm::vec2(_width, _height);
		glm::vec2 d = glm::fract(_uv - glm::vec2(0.5f));
		if(glm::length2(d) > (0.2)) return glm::vec3(0.0f);
		else                        return read_nearest(_uv);

	}
};