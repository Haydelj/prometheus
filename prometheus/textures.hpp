#pragma once
#include "stdafx.hpp"

inline static glm::vec3 convert_lrgb_to_srgb(const glm::vec3& lrgb)
{
	return glm::pow(lrgb, glm::vec3(1.0f / 2.2f));
}

inline static glm::vec3 convert_srgb_to_lrgb(const glm::vec3& srgb)
{
	return glm::pow(srgb, glm::vec3(2.2f));
}

class Texture
{
private:
	struct alignas(4) _Pixel
	{
		uint8_t r;
		uint8_t g;
		uint8_t b;
		uint8_t a;
	};

	_Pixel* _pixels;
	int _width;
	int _height;

	inline glm::vec3 read(const glm::ivec2& iuv) const
	{
		uint i = iuv.y * _width + iuv.x;
		return glm::vec3(_pixels[i].r, _pixels[i].g, _pixels[i].b) * (1.0f / 255.0f);
	}

	inline glm::ivec2 get_nearest(const glm::vec2& uv) const
	{
		glm::ivec2 mv = glm::ivec2(_width, _height);
		glm::ivec2 iuv = glm::ivec2(uv) + mv;
		iuv.x = iuv.x % mv.x; iuv.y = iuv.y % mv.y;
		return  iuv;
	}

	inline glm::vec3 read_nearest(const glm::vec2& uv) const
	{
		return convert_srgb_to_lrgb(read(get_nearest(uv)));
	}


public:
	Texture(const Texture& other)
	{
		_width = other._width;
		_height = other._height;
		_pixels = _new _Pixel[_width * _height];
		for(uint i = 0; i < _width * _height; ++i)
		{
			_pixels[i] = other._pixels[i];
		}
	}

	Texture(std::string filename)
	{
		printf("Loading: %s\r", filename.c_str());
		int comp;
		stbi_set_flip_vertically_on_load(true);
		uint8_t* data = stbi_load(filename.c_str(), &_width, &_height, &comp, STBI_rgb_alpha);

		_pixels = _new _Pixel[_width * _height];
		for(uint i = 0; i < _width * _height * 4; ++i)
			((uint8_t*)_pixels)[i] = data[i];

		stbi_image_free(data);
		printf("Loaded: %s \n", filename.c_str());
	}

	Texture(float value)
	{
		_pixels = _new _Pixel[1];
		_width =_height = 1;
		_pixels[0].r = _pixels[0].g = _pixels[0].b = _pixels[0].a = (uint8_t)(value * 255.0f + 0.5f);
	}

	Texture(glm::vec3 value)
	{
		_pixels = _new _Pixel[1];
		_width = _height = 1;
		_pixels[0].r = (uint8_t)(value[0] * 255.0f + 0.5f);
		_pixels[0].g = (uint8_t)(value[1] * 255.0f + 0.5f);
		_pixels[0].b = (uint8_t)(value[2] * 255.0f + 0.5f);
		_pixels[0].a = 255;
	}

	~Texture()
	{
		delete[] _pixels;
	}

	glm::vec3 sample(const glm::vec2& uv) const
	{
		if(_width == 1 && _height == 1) return glm::vec3(_pixels[0].r, _pixels[0].g, _pixels[0].b) * (1.0f / 255.0f);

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
};

class HDRImageTexture
{
private:
	struct Pixel
	{
		float r;
		float g;
		float b;
	};

	Pixel* pixels;
	int _width;
	int _height;

	inline glm::vec3 read(const glm::ivec2& iuv) const
	{
		int i = iuv.y * _width + iuv.x;
		return glm::vec3(pixels[i].r, pixels[i].g, pixels[i].b);// *(1.0f / 255.0f);
	}

	inline glm::ivec2 get_nearest(const glm::vec2& uv) const
	{
		glm::ivec2 mv = glm::ivec2(_width, _height);
		glm::ivec2 iuv = glm::ivec2(uv) + mv;
		iuv.x = iuv.x % mv.x; iuv.y = iuv.y % mv.y;
		return  iuv;
	}

	inline glm::vec3 read_nearest(const glm::vec2& uv) const
	{
		return read(get_nearest(uv));
	}


public:
	HDRImageTexture(std::string filename)
	{
		std::cout << "Loading: " << filename << "\r";
		int comp;
		stbi_set_flip_vertically_on_load(true);
		pixels = (Pixel*)stbi_loadf(filename.c_str(), &_width, &_height, &comp, STBI_rgb);
		if (pixels) std::cout << "Loaded: " << filename << "\n";
	}

	~HDRImageTexture()
	{
		delete[] pixels;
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
};