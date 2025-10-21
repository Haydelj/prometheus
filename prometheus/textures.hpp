#pragma once
#include "stdafx.hpp"
#include "color.hpp"

class LDRTexture
{
private:
	union Texel
	{
		uint8_t channel[8];
		uint64_t raw;
	};

	std::vector<Texel> _texels;
	int _width{0};
	int _height{0};
	int _comp{0};

	__m256 read(const glm::ivec2& iuv) const
	{
		uint i = iuv.y * _width + iuv.x;
		__m128i _texel = _mm_loadu_si64(&_texels[i].raw);
		return  _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(_texel)), _mm256_set1_ps((1.0f / 255.0f)));
	}

	glm::ivec2 get_nearest(const glm::vec2& uv) const
	{
		glm::ivec2 mv = glm::ivec2(_width, _height);
		glm::ivec2 iuv = glm::ivec2(uv) + mv;
		iuv.x = iuv.x % mv.x; iuv.y = iuv.y % mv.y;
		return  iuv;
	}

	__m256 read_nearest(const glm::vec2& uv) const
	{
		return read(get_nearest(uv));
	}

public:
	LDRTexture() = default;
	LDRTexture(std::string filename)
	{
		printf("Loading: %s\r", filename.c_str());
		stbi_set_flip_vertically_on_load(true);

		stbi_uc* data = stbi_load(filename.c_str(), &_width, &_height, &_comp, 0);
		if(data)
		{
			_texels.resize(_width * _height);
			for(uint i = 0; i < _width * _height; ++i)
				for(uint c = 0; c < _comp; ++c)
					_texels[i].channel[c] = data[i * _comp + c];

			stbi_image_free(data);
			printf("Loaded: %s \n", filename.c_str());
		}
		else printf("Failed: %s \n", filename.c_str());
	}

	LDRTexture(const LDRTexture& other)
	{
		_width = other._width;
		_height = other._height;
		_comp = other._comp;
		_texels = other._texels;
	}

	void add(const LDRTexture& other, uint channel)
	{
		if(_comp == 0)
		{
			_width = other._width;
			_height = other._height;
			_texels.resize(other._texels.size());
		}
		
		for(uint i = 0; i < _width * _height; ++i)
			for(uint c = 0; c < other._comp; ++c)
				_texels[i].channel[channel + c] = other._texels[i].channel[c];

		_comp += other._comp;
	}

	~LDRTexture()
	{

	}

	__m256 sample(const glm::vec2& uv) const
	{
		if(_width == 0 && _height == 0) return _mm256_set1_ps(0.0f);
		if(_width == 1 && _height == 1) return read({0, 0});

		glm::vec2 _uv  = glm::mod(uv, glm::vec2(1.0f)) * glm::vec2(_width, _height);

		__m256 s00 = read_nearest(_uv + glm::vec2(-0.5f, -0.5f));
		__m256 s10 = read_nearest(_uv + glm::vec2(0.5f, -0.5f));
		__m256 s01 = read_nearest(_uv + glm::vec2(-0.5f, 0.5f));
		__m256 s11 = read_nearest(_uv + glm::vec2(0.5f, 0.5f));

		glm::vec2 ic1 = glm::fract(_uv + glm::vec2(0.5f));
		glm::vec2 ic0 = 1.0f - ic1;

		__m256 s0 = _mm256_fmadd_ps(s00, _mm256_set1_ps(ic0.y), _mm256_mul_ps(s01, _mm256_set1_ps(ic1.y)));
		__m256 s1 = _mm256_fmadd_ps(s10, _mm256_set1_ps(ic0.y), _mm256_mul_ps(s11, _mm256_set1_ps(ic1.y)));
		return _mm256_fmadd_ps(s0, _mm256_set1_ps(ic0.x), _mm256_mul_ps(s1, _mm256_set1_ps(ic1.x)));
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
};