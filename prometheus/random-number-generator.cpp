#include "random-number-generator.hpp"

RandomNumberGenerator::RandomNumberGenerator(uint64_t seed) : _state(seed) {}

//split mix 64
uint32_t RandomNumberGenerator::randi()
{
	_state += 0x9E3779B97F4A7C15;

	uint64_t z = _state;
	z ^= z >> 30;
	z *= 0xBF58476D1CE4E5B9;
	z ^= z >> 27;
	z *= 0x94D049BB133111EB;
	z ^= z >> 31;
	return z;
}

float RandomNumberGenerator::randf()
{
	return _build_float(randi());
}

float RandomNumberGenerator::_build_float(uint32_t u)
{
	uint32_t bits = u & 0x007FFFFFu | 0x3F800000u;
	return *(float*)&bits - 1.0f;
}

uint RandomNumberGenerator::sample_spectrum()
{
	//390 - 780
	return (randi() % 391) + 390;
}

glm::vec2 RandomNumberGenerator::sample_circle()
{
	float r = fast_sqrtf(randf());
	float theta = 2.0f * PI_F * randf();
	return glm::vec2(r * std::cos(theta), r * std::sin(theta));
}

glm::vec3 RandomNumberGenerator::cos_sample_hemisphere()
{
	glm::vec2 rand = randv2();
	float r = fast_sqrtf(rand.x);
	float theta = 2.0f * PI_F * rand.y;

	float x = r * std::cos(theta);
	float y = r * std::sin(theta);

	return glm::vec3(x, y, fast_sqrtf(1.0f - rand.x));
}

glm::vec3 RandomNumberGenerator::sample_sphere()
{
	glm::vec3 r;
	do
	{
		r = randv3() * 2.0f - glm::vec3(1.0f);
	} while (glm::length2(r) < 0.01f);
	return glm::normalize(r);
}

float RandomNumberGenerator::sample_gaussian()
{
	return sample_gaussian_2d().x;
}

glm::vec2 RandomNumberGenerator::sample_gaussian_2d()
{
	float u1 = 0.0f, u2 = 0.0f;
	while(u1 == 0.0f) u1 = randf();
	while(u2 == 0.0f) u2 = randf();
	float r = fast_sqrtf(-2.0f * fast_lnf(u1));
	float t = 2.0f * PI_F * u2;
	return glm::vec2(std::cos(t), std::sin(t)) * r;
}

glm::vec2 RandomNumberGenerator::sample_aperature()
{
	return randv2();
}

uint RandomNumberGenerator::sample_cdf(const std::vector<float>& cdf)
{
	uint start = 0;
	uint end = cdf.size();

	float rand = randf();
	while((start + 1) != end)
	{
		uint middle = (start + end) / 2;
		if(rand >= cdf[middle]) start = middle;
		else                    end = middle;
	}

	return start;
}