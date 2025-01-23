#include "random-number-generator.hpp"

RandomNumberGenerator::RandomNumberGenerator(uint32_t seed)
{
	this->seed(seed);
}

void RandomNumberGenerator::seed(uint32_t seed)
{
	_rng_state = _hash((seed | 1u << 31) * 2147483647u);
}

uint32_t RandomNumberGenerator::randi()
{
	uint32_t r = _rng_state;
	_rng_state = _faster_hash(_rng_state);
	return r;
}

float RandomNumberGenerator::randf()
{
	return _build_float(randi());
}


uint32_t RandomNumberGenerator::_hash(uint32_t u)
{
	u = (u + 0x7ed55d16u) + (u << 12u);
	u = (u ^ 0xc761c23cu) ^ (u >> 19u);
	u = (u + 0x165667b1u) + (u << 5u);
	u = (u + 0xd3a2646cu) ^ (u << 9u);
	u = (u + 0xfd7046c5u) + (u << 3u);
	u = (u ^ 0xb55a4f09u) ^ (u >> 16u);
	return u;
}

uint32_t RandomNumberGenerator::_fast_hash(uint32_t u)
{
	u += u << 10;
	u ^= u >> 6;
	u += u << 3;
	u ^= u >> 11;
	u += u << 15;
	return u;
}

uint32_t RandomNumberGenerator::_faster_hash(uint32_t u)
{
	return 1664525 * u + 1013904223;
}

float RandomNumberGenerator::_build_float(uint32_t u)
{
	uint32_t bits = u & 0x007FFFFFu | 0x3F800000u;
	return *((float*)(&bits)) - 1.0f;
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
	float u1 = 0.0f, u2 = 0.0f;
	while (u1 == 0.0f || u2 == 0.0f) {
		u1 = randf();
		u2 = randf();
	}
	return fast_sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI_F * u2);
}