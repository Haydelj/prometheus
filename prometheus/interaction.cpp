#include "interaction.hpp"

//approximation from: http://nnp.ucsd.edu/phy120b/student_dirs/shared/gnarly/misc_docs/trig_approximations.pdf
inline static float cos_52s(float x)
{
	float x_sq = x * x;
	//return 0.99940307f + x_sq * (-0.49558072f + 0.03679168f * x_sq);
	return 0.9999932946f + x_sq * (-0.4999124376f + x_sq * (0.0414877472f + x_sq * -0.0012712095f));
}

//only valid to 5.2 digits and for 0 to 2*PI
inline static float cos_52(float x)
{
	return _mm_cvtss_f32(_mm_cos_ps(_mm_set1_ps(x)));

	//x = (x < 0.0f) ? -x : x; // cos(-x) = cos(x)
	//x = x % twopi; // Get rid of values > 2* pi

	uint quad = (uint)(x * (2.0f / PI_F)); // Get quadrant # (0 to 3)
	switch(quad)
	{
	case 0: return cos_52s(x);
	case 1: return -cos_52s(PI_F - x);
	case 2: return -cos_52s(x - PI_F);
	case 3: return cos_52s(2.0f * PI_F - x);
	}

	return 0.0f;
}

//only valid to 5.2 digits and for 0 to 2*PI
inline static float sin_52(float x)
{
	return _mm_cvtss_f32(_mm_sin_ps(_mm_set1_ps(x)));

	x -= PI_F / 2.0f;
	x = abs(x); // cos(-x) = cos(x)

	return cos_52(x);
}

inline static float f_r0(float ior_o, float ior_i)
{
	float sqrt_r0 = (ior_i - ior_o) / (ior_i + ior_o);
	return sqrt_r0 * sqrt_r0;
}

//shlick fresnel term
inline static float f_schlick(const glm::vec3& wm, const glm::vec3& wi, float r0)
{
	float theta = glm::dot(wm, wi);
	return r0 + (1.0f - r0) * powf(1.0f - theta, 5.0f);
}

//shlick fresnel term
inline static glm::vec3 f_schlick(const glm::vec3& wm, const glm::vec3& wi, glm::vec3 r0)
{
	float theta = glm::dot(wm, wi);
	return r0 + (1.0f - r0) * powf(1.0f - theta, 5.0f);
}

//ggx normal distribution
inline static float d_ggx(const glm::vec3& n, const glm::vec3& wm, float a)
{
	float a2 = a * a;
	float ndoth = dot(n, wm);
	float d = ndoth * ndoth * (a2 - 1.0f) + 1.0f;
	return a2 / (PI_F * d * d);
}

//smith ggx masking function
float g1_smith_ggx(const glm::vec3& n, const glm::vec3& w, float a)
{
	float a2 = a * a;
	float ndotw = abs(glm::dot(n, w));
	return 2.0f * ndotw / (ndotw + fast_sqrtf(a2 + (1.0f - a2) * ndotw * ndotw));
}

//smith ggx masking shadowing function
inline static float g2_smith_ggx(const glm::vec3& n, const glm::vec3& wi, const glm::vec3& wo, float a)
{
	return g1_smith_ggx(n, wi, a) * g1_smith_ggx(n, wo, a);
}

inline static glm::vec3 ggx_sample_hemisphere(const glm::vec3& wo, float a, RandomNumberGenerator& rng)
{
	//random numbers
	float u1 = rng.randf();
	float u2 = rng.randf();

	// stretch view
	glm::vec3 woh = glm::normalize(glm::vec3(wo. x * a, wo.y * a, wo.z));

	// -- Build an orthonormal basis with swo, t1, and t2
	float lensq = woh.x * woh.x + woh.y * woh.y;
	glm::vec3 t1 = lensq > 0.0f ? glm::vec3(-woh.y, woh.x, 0.0f) * glm::inversesqrt(lensq) : glm::vec3(1.0f, 0.0f, 0.0f);
	glm::vec3 t2 = glm::cross(woh, t1);

	// sample point with polar coordinates (r, phi)
	float r = fast_sqrtf(u1);
	float phi = 2.0 * PI_F * u2;
	float p1 = r * cosf(phi);
	float p2 = r * sinf(phi);
	float s = 0.5f * (1.0f + woh.z);
	p2 = (1.0 - s) * fast_sqrtf(1.0f - p1 * p1) + s * p2;

	// compute normal
	glm::vec3 nh = p1 * t1 + p2 * t2 + fast_sqrtf(std::max(0.0f, 1.0f - p1 * p1 - p2 * p2)) * woh;

	// unstretch
	return glm::normalize(glm::vec3(nh.x * a, nh.y * a, std::max(0.0f, nh.z)));
}

float evaluate_rayleigh_phase(float cos_theta)
{
	return 0.25f / PI_F * 0.75f * (1.0f + cos_theta * cos_theta);
}

glm::vec3 sample_rayleigh_phase(RandomNumberGenerator& rng)
{
	float cos_theta;
	do
	{
		cos_theta = 2.0f * rng.randf() - 1.0f;
	} while (rng.randf() > (0.5f * (1.0f + cos_theta * cos_theta)));

	float phi = rng.randf() * PI_F * 2.0f;
	float sin_theta = fast_sqrtf(1.0f - cos_theta * cos_theta);
	return glm::vec3(sin_theta * cosf(phi), sin_theta * sinf(phi), cos_theta);
}


float evaluate_henyey_greenstein_phase(float g, float cos_theta)
{
	float g2 = g * g;
	float d = 1.0f + g2 - 2.0f * g * cos_theta;
	d = fast_sqrtf(std::abs(d * d * d));
	return 0.25f / PI_F * (1.0f - g2) / d;
}

glm::vec3 sample_henyey_greenstein_phase(float g, RandomNumberGenerator& rng)
{
	float cos_theta;
	if (std::abs(g) < 1.0e-3f)
	{
		cos_theta = rng.randf() * 2.0f - 1.0f;
	}
	else 
	{
		float g2 = g * g;
		float sqr_term = (1.0f - g2) / (1.0f - g + 2.0f * g * rng.randf());
		cos_theta = (1.0f + g2 - sqr_term * sqr_term) / (2.0f * g);
	}
	cos_theta = glm::clamp(cos_theta, -1.0f, 1.0f);

	float phi = rng.randf() * PI_F * 2.0f;
	float sin_theta = fast_sqrtf(1.0f - cos_theta * cos_theta);
	return glm::vec3(sin_theta * cosf(phi), sin_theta * sinf(phi), cos_theta);
}

glm::vec3 Interaction::sample(const glm::vec3& wo, RandomNumberGenerator& rng) const
{
	switch(type)
	{

	case EMISIVE:
	{
		return glm::vec3(0.0f);
	}

	case LAMBERTIAN:
	{
		glm::mat3 tbn = gen_arbitrary_basis(n);
		return tbn * rng.cos_sample_hemisphere();
	}

	case MICROFACET:
	{
		glm::mat3 tbn = gen_arbitrary_basis(n);
		glm::mat3 itbn = glm::transpose(tbn);

		float a = roughness * roughness;
		float r0 = f_r0(ior_o, ior_i);
		r0 = glm::mix(1.0f, r0, luminance(color));
		r0 = glm::mix(r0, 1.0f, metalness);

		glm::vec3 wm = tbn * ggx_sample_hemisphere(itbn * wo, a, rng);
		float f = f_schlick(wm, wo, r0);

		glm::vec3 wi;
		if(rng.randf() < f) wi = glm::reflect(-wo, wm);
		else                wi = tbn * rng.cos_sample_hemisphere();
		if(glm::dot(n, wi) <= 0.0f) return glm::vec3(0.0f);
		return wi;
	}

	case RAYLEIGH:
	{
		glm::vec3 sample = sample_rayleigh_phase(rng);
		return gen_arbitrary_basis(-wo) * sample;
	}

	case MEI:
	{
		glm::vec3 sample = sample_henyey_greenstein_phase(anisotropy, rng);
		return gen_arbitrary_basis(-wo) * sample;
	}

	}
}

float Interaction::pdf(const glm::vec3& wo, const glm::vec3& wi) const
{
	switch(type)
	{

	case EMISIVE:
	{
		return 0.0f;
	}

	case LAMBERTIAN:
	{
		if(glm::dot(wi, n) <= 0.0f) return 0.0f;
		return glm::dot(wi, n) / PI_F;
	}

	case MICROFACET:
	{
		if(glm::dot(wi, n) <= 0.0f) return 0.0f;

		float a = roughness * roughness;
		float r0 = f_r0(ior_o, ior_i);
		r0 = glm::mix(1.0f, r0, luminance(color));
		r0 = glm::mix(r0, 1.0f, metalness);

		glm::vec3 wm = glm::normalize(wo + wi);
		float f = f_schlick(wm, wo, r0);
		float g1o = g1_smith_ggx(n, wo, a);
		float d = d_ggx(n, wm, a);
		return glm::mix(glm::dot(wi, n) / PI_F, g1o * d / (4.0f * glm::dot(n , wo)), f);
	}

	case RAYLEIGH:
	{
		return evaluate_rayleigh_phase(glm::dot(-wo, wi));
	}

	case MEI:
	{
		return evaluate_henyey_greenstein_phase(anisotropy, glm::dot(-wo, wi));
	}

	}
}

float Interaction::reflectance(const glm::vec3& wo, const glm::vec3& wi, uint lambda) const
{
	switch (type)
	{

	case EMISIVE:
	{
		return 0.0f;
	}

	case LAMBERTIAN:
	{
		if(glm::dot(wi, n) <= 0.0f) return 0.0f;

		float diffuse_albedo = albedo(lambda);
		float attenuation = glm::dot(wi, n) / PI_F;
		return attenuation * diffuse_albedo;
	}

	case MICROFACET:
	{
		if(glm::dot(wi, n) <= 0.0f) return 0.0f;

		float a = roughness * roughness;
		float diffuse_albedo = albedo(lambda);
		float r0 = f_r0(ior_o, ior_i);
		r0 = glm::mix(r0, diffuse_albedo, metalness);
		diffuse_albedo *= (1.0f - metalness);

		glm::vec3 wm = glm::normalize(wo + wi);
		float f = f_schlick(wm, wo, r0);
		float g = g2_smith_ggx(n, wi, wo, a);
		float d = d_ggx(n, wm, a);
		float specular_attenuation = g * d / (4.0f * glm::dot(n, wi) * glm::dot(n, wo));
		float diffuse_attenuation = diffuse_albedo / PI_F;
		return glm::dot(n, wi) * glm::mix(diffuse_attenuation, specular_attenuation, f);
	}

	case RAYLEIGH:
	{
		return albedo(lambda) * evaluate_rayleigh_phase(glm::dot(-wo, wi));
	}

	case MEI:
	{
		return albedo(lambda) * evaluate_henyey_greenstein_phase(anisotropy, glm::dot(-wo, wi));
	}

	}
}

glm::vec3 Interaction::reflectance(const glm::vec3& wo, const glm::vec3& wi) const
{
	switch(type)
	{

	case EMISIVE:
	{
		return glm::vec3(0.0f);
	}

	case LAMBERTIAN:
	{
		if(glm::dot(wi, n) <= 0.0f) return  glm::vec3(0.0f);

		glm::vec3 diffuse_albedo = color;
		float attenuation = glm::dot(wi, n) / PI_F;
		return attenuation * diffuse_albedo;
	}

	case MICROFACET:
	{
		if(glm::dot(wi, n) <= 0.0f) return  glm::vec3(0.0f);

		float a = roughness * roughness;
		glm::vec3 diffuse_albedo = color;
		glm::vec3 r0 = glm::vec3(f_r0(ior_o, ior_i));
		r0 = glm::mix(r0, diffuse_albedo, metalness);
		diffuse_albedo *= (1.0f - metalness);

		glm::vec3 wm = glm::normalize(wo + wi);
		glm::vec3 f = f_schlick(wm, wo, r0);
		float g = g2_smith_ggx(n, wi, wo, a);
		float d = d_ggx(n, wm, a);
		float specular_attenuation = g * d / (4.0f * glm::dot(n, wi) * glm::dot(n, wo));
		glm::vec3 diffuse_attenuation = diffuse_albedo / PI_F;
		return glm::dot(n, wi) * glm::mix(glm::vec3(diffuse_attenuation), glm::vec3(specular_attenuation), f);
	}

	case RAYLEIGH:
	{
		return color * evaluate_rayleigh_phase(glm::dot(-wo, wi));
	}

	case MEI:
	{
		return color  * evaluate_henyey_greenstein_phase(anisotropy, glm::dot(-wo, wi));
	}

	}
}

float Interaction::albedo(uint lambda) const
{
	if(lambda == 0) return luminance(color);
	return glm::dot(bias_rgb[lambda], color);
}

float Interaction::radiance(uint lambda) const
{
	if(type != EMISIVE) return 0.0f;
	return ::radiance(color, lambda);
}

glm::vec3 Interaction::radiance() const
{
	return color;
}
