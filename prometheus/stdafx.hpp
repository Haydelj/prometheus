#pragma once

#include <crtdbg.h>
#ifdef _DEBUG
#define _new new ( _NORMAL_BLOCK , __FILE__ , __LINE__ )
#else
#define _new new
#endif

#include "tiny_dng_loader.h"
#include "tiny_dng_writer.h"

//stb image
#include "stb_image.h"
#include "stb_image_write.h"

#include "GLM/glm.hpp"
#include <glm/gtx/quaternion.hpp>
#include <glm/gtc/integer.hpp>
#include <GL/glew.h>
#include <GL/freeglut.h>
#include <OpenImageDenoise/oidn.h>

//stl
#include <algorithm>
#include <map>
#include <set>
#include <unordered_map>
#include <barrier>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <thread>

//intrinsics
#include <immintrin.h>

//windows threading
#include <windows.h>
#include <tchar.h>
#include <strsafe.h>

typedef unsigned int uint;

#define PI_F 3.14159265358979f

inline float fast_sqrtf(float in)
{
	return _mm_cvtss_f32(_mm_sqrt_ss(_mm_set_ps1(in)));
}

inline uint as_u32(float f)
{
	return *(uint*)&f;
}

inline float as_f32(uint u)
{
	return *(float*)&u;
}

inline float fast_lnf(float a)
{
	float m, r, s, t, i, f;
	int32_t e;

	e = (as_u32(a) - 0x3f2aaaab) & 0xff800000;
	m = as_f32(as_u32(a) - e);
	i = (float)e * 1.19209290e-7f; // 0x1.0p-23
	/* m in [2/3, 4/3] */
	f = m - 1.0f;
	s = f * f;
	/* Compute log1p(f) for f in [-1/3, 1/3] */
	r = fmaf(0.230836749f, f, -0.279208571f); // 0x1.d8c0f0p-3, -0x1.1de8dap-2
	t = fmaf(0.331826031f, f, -0.498910338f); // 0x1.53ca34p-2, -0x1.fee25ap-2
	r = fmaf(r, s, t);
	r = fmaf(r, s, f);
	r = fmaf(i, 0.693147182f, r); // 0x1.62e430p-1 // log(2) 
	return r;
}

//Courtesy of Cem Yuksel
template <bool ascending = true, typename T>
inline void fast_sort2(T const in[2], T out[2])
{
	T r0 = std::min(in[1], in[0]);
	T r1 = std::max(in[0], in[1]);
	if(ascending) { out[0] = r0; out[1] = r1; }
	else { out[0] = r1; out[1] = r0; }
}

//Courtesy of Cem Yuksel
template <bool ascending = true, typename T>
inline void fast_sort4(T const in[4], T out[4])
{
	T n01 = std::min(in[1], in[0]);
	T x01 = std::max(in[0], in[1]);
	T n23 = std::min(in[2], in[3]);
	T x23 = std::max(in[3], in[2]);
	T r0 = std::min(n01, n23);
	T x02 = std::max(n23, n01);
	T n13 = std::min(x01, x23);
	T r3 = std::max(x23, x01);
	T r1 = std::min(x02, n13);
	T r2 = std::max(n13, x02);
	if(ascending) { out[0] = r0; out[1] = r1; out[2] = r2; out[3] = r3; }
	else { out[0] = r3; out[1] = r2; out[2] = r1; out[3] = r0; }
}

inline glm::vec3 gen_arbitrary_tangent(const glm::vec3& normal)
{
	if (std::abs(normal[0]) < 0.707106f)
		return glm::normalize(glm::vec3(1.0f, 0.0f, 0.0f) - normal * normal.x);
	return glm::normalize(glm::vec3(0.0f, 1.0f, 0.0f) - normal * normal.y);
}

inline glm::mat3 gen_arbitrary_basis(const glm::vec3& normal)
{
	glm::vec3 tan = gen_arbitrary_tangent(normal);
	glm::vec3 bitan = glm::cross(normal, tan);
	return glm::mat3(tan, bitan, normal);
}
