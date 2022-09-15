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
#include <unordered_map>
#include <barrier>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <thread>

#include <mmintrin.h>  //MMX
#include <xmmintrin.h> //SSE
#include <emmintrin.h> //SSE2
#include <pmmintrin.h> //SSE3
#include <tmmintrin.h> //SSSE3
#include <smmintrin.h> //SSE4.1
#include <nmmintrin.h> //SSE4.2
#include <ammintrin.h> //SSE4A
#include <wmmintrin.h> //AES
#include <immintrin.h> //AVX, AVX2, FMA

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

//Courtesy of Cem Yuksel
template <bool ascending = true, typename T>
inline void _fast_sort2(T const in[2], T out[2])
{
	T r0 = std::min(in[1], in[0]);
	T r1 = std::max(in[0], in[1]);
	if(ascending) { out[0] = r0; out[1] = r1; }
	else { out[0] = r1; out[1] = r0; }
}

//Courtesy of Cem Yuksel
template <bool ascending = true, typename T>
inline void _fast_sort4(T const in[4], T out[4])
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
