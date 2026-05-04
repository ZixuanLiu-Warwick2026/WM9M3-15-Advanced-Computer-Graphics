#pragma once

#include "Core.h"
#include <random>
#include <algorithm>
#include <cmath>

class Sampler
{
public:
	virtual float next() = 0;
};

class MTRandom : public Sampler
{
public:
	std::mt19937 generator;
	std::uniform_real_distribution<float> dist;
	MTRandom(unsigned int seed = 1) : dist(0.0f, 1.0f)
	{
		generator.seed(seed);
	}
	float next()
	{
		return dist(generator);
	}
};

// Note all of these distributions assume z-up coordinate system
class SamplingDistributions
{
public:
	static Vec3 uniformSampleHemisphere(float r1, float r2)
	{
		float z = r1;
		float phi = 2.0f * M_PI * r2;

		float sinTheta = sqrtf(std::max(0.0f, 1.0f - z * z));

		float x = sinTheta * cosf(phi);
		float y = sinTheta * sinf(phi);

		return Vec3(x, y, z);
	}

	static float uniformHemispherePDF(const Vec3 wi)
	{
		if (wi.z > 0.0f)
		{
			return 1.0f / (2.0f * M_PI);
		}

		return 0.0f;
	}

	static Vec3 cosineSampleHemisphere(float r1, float r2)
	{
		float radius = sqrtf(r1);
		float phi = 2.0f * M_PI * r2;

		float x = radius * cosf(phi);
		float y = radius * sinf(phi);
		float z = sqrtf(std::max(0.0f, 1.0f - x * x - y * y));

		return Vec3(x, y, z);
	}

	static float cosineHemispherePDF(const Vec3 wi)
	{
		if (wi.z > 0.0f)
		{
			return wi.z / M_PI;
		}

		return 0.0f;
	}

	static Vec3 uniformSampleSphere(float r1, float r2)
	{
		float z = 1.0f - 2.0f * r1;
		float phi = 2.0f * M_PI * r2;

		float sinTheta = sqrtf(std::max(0.0f, 1.0f - z * z));

		float x = sinTheta * cosf(phi);
		float y = sinTheta * sinf(phi);

		return Vec3(x, y, z);
	}

	static float uniformSpherePDF(const Vec3& wi)
	{
		return 1.0f / (4.0f * M_PI);
	}
};