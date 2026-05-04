#pragma once

#include "Core.h"
#include "Geometry.h"
#include "Materials.h"
#include "Sampling.h"
#include <vector>
#include <algorithm>


#pragma warning( disable : 4244)

class SceneBounds
{
public:
	Vec3 sceneCentre;
	float sceneRadius;
};

class Light
{
public:
	virtual Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& emittedColour, float& pdf) = 0;
	virtual Colour evaluate(const Vec3& wi) = 0;
	virtual float PDF(const ShadingData& shadingData, const Vec3& wi) = 0;
	virtual bool isArea() = 0;
	virtual Vec3 normal(const ShadingData& shadingData, const Vec3& wi) = 0;
	virtual float totalIntegratedPower() = 0;
	virtual Vec3 samplePositionFromLight(Sampler* sampler, float& pdf) = 0;
	virtual Vec3 sampleDirectionFromLight(Sampler* sampler, float& pdf) = 0;
};

class AreaLight : public Light
{
public:
	Triangle* triangle = NULL;
	Colour emission;
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& emittedColour, float& pdf)
	{
		emittedColour = emission;
		return triangle->sample(sampler, pdf);
	}
	Colour evaluate(const Vec3& wi)
	{
		if (Dot(wi, triangle->gNormal()) < 0)
		{
			return emission;
		}
		return Colour(0.0f, 0.0f, 0.0f);
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		return 1.0f / triangle->area;
	}
	bool isArea()
	{
		return true;
	}
	Vec3 normal(const ShadingData& shadingData, const Vec3& wi)
	{
		return triangle->gNormal();
	}
	float totalIntegratedPower()
	{
		return (triangle->area * emission.Lum());
	}
	Vec3 samplePositionFromLight(Sampler* sampler, float& pdf)
	{
		return triangle->sample(sampler, pdf);
	}
	Vec3 sampleDirectionFromLight(Sampler* sampler, float& pdf)
	{
		// Cosine-weighted hemisphere sampling around the light's geometric normal.
		Vec3 localWi = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());

		// For cosine-weighted hemisphere sampling:
		// pdf(wi) = cos(theta) / pi
		pdf = SamplingDistributions::cosineHemispherePDF(localWi);

		Frame frame;
		frame.fromVector(triangle->gNormal());

		Vec3 worldWi = frame.toWorld(localWi);
		worldWi = worldWi.normalize();

		return worldWi;
	}
};

class BackgroundColour : public Light
{
public:
	Colour emission;
	BackgroundColour(Colour _emission)
	{
		emission = _emission;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 wi = SamplingDistributions::uniformSampleSphere(sampler->next(), sampler->next());
		pdf = SamplingDistributions::uniformSpherePDF(wi);
		reflectedColour = emission;
		return wi;
	}
	Colour evaluate(const Vec3& wi)
	{
		return emission;
	}
	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		return SamplingDistributions::uniformSpherePDF(wi);
	}
	bool isArea()
	{
		return false;
	}
	Vec3 normal(const ShadingData& shadingData, const Vec3& wi)
	{
		return -wi;
	}
	float totalIntegratedPower()
	{
		return emission.Lum() * 4.0f * M_PI;
	}
	Vec3 samplePositionFromLight(Sampler* sampler, float& pdf)
	{
		Vec3 p = SamplingDistributions::uniformSampleSphere(sampler->next(), sampler->next());
		p = p * use<SceneBounds>().sceneRadius;
		p = p + use<SceneBounds>().sceneCentre;
		pdf = 4 * M_PI * use<SceneBounds>().sceneRadius * use<SceneBounds>().sceneRadius;
		return p;
	}
	Vec3 sampleDirectionFromLight(Sampler* sampler, float& pdf)
	{
		Vec3 wi = SamplingDistributions::uniformSampleSphere(sampler->next(), sampler->next());
		pdf = SamplingDistributions::uniformSpherePDF(wi);
		return wi;
	}
};

class EnvironmentMap : public Light
{
public:
	Texture* env;

	// 1D cumulative distribution over all environment map pixels.
	// Each pixel is weighted by luminance * sin(theta), which matches
	// the latitude-longitude parameterisation of the sphere.
	std::vector<float> cdf;
	float totalWeight;

	EnvironmentMap(Texture* _env)
	{
		env = _env;
		totalWeight = 0.0f;
		buildDistribution();
	}

	void buildDistribution()
	{
		cdf.clear();
		totalWeight = 0.0f;

		if (env == NULL || env->width <= 0 || env->height <= 0)
		{
			return;
		}

		int pixelCount = env->width * env->height;
		cdf.resize(pixelCount);

		for (int y = 0; y < env->height; y++)
		{
			// Use the centre of the texel row.
			float v = ((float)y + 0.5f) / (float)env->height;
			float theta = v * M_PI;
			float sinTheta = sinf(theta);

			for (int x = 0; x < env->width; x++)
			{
				int index = y * env->width + x;

				float luminance = env->texels[index].Lum();

				// Importance weight for latitude-longitude environment maps.
				// The sin(theta) term accounts for the spherical area covered
				// by each row of pixels.
				float weight = luminance * sinTheta;

				// Avoid negative weights if an invalid HDR contains negative values.
				if (weight < 0.0f)
				{
					weight = 0.0f;
				}

				totalWeight += weight;
				cdf[index] = totalWeight;
			}
		}

		// If the map is completely black, fall back to uniform sampling later.
		if (totalWeight <= 0.0f)
		{
			cdf.clear();
			totalWeight = 0.0f;
		}
	}

	Vec3 directionFromUV(float u, float v) const
	{
		float phi = u * 2.0f * M_PI;
		float theta = v * M_PI;

		float sinTheta = sinf(theta);
		float cosTheta = cosf(theta);

		Vec3 wi;
		wi.x = cosf(phi) * sinTheta;
		wi.y = cosTheta;
		wi.z = sinf(phi) * sinTheta;
		wi.w = 0.0f;

		return wi.normalize();
	}

	void uvFromDirection(const Vec3& wi, float& u, float& v) const
	{
		Vec3 dir = wi.normalize();

		u = atan2f(dir.z, dir.x);
		u = (u < 0.0f) ? u + (2.0f * M_PI) : u;
		u = u / (2.0f * M_PI);

		float y = std::max(-1.0f, std::min(1.0f, dir.y));
		v = acosf(y) / M_PI;
	}

	Vec3 sampleEnvironmentDirection(Sampler* sampler, float& pdf)
	{
		// Fallback for black or invalid environment maps.
		if (totalWeight <= 0.0f || cdf.empty())
		{
			Vec3 wi = SamplingDistributions::uniformSampleSphere(sampler->next(), sampler->next());
			pdf = SamplingDistributions::uniformSpherePDF(wi);
			return wi;
		}

		float r = sampler->next() * totalWeight;

		std::vector<float>::iterator it = std::lower_bound(cdf.begin(), cdf.end(), r);
		int index = (int)(it - cdf.begin());

		if (index < 0)
		{
			index = 0;
		}
		if (index >= env->width * env->height)
		{
			index = env->width * env->height - 1;
		}

		int x = index % env->width;
		int y = index / env->width;

		// Jitter inside the selected texel to avoid visible banding.
		float u = ((float)x + sampler->next()) / (float)env->width;
		float v = ((float)y + sampler->next()) / (float)env->height;

		Vec3 wi = directionFromUV(u, v);

		pdf = PDFForUV(u, v);

		return wi;
	}

	float PDFForUV(float u, float v) const
	{
		if (totalWeight <= 0.0f || cdf.empty())
		{
			return SamplingDistributions::uniformSpherePDF(Vec3(0.0f, 1.0f, 0.0f));
		}

		// Clamp v away from the poles to avoid division by zero.
		float clampedV = std::max(0.0f, std::min(0.999999f, v));
		float clampedU = u - floorf(u);

		int x = (int)floorf(clampedU * (float)env->width);
		int y = (int)floorf(clampedV * (float)env->height);

		if (x < 0)
		{
			x = 0;
		}
		if (x >= env->width)
		{
			x = env->width - 1;
		}
		if (y < 0)
		{
			y = 0;
		}
		if (y >= env->height)
		{
			y = env->height - 1;
		}

		int index = y * env->width + x;

		float previous = 0.0f;
		if (index > 0)
		{
			previous = cdf[index - 1];
		}

		float pixelWeight = cdf[index] - previous;

		if (pixelWeight <= 0.0f)
		{
			return 0.0f;
		}

		float pPixel = pixelWeight / totalWeight;

		// Latitude-longitude map:
		// phi   in [0, 2pi]
		// theta in [0, pi]
		//
		// One texel covers approximately:
		// dphi   = 2pi / width
		// dtheta = pi / height
		//
		// Solid angle:
		// domega = sin(theta) * dtheta * dphi
		float theta = (((float)y + 0.5f) / (float)env->height) * M_PI;
		float sinTheta = sinf(theta);

		if (sinTheta <= 0.0f)
		{
			return 0.0f;
		}

		float dPhi = 2.0f * M_PI / (float)env->width;
		float dTheta = M_PI / (float)env->height;
		float solidAngle = sinTheta * dTheta * dPhi;

		return pPixel / solidAngle;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 wi = sampleEnvironmentDirection(sampler, pdf);
		reflectedColour = evaluate(wi);
		return wi;
	}

	Colour evaluate(const Vec3& wi)
	{
		float u, v;
		uvFromDirection(wi, u, v);
		return env->sample(u, v);
	}

	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		float u, v;
		uvFromDirection(wi, u, v);
		return PDFForUV(u, v);
	}

	bool isArea()
	{
		return false;
	}

	Vec3 normal(const ShadingData& shadingData, const Vec3& wi)
	{
		return -wi;
	}

	float totalIntegratedPower()
	{
		float total = 0.0f;

		for (int y = 0; y < env->height; y++)
		{
			float v = ((float)y + 0.5f) / (float)env->height;
			float theta = v * M_PI;
			float sinTheta = sinf(theta);

			for (int x = 0; x < env->width; x++)
			{
				total += env->texels[(y * env->width) + x].Lum() * sinTheta;
			}
		}

		total = total / (float)(env->width * env->height);

		return total * 4.0f * M_PI;
	}

	Vec3 samplePositionFromLight(Sampler* sampler, float& pdf)
	{
		// Samples a point on the bounding sphere of the scene.
		Vec3 p = SamplingDistributions::uniformSampleSphere(sampler->next(), sampler->next());
		p = p * use<SceneBounds>().sceneRadius;
		p = p + use<SceneBounds>().sceneCentre;

		pdf = 1.0f / (4.0f * M_PI * SQ(use<SceneBounds>().sceneRadius));

		return p;
	}

	Vec3 sampleDirectionFromLight(Sampler* sampler, float& pdf)
	{
		// Used by light tracing style algorithms.
		// We reuse the same luminance-weighted environment map direction sampler.
		return sampleEnvironmentDirection(sampler, pdf);
	}
};