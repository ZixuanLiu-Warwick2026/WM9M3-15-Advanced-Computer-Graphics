#pragma once

#include "Core.h"
#include "Imaging.h"
#include "Sampling.h"
#include <cmath>
#include <algorithm>

#pragma warning( disable : 4244)
#pragma warning( disable : 4305) // Double to float

class BSDF;

class ShadingData
{
public:
	Vec3 x;
	Vec3 wo;
	Vec3 sNormal;
	Vec3 gNormal;
	float tu;
	float tv;
	Frame frame;
	BSDF* bsdf;
	float t;
	ShadingData() {}
	ShadingData(Vec3 _x, Vec3 n)
	{
		x = _x;
		gNormal = n;
		sNormal = n;
		bsdf = NULL;
	}
};

class ShadingHelper
{
public:
	static float fresnelDielectric(float cosThetaI, float etaI, float etaT)
	{
		cosThetaI = fabsf(cosThetaI);

		if (cosThetaI < 0.0f)
		{
			cosThetaI = 0.0f;
		}

		if (cosThetaI > 1.0f)
		{
			cosThetaI = 1.0f;
		}

		float sinThetaI = sqrtf(fmaxf(0.0f, 1.0f - cosThetaI * cosThetaI));
		float sinThetaT = etaI / etaT * sinThetaI;

		// Total internal reflection.
		if (sinThetaT >= 1.0f)
		{
			return 1.0f;
		}

		float cosThetaT = sqrtf(fmaxf(0.0f, 1.0f - sinThetaT * sinThetaT));

		float rParallel = ((etaT * cosThetaI) - (etaI * cosThetaT)) /
			((etaT * cosThetaI) + (etaI * cosThetaT));

		float rPerpendicular = ((etaI * cosThetaI) - (etaT * cosThetaT)) /
			((etaI * cosThetaI) + (etaT * cosThetaT));

		return 0.5f * ((rParallel * rParallel) + (rPerpendicular * rPerpendicular));
	}

	static Colour fresnelConductor(float cosTheta, Colour eta, Colour k)
	{
		cosTheta = fabsf(cosTheta);

		if (cosTheta < 0.0f)
		{
			cosTheta = 0.0f;
		}

		if (cosTheta > 1.0f)
		{
			cosTheta = 1.0f;
		}

		float cosTheta2 = cosTheta * cosTheta;
		float sinTheta2 = 1.0f - cosTheta2;

		Colour eta2 = eta * eta;
		Colour k2 = k * k;

		Colour t0 = eta2 - k2 - Colour(sinTheta2, sinTheta2, sinTheta2);

		Colour a2plusb2;
		a2plusb2.r = sqrtf((t0.r * t0.r) + (4.0f * eta2.r * k2.r));
		a2plusb2.g = sqrtf((t0.g * t0.g) + (4.0f * eta2.g * k2.g));
		a2plusb2.b = sqrtf((t0.b * t0.b) + (4.0f * eta2.b * k2.b));

		Colour t1 = a2plusb2 + Colour(cosTheta2, cosTheta2, cosTheta2);

		Colour a;
		a.r = sqrtf(0.5f * (a2plusb2.r + t0.r));
		a.g = sqrtf(0.5f * (a2plusb2.g + t0.g));
		a.b = sqrtf(0.5f * (a2plusb2.b + t0.b));

		Colour t2 = a * (2.0f * cosTheta);

		Colour Rs = (t1 - t2) / (t1 + t2);

		Colour t3 = a2plusb2 * Colour(cosTheta2, cosTheta2, cosTheta2) + Colour(sinTheta2 * sinTheta2, sinTheta2 * sinTheta2, sinTheta2 * sinTheta2);
		Colour t4 = t2 * sinTheta2;

		Colour Rp = Rs * ((t3 - t4) / (t3 + t4));

		return (Rs + Rp) * 0.5f;
	}

	static float lambdaGGX(Vec3 wi, float alpha)
	{
		float cosTheta = fabsf(wi.z);

		if (cosTheta <= 0.0f)
		{
			return 0.0f;
		}

		float sinTheta2 = 1.0f - (cosTheta * cosTheta);

		if (sinTheta2 <= 0.0f)
		{
			return 0.0f;
		}

		float tanTheta2 = sinTheta2 / (cosTheta * cosTheta);
		float alpha2TanTheta2 = (alpha * alpha) * tanTheta2;

		return (-1.0f + sqrtf(1.0f + alpha2TanTheta2)) * 0.5f;
	}

	static float Gggx(Vec3 wi, Vec3 wo, float alpha)
	{
		return 1.0f / (1.0f + lambdaGGX(wi, alpha) + lambdaGGX(wo, alpha));
	}

	static float Dggx(Vec3 h, float alpha)
	{
		if (h.z <= 0.0f)
		{
			return 0.0f;
		}

		float alpha2 = alpha * alpha;
		float cosTheta = h.z;
		float cosTheta2 = cosTheta * cosTheta;

		float denominator = cosTheta2 * (alpha2 - 1.0f) + 1.0f;

		return alpha2 / (M_PI * denominator * denominator);
	}
};

class BSDF
{
public:
	Colour emission;
	virtual Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf) = 0;
	virtual Colour evaluate(const ShadingData& shadingData, const Vec3& wi) = 0;
	virtual float PDF(const ShadingData& shadingData, const Vec3& wi) = 0;
	virtual bool isPureSpecular() = 0;
	virtual bool isTwoSided() = 0;
	bool isLight()
	{
		return emission.Lum() > 0 ? true : false;
	}
	void addLight(Colour _emission)
	{
		emission = _emission;
	}
	Colour emit(const ShadingData& shadingData, const Vec3& wi)
	{
		return emission;
	}
	virtual float mask(const ShadingData& shadingData) = 0;
};


class DiffuseBSDF : public BSDF
{
public:
	Texture* albedo;
	DiffuseBSDF() = default;
	DiffuseBSDF(Texture* _albedo)
	{
		albedo = _albedo;
	}
	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Cosine-weighted hemisphere sampling in local z-up coordinates.
		// This is a better match for Lambertian diffuse because the cos(theta)
		// term is already built into the sampling distribution.
		Vec3 wiLocal = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());

		pdf = SamplingDistributions::cosineHemispherePDF(wiLocal);
		reflectedColour = evaluate(shadingData, shadingData.frame.toWorld(wiLocal));

		return shadingData.frame.toWorld(wiLocal);
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		Vec3 wiLocal = shadingData.frame.toLocal(wi);
		if (wiLocal.z <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		return albedo->sample(shadingData.tu, shadingData.tv) / M_PI;
	}

	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		Vec3 wiLocal = shadingData.frame.toLocal(wi);
		return SamplingDistributions::cosineHemispherePDF(wiLocal);
	}
	bool isPureSpecular()
	{
		return false;
	}
	bool isTwoSided()
	{
		return true;
	}
	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class MirrorBSDF : public BSDF
{
public:
	Texture* albedo;

	MirrorBSDF() = default;

	MirrorBSDF(Texture* _albedo)
	{
		albedo = _albedo;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Perfect mirror reflection.
		//
		// shadingData.wo points away from the surface, towards the previous ray origin.
		// The sampled wi should point away from the surface, towards the next bounce.
		Vec3 woLocal = shadingData.frame.toLocal(shadingData.wo);

		// Reflect around local z-up normal.
		Vec3 wiLocal = Vec3(-woLocal.x, -woLocal.y, woLocal.z);

		// Transform reflected direction back to world space.
		Vec3 wi = shadingData.frame.toWorld(wiLocal).normalize();

		// Delta distribution: the chosen mirror direction has probability 1
		// inside this discrete sampling decision.
		pdf = 1.0f;

		float cosTheta = fabsf(wiLocal.z);

		if (cosTheta <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return wi;
		}

		// Important:
		// Renderer updates throughput using:
		//
		// throughput *= reflectedColour * cosTheta / pdf;
		//
		// For a perfect mirror, the desired throughput multiplier is just albedo.
		// Therefore reflectedColour must be albedo / cosTheta.
		reflectedColour = albedo->sample(shadingData.tu, shadingData.tv) / cosTheta;

		return wi;
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// A perfect mirror is a delta BSDF.
		// It has no finite value for arbitrary directions in solid angle measure.
		// It should only contribute through sample().
		return Colour(0.0f, 0.0f, 0.0f);
	}

	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Same reason as evaluate():
		// the probability density of a delta event is not represented as a normal PDF.
		// For arbitrary queried directions, return 0.
		return 0.0f;
	}

	bool isPureSpecular()
	{
		return true;
	}

	bool isTwoSided()
	{
		return true;
	}

	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class ConductorBSDF : public BSDF
{
public:
	Texture* albedo;
	Colour eta;
	Colour k;
	float alpha;
	bool delta;

	ConductorBSDF() = default;

	ConductorBSDF(Texture* _albedo, Colour _eta, Colour _k, float roughness)
	{
		albedo = _albedo;
		eta = _eta;
		k = _k;

		// If the surface is almost perfectly smooth, treat it as a delta mirror.
		// This avoids numerical problems and excessive noise from an ultra-sharp GGX lobe.
		const float roughnessEpsilon = 0.001f;
		delta = roughness < roughnessEpsilon;

		// Keep the course-provided roughness mapping for non-delta GGX.
		alpha = 1.62142f * sqrtf(roughness);

		if (alpha < 0.001f)
		{
			alpha = 0.001f;
		}
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wo.z <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return Vec3(0.0f, 0.0f, 0.0f);
		}

		// ------------------------------------------------------------
		// Low-roughness special case:
		// perfect mirror reflection with conductor Fresnel.
		// ------------------------------------------------------------
		if (delta)
		{
			Vec3 wi = Vec3(-wo.x, -wo.y, wo.z).normalize();

			float cosTheta = fabsf(wi.z);

			if (cosTheta <= 0.0f)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return shadingData.frame.toWorld(wi);
			}

			Colour baseColour = albedo->sample(shadingData.tu, shadingData.tv);

			// For a perfect conductor mirror, Fresnel depends on the angle to the normal.
			Colour F = ShadingHelper::fresnelConductor(fabsf(wo.z), eta, k);

			// Renderer later multiplies by cosTheta / pdf.
			// For a delta mirror, pdf = 1, so divide here by cosTheta
			// to make the final throughput become baseColour * F.
			reflectedColour = baseColour * F / cosTheta;
			pdf = 1.0f;

			return shadingData.frame.toWorld(wi).normalize();
		}

		// ------------------------------------------------------------
		// Rough conductor:
		// sample GGX half-vector, then reflect wo around h.
		// ------------------------------------------------------------
		float r1 = sampler->next();
		float r2 = sampler->next();

		float alpha2 = alpha * alpha;

		float phi = 2.0f * M_PI * r1;
		float cosTheta = sqrtf((1.0f - r2) / (1.0f + ((alpha2 - 1.0f) * r2)));
		float sinTheta = sqrtf(fmaxf(0.0f, 1.0f - cosTheta * cosTheta));

		Vec3 h;
		h.x = sinTheta * cosf(phi);
		h.y = sinTheta * sinf(phi);
		h.z = cosTheta;

		if (Dot(wo, h) <= 0.0f)
		{
			h = h * -1.0f;
		}

		// Reflect wo around microfacet normal h.
		Vec3 wi = (h * (2.0f * Dot(wo, h)) - wo).normalize();

		if (wi.z <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return shadingData.frame.toWorld(wi);
		}

		Vec3 wiWorld = shadingData.frame.toWorld(wi).normalize();

		pdf = PDF(shadingData, wiWorld);
		reflectedColour = evaluate(shadingData, wiWorld);

		if (pdf <= 0.0f || reflectedColour.Lum() <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
		}

		return wiWorld;
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		// Delta materials cannot be evaluated as a regular continuous BSDF.
		// Their contribution is handled entirely in sample().
		if (delta)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z <= 0.0f || wo.z <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		Vec3 h = (wi + wo).normalize();

		if (h.z <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float wiDotH = Dot(wi, h);

		if (wiDotH <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float D = ShadingHelper::Dggx(h, alpha);
		float G = ShadingHelper::Gggx(wi, wo, alpha);
		Colour F = ShadingHelper::fresnelConductor(wiDotH, eta, k);

		Colour baseColour = albedo->sample(shadingData.tu, shadingData.tv);

		float denominator = 4.0f * fabsf(wi.z) * fabsf(wo.z);

		if (denominator <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		return baseColour * F * (D * G / denominator);
	}

	float PDF(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		// Delta materials do not have a regular solid-angle PDF.
		// sample() manually sets pdf = 1 for the chosen delta direction.
		if (delta)
		{
			return 0.0f;
		}

		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z <= 0.0f || wo.z <= 0.0f)
		{
			return 0.0f;
		}

		Vec3 h = (wi + wo).normalize();

		if (h.z <= 0.0f)
		{
			return 0.0f;
		}

		float woDotH = Dot(wo, h);

		if (woDotH <= 0.0f)
		{
			return 0.0f;
		}

		// We sample the GGX half-vector h:
		//
		// p(h) = D(h) * cos(theta_h)
		//
		// Then convert from half-vector PDF to reflected direction PDF:
		//
		// p(wi) = p(h) / (4 * dot(wo, h))
		float pdfH = ShadingHelper::Dggx(h, alpha) * fabsf(h.z);
		float pdfWi = pdfH / (4.0f * fabsf(woDotH));

		return pdfWi;
	}

	bool isPureSpecular()
	{
		return delta;
	}

	bool isTwoSided()
	{
		return true;
	}

	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
}; 

class GlassBSDF : public BSDF
{
public:
	Texture* albedo;
	float intIOR;
	float extIOR;

	GlassBSDF() = default;

	GlassBSDF(Texture* _albedo, float _intIOR, float _extIOR)
	{
		albedo = _albedo;
		intIOR = _intIOR;
		extIOR = _extIOR;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wo.z == 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return Vec3(0.0f, 0.0f, 0.0f);
		}

		// Determine whether the ray is entering or leaving the glass.
		bool entering = wo.z > 0.0f;

		float etaI = entering ? extIOR : intIOR;
		float etaT = entering ? intIOR : extIOR;
		float eta = etaI / etaT;

		float cosThetaI = fabsf(wo.z);
		float sinThetaI2 = fmaxf(0.0f, 1.0f - cosThetaI * cosThetaI);
		float sinThetaT2 = eta * eta * sinThetaI2;

		float fresnel = ShadingHelper::fresnelDielectric(cosThetaI, etaI, etaT);

		Vec3 wiLocal;
		bool sampledReflection = false;
		bool sampledTransmission = false;

		// Total internal reflection.
		if (sinThetaT2 >= 1.0f)
		{
			wiLocal = Vec3(-wo.x, -wo.y, wo.z);
			pdf = 1.0f;
			sampledReflection = true;
		}
		else
		{
			// Choose reflection or transmission using Fresnel probability.
			if (sampler->next() < fresnel)
			{
				// Perfect specular reflection.
				wiLocal = Vec3(-wo.x, -wo.y, wo.z);
				pdf = fresnel;
				sampledReflection = true;
			}
			else
			{
				// Perfect specular refraction.
				float cosThetaT = sqrtf(fmaxf(0.0f, 1.0f - sinThetaT2));

				wiLocal.x = -eta * wo.x;
				wiLocal.y = -eta * wo.y;
				wiLocal.z = entering ? -cosThetaT : cosThetaT;

				pdf = 1.0f - fresnel;
				sampledTransmission = true;
			}
		}

		float cosTheta = fabsf(wiLocal.z);

		if (cosTheta <= 0.0f || pdf <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return shadingData.frame.toWorld(wiLocal);
		}

		Colour baseColour = albedo->sample(shadingData.tu, shadingData.tv);
		//Colour baseColour = Colour(1.0f, 1.0f, 1.0f);

		// pathTrace() updates throughput using:
		//
		// throughput *= reflectedColour * cosTheta / pdf;
		//
		// For delta reflection:
		// reflectedColour = albedo * pdf / cosTheta
		//
		// For delta transmission, include the eta^2 factor from the lecture:
		// etaScale = etaT^2 / etaI^2
		if (sampledReflection)
		{
			reflectedColour = baseColour * (pdf / cosTheta);
		}
		else if (sampledTransmission)
		{
			float etaScale = (etaT * etaT) / (etaI * etaI);
			reflectedColour = baseColour * etaScale * (pdf / cosTheta);
		}
		else
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
		}

		return shadingData.frame.toWorld(wiLocal).normalize();
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wi)
	{
		// Perfect glass is a delta BSDF.
		// It has no finite value for arbitrary directions.
		// It contributes only through sample().
		return Colour(0.0f, 0.0f, 0.0f);
	}

	float PDF(const ShadingData& shadingData, const Vec3& wi)
	{
		// Delta BSDF.
		// For arbitrary queried directions, return 0.
		// The actual discrete event probability is returned by sample().
		return 0.0f;
	}

	bool isPureSpecular()
	{
		return true;
	}

	bool isTwoSided()
	{
		return false;
	}

	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class DielectricBSDF : public BSDF
{
public:
	Texture* albedo;
	float intIOR;
	float extIOR;
	float alpha;

	DielectricBSDF() = default;

	DielectricBSDF(Texture* _albedo, float _intIOR, float _extIOR, float roughness)
	{
		albedo = _albedo;
		intIOR = _intIOR;
		extIOR = _extIOR;

		// Keep the same roughness mapping as the provided framework.
		alpha = 1.62142f * sqrtf(roughness);

		if (alpha < 0.001f)
		{
			alpha = 0.001f;
		}
	}

	Vec3 halfVectorForD(Vec3 h)
	{
		// ShadingHelper::Dggx() expects the microfacet normal to be in the
		// upper hemisphere, because it returns 0 when h.z <= 0.
		//
		// For transmission, h may naturally end up below the surface when the
		// path is inside the dielectric. For the GGX distribution value only,
		// use the equivalent upper-hemisphere normal.
		if (h.z < 0.0f)
		{
			h = h * -1.0f;
		}

		return h;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wo.z == 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return Vec3(0.0f, 0.0f, 0.0f);
		}

		// Sample GGX microfacet normal h.
		float r1 = sampler->next();
		float r2 = sampler->next();

		float alpha2 = alpha * alpha;

		float phi = 2.0f * M_PI * r1;
		float cosTheta = sqrtf((1.0f - r2) / (1.0f + ((alpha2 - 1.0f) * r2)));
		float sinTheta = sqrtf(fmaxf(0.0f, 1.0f - cosTheta * cosTheta));

		Vec3 h;
		h.x = sinTheta * cosf(phi);
		h.y = sinTheta * sinf(phi);
		h.z = cosTheta;

		// Make the sampled microfacet normal lie on the same side as wo.
		if (wo.z < 0.0f)
		{
			h = h * -1.0f;
		}

		float woDotH = Dot(wo, h);

		if (woDotH <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return Vec3(0.0f, 0.0f, 0.0f);
		}

		bool entering = wo.z > 0.0f;

		float etaI = entering ? extIOR : intIOR;
		float etaT = entering ? intIOR : extIOR;
		float eta = etaI / etaT;

		float F = ShadingHelper::fresnelDielectric(woDotH, etaI, etaT);

		Vec3 wi;

		// Choose reflection or transmission using Fresnel.
		if (sampler->next() < F)
		{
			// Rough specular reflection around h.
			wi = (h * (2.0f * woDotH) - wo).normalize();
		}
		else
		{
			// Rough specular refraction through h using Snell's law.
			float sinThetaI2 = fmaxf(0.0f, 1.0f - woDotH * woDotH);
			float sinThetaT2 = eta * eta * sinThetaI2;

			// Total internal reflection.
			if (sinThetaT2 >= 1.0f)
			{
				wi = (h * (2.0f * woDotH) - wo).normalize();
			}
			else
			{
				float cosThetaT = sqrtf(fmaxf(0.0f, 1.0f - sinThetaT2));

				// Refracted direction through the microfacet.
				wi = ((wo * -eta) + (h * ((eta * woDotH) - cosThetaT))).normalize();
			}
		}

		Vec3 wiWorld = shadingData.frame.toWorld(wi).normalize();

		pdf = PDF(shadingData, wiWorld);
		reflectedColour = evaluate(shadingData, wiWorld);

		if (pdf <= 0.0f || reflectedColour.Lum() <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
		}

		return wiWorld;
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z == 0.0f || wo.z == 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		Colour baseColour = albedo->sample(shadingData.tu, shadingData.tv);

		bool reflection = (wi.z * wo.z) > 0.0f;

		bool entering = wo.z > 0.0f;

		float etaI = entering ? extIOR : intIOR;
		float etaT = entering ? intIOR : extIOR;
		float eta = etaI / etaT;

		if (reflection)
		{
			// Reflection half-vector.
			Vec3 h = (wi + wo).normalize();

			if (h.z * wo.z < 0.0f)
			{
				h = h * -1.0f;
			}

			float woDotH = Dot(wo, h);
			float wiDotH = Dot(wi, h);

			if (woDotH <= 0.0f || wiDotH <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			Vec3 hD = halfVectorForD(h);

			float D = ShadingHelper::Dggx(hD, alpha);
			float G = ShadingHelper::Gggx(wi, wo, alpha);
			float F = ShadingHelper::fresnelDielectric(woDotH, etaI, etaT);

			float denominator = 4.0f * fabsf(wi.z) * fabsf(wo.z);

			if (denominator <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			return baseColour * (F * D * G / denominator);
		}
		else
		{
			// Transmission half-vector.
			//
			// For rough refraction:
			// h = normalize(wo + eta * wi)
			Vec3 h = (wo + (wi * eta)).normalize();

			if (h.z * wo.z < 0.0f)
			{
				h = h * -1.0f;
			}

			float woDotH = Dot(wo, h);
			float wiDotH = Dot(wi, h);

			if (woDotH <= 0.0f || wiDotH >= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			Vec3 hD = halfVectorForD(h);

			float D = ShadingHelper::Dggx(hD, alpha);
			float G = ShadingHelper::Gggx(wi, wo, alpha);
			float F = ShadingHelper::fresnelDielectric(woDotH, etaI, etaT);

			float denominator = woDotH + (eta * wiDotH);

			if (denominator == 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			float cosWi = fabsf(wi.z);
			float cosWo = fabsf(wo.z);

			if (cosWi <= 0.0f || cosWo <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			float numerator = fabsf(woDotH) * fabsf(wiDotH) * eta * eta;
			float factor = numerator / (cosWi * cosWo * denominator * denominator);

			return baseColour * ((1.0f - F) * D * G * factor);
		}
	}

	float PDF(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z == 0.0f || wo.z == 0.0f)
		{
			return 0.0f;
		}

		bool reflection = (wi.z * wo.z) > 0.0f;

		bool entering = wo.z > 0.0f;

		float etaI = entering ? extIOR : intIOR;
		float etaT = entering ? intIOR : extIOR;
		float eta = etaI / etaT;

		if (reflection)
		{
			Vec3 h = (wi + wo).normalize();

			if (h.z * wo.z < 0.0f)
			{
				h = h * -1.0f;
			}

			float woDotH = Dot(wo, h);

			if (woDotH <= 0.0f)
			{
				return 0.0f;
			}

			Vec3 hD = halfVectorForD(h);

			float F = ShadingHelper::fresnelDielectric(woDotH, etaI, etaT);

			// p(h) = D(h) * abs(cos(theta_h))
			// p(wi) = p(h) / (4 * dot(wo, h))
			float pdfH = ShadingHelper::Dggx(hD, alpha) * fabsf(hD.z);
			float pdfWi = pdfH / (4.0f * fabsf(woDotH));

			return F * pdfWi;
		}
		else
		{
			Vec3 h = (wo + (wi * eta)).normalize();

			if (h.z * wo.z < 0.0f)
			{
				h = h * -1.0f;
			}

			float woDotH = Dot(wo, h);
			float wiDotH = Dot(wi, h);

			if (woDotH <= 0.0f || wiDotH >= 0.0f)
			{
				return 0.0f;
			}

			Vec3 hD = halfVectorForD(h);

			float F = ShadingHelper::fresnelDielectric(woDotH, etaI, etaT);

			float denominator = woDotH + (eta * wiDotH);

			if (denominator == 0.0f)
			{
				return 0.0f;
			}

			float pdfH = ShadingHelper::Dggx(hD, alpha) * fabsf(hD.z);

			// Jacobian from half-vector domain to refracted direction domain.
			float dwhdwi = fabsf((eta * eta * wiDotH) / (denominator * denominator));

			return (1.0f - F) * pdfH * dwhdwi;
		}
	}

	bool isPureSpecular()
	{
		// This is rough dielectric, not perfect delta glass.
		return false;
	}

	bool isTwoSided()
	{
		return false;
	}

	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class OrenNayarBSDF : public BSDF
{
public:
	Texture* albedo;
	float sigma;

	OrenNayarBSDF() = default;

	OrenNayarBSDF(Texture* _albedo, float _sigma)
	{
		albedo = _albedo;
		sigma = _sigma;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		// Oren-Nayar is still a diffuse-like BRDF, so cosine-weighted
		// hemisphere sampling is a good importance sampling choice.
		Vec3 wiLocal = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());

		pdf = SamplingDistributions::cosineHemispherePDF(wiLocal);

		Vec3 wiWorld = shadingData.frame.toWorld(wiLocal).normalize();

		reflectedColour = evaluate(shadingData, wiWorld);

		return wiWorld;
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z <= 0.0f || wo.z <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// sigma is commonly given in radians for Oren-Nayar.
		// If your scene files use degrees, convert it in the constructor instead.
		float sigma2 = sigma * sigma;

		float A = 1.0f - (sigma2 / (2.0f * (sigma2 + 0.33f)));
		float B = 0.45f * sigma2 / (sigma2 + 0.09f);

		float sinThetaI = sqrtf(fmaxf(0.0f, 1.0f - wi.z * wi.z));
		float sinThetaO = sqrtf(fmaxf(0.0f, 1.0f - wo.z * wo.z));

		float maxCos = 0.0f;

		if (sinThetaI > 1e-4f && sinThetaO > 1e-4f)
		{
			float sinPhiI = wi.y / sinThetaI;
			float cosPhiI = wi.x / sinThetaI;

			float sinPhiO = wo.y / sinThetaO;
			float cosPhiO = wo.x / sinThetaO;

			float cosPhiDiff = cosPhiI * cosPhiO + sinPhiI * sinPhiO;

			maxCos = fmaxf(0.0f, cosPhiDiff);
		}

		float sinAlpha;
		float tanBeta;

		if (fabsf(wi.z) > fabsf(wo.z))
		{
			// theta_i < theta_o
			sinAlpha = sinThetaO;
			tanBeta = sinThetaI / fabsf(wi.z);
		}
		else
		{
			// theta_i >= theta_o
			sinAlpha = sinThetaI;
			tanBeta = sinThetaO / fabsf(wo.z);
		}

		float orenNayar = A + (B * maxCos * sinAlpha * tanBeta);

		return albedo->sample(shadingData.tu, shadingData.tv) * (orenNayar / M_PI);
	}

	float PDF(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 wi = shadingData.frame.toLocal(wiWorld);

		if (wi.z <= 0.0f)
		{
			return 0.0f;
		}

		return SamplingDistributions::cosineHemispherePDF(wi);
	}

	bool isPureSpecular()
	{
		return false;
	}

	bool isTwoSided()
	{
		return true;
	}

	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class PlasticBSDF : public BSDF
{
public:
	Texture* albedo;
	float intIOR;
	float extIOR;
	float alpha;

	PlasticBSDF() = default;

	PlasticBSDF(Texture* _albedo, float _intIOR, float _extIOR, float roughness)
	{
		albedo = _albedo;
		intIOR = _intIOR;
		extIOR = _extIOR;

		// Keep the same roughness-to-alpha mapping used elsewhere in the file.
		alpha = 1.62142f * sqrtf(roughness);

		if (alpha < 0.001f)
		{
			alpha = 0.001f;
		}
	}

	float alphaToPhongExponent()
	{
		// Small alpha gives a large exponent, which means a sharper highlight.
		return (2.0f / SQ(std::max(alpha, 0.001f))) - 2.0f;
	}

	float normalIncidenceFresnel()
	{
		float f0 = (intIOR - extIOR) / (intIOR + extIOR);
		return f0 * f0;
	}

	float phongPDF(const Vec3& wo, const Vec3& wi)
	{
		if (wo.z <= 0.0f || wi.z <= 0.0f)
		{
			return 0.0f;
		}

		Vec3 reflectionDirection = Vec3(-wo.x, -wo.y, wo.z).normalize();

		float cosAlpha = Dot(wi, reflectionDirection);

		if (cosAlpha <= 0.0f)
		{
			return 0.0f;
		}

		float exponent = alphaToPhongExponent();

		// Normalized Phong lobe PDF:
		// p(wi) = ((n + 1) / 2pi) * cosAlpha^n
		return ((exponent + 1.0f) / (2.0f * M_PI)) * powf(cosAlpha, exponent);
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wo.z <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return Vec3(0.0f, 0.0f, 0.0f);
		}

		// Plastic = diffuse body reflection + glossy Phong surface reflection.
		// We sample both lobes using a simple 50/50 mixture.
		const float specularProbability = 0.5f;

		Vec3 wiLocal;

		if (sampler->next() < specularProbability)
		{
			// -------------------------------
			// Sample Phong glossy lobe
			// -------------------------------
			float exponent = alphaToPhongExponent();

			float r1 = sampler->next();
			float r2 = sampler->next();

			float phi = 2.0f * M_PI * r1;

			// Invert the CDF of the Phong lobe:
			// p(theta) proportional to cos(theta)^n sin(theta)
			float cosTheta = powf(r2, 1.0f / (exponent + 1.0f));
			float sinTheta = sqrtf(std::max(0.0f, 1.0f - cosTheta * cosTheta));

			// This sample is around the local +Z axis.
			Vec3 phongSample;
			phongSample.x = sinTheta * cosf(phi);
			phongSample.y = sinTheta * sinf(phi);
			phongSample.z = cosTheta;

			// Perfect mirror reflection direction in the current shading-local frame.
			Vec3 reflectionDirection = Vec3(-wo.x, -wo.y, wo.z).normalize();

			// Your Frame class has no constructor, so create it first and then initialize it.
			// This makes reflectionDirection become the new local +Z direction.
			Frame reflectionFrame;
			reflectionFrame.fromVector(reflectionDirection);

			// Rotate the z-up Phong sample so the lobe is centred around reflectionDirection.
			// Note: this is still in shading-local coordinates.
			wiLocal = reflectionFrame.toWorld(phongSample).normalize();

			// Sometimes a Phong lobe around a grazing reflection direction can sample below the surface.
			if (wiLocal.z <= 0.0f)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return shadingData.frame.toWorld(wiLocal).normalize();
			}
		}
		else
		{
			// -------------------------------
			// Sample diffuse lobe
			// -------------------------------
			wiLocal = SamplingDistributions::cosineSampleHemisphere(sampler->next(), sampler->next());
		}

		Vec3 wiWorld = shadingData.frame.toWorld(wiLocal).normalize();

		pdf = PDF(shadingData, wiWorld);
		reflectedColour = evaluate(shadingData, wiWorld);

		if (pdf <= 0.0f || reflectedColour.Lum() <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
		}

		return wiWorld;
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z <= 0.0f || wo.z <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		Colour baseColour = albedo->sample(shadingData.tu, shadingData.tv);

		float f0 = normalIncidenceFresnel();

		// -------------------------------
		// Diffuse body component
		// -------------------------------
		// Lambert diffuse:
		// fr = rho / pi
		//
		// The factor (1 - f0) leaves energy for the glossy surface reflection.
		Colour diffuse = baseColour * ((1.0f - f0) / M_PI);

		// -------------------------------
		// Phong glossy component
		// -------------------------------
		Vec3 reflectionDirection = Vec3(-wo.x, -wo.y, wo.z).normalize();

		float cosAlpha = Dot(wi, reflectionDirection);

		Colour glossy = Colour(0.0f, 0.0f, 0.0f);

		if (cosAlpha > 0.0f)
		{
			float exponent = alphaToPhongExponent();

			// Normalized Phong BRDF lobe:
			// fr = ks * ((n + 2) / 2pi) * cosAlpha^n
			float phong = ((exponent + 2.0f) / (2.0f * M_PI)) * powf(cosAlpha, exponent);

			// Plastic specular reflection is usually white/dielectric.
			glossy = Colour(1.0f, 1.0f, 1.0f) * (f0 * phong);
		}

		return diffuse + glossy;
	}

	float PDF(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 wi = shadingData.frame.toLocal(wiWorld);
		Vec3 wo = shadingData.frame.toLocal(shadingData.wo);

		if (wi.z <= 0.0f || wo.z <= 0.0f)
		{
			return 0.0f;
		}

		const float specularProbability = 0.5f;

		// Diffuse PDF:
		// p(wi) = cos(theta) / pi
		float diffusePDF = SamplingDistributions::cosineHemispherePDF(wi);

		// Phong glossy PDF:
		// p(wi) = ((n + 1) / 2pi) * cosAlpha^n
		float glossyPDF = phongPDF(wo, wi);

		// Mixture PDF.
		return ((1.0f - specularProbability) * diffusePDF) + (specularProbability * glossyPDF);
	}

	bool isPureSpecular()
	{
		return false;
	}

	bool isTwoSided()
	{
		return true;
	}

	float mask(const ShadingData& shadingData)
	{
		return albedo->sampleAlpha(shadingData.tu, shadingData.tv);
	}
};

class LayeredBSDF : public BSDF
{
public:
	BSDF* base;
	Colour sigmaa;
	float thickness;
	float intIOR;
	float extIOR;

	LayeredBSDF() = default;

	LayeredBSDF(BSDF* _base, Colour _sigmaa, float _thickness, float _intIOR, float _extIOR)
	{
		base = _base;
		sigmaa = _sigmaa;
		thickness = _thickness;
		intIOR = _intIOR;
		extIOR = _extIOR;
	}

	float clamp01(float v)
	{
		if (v < 0.0f)
		{
			return 0.0f;
		}

		if (v > 1.0f)
		{
			return 1.0f;
		}

		return v;
	}

	bool refractHemisphereDirection(const Vec3& direction, float etaFrom, float etaTo, Vec3& refractedDirection)
	{
		// This helper assumes direction.z > 0.
		//
		// It maps a direction measured above the interface into the other medium,
		// while keeping the direction in the upper hemisphere convention used by BSDFs.
		//
		// Snell:
		// etaFrom * sin(thetaFrom) = etaTo * sin(thetaTo)
		if (direction.z <= 0.0f)
		{
			return false;
		}

		float eta = etaFrom / etaTo;

		float sinThetaFrom2 = fmaxf(0.0f, 1.0f - direction.z * direction.z);
		float sinThetaTo2 = eta * eta * sinThetaFrom2;

		// Total internal reflection.
		if (sinThetaTo2 >= 1.0f)
		{
			return false;
		}

		float cosThetaTo = sqrtf(fmaxf(0.0f, 1.0f - sinThetaTo2));

		refractedDirection.x = eta * direction.x;
		refractedDirection.y = eta * direction.y;
		refractedDirection.z = cosThetaTo;

		refractedDirection = refractedDirection.normalize();

		return true;
	}

	float refractionJacobianInternalToExternal(const Vec3& wiInternal, const Vec3& wiExternal)
	{
		// We sample wiInternal from the base BSDF, then map it to wiExternal.
		//
		// For PDF conversion:
		// p_external(w_ext) = p_internal(w_int) * |d w_int / d w_ext|
		//
		// From Snell's law:
		// |d w_int / d w_ext| =
		// (etaExt / etaInt)^2 * cosThetaExt / cosThetaInt
		float cosInternal = fabsf(wiInternal.z);
		float cosExternal = fabsf(wiExternal.z);

		if (cosInternal <= 0.0f || cosExternal <= 0.0f)
		{
			return 0.0f;
		}

		float eta = extIOR / intIOR;

		return eta * eta * (cosExternal / cosInternal);
	}

	Colour transmittanceThroughLayer(float cosThetaInInternal, float cosThetaOutInternal)
	{
		cosThetaInInternal = fabsf(cosThetaInInternal);
		cosThetaOutInternal = fabsf(cosThetaOutInternal);

		if (cosThetaInInternal <= 0.0f || cosThetaOutInternal <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Light travels through the coating twice:
		// one path down to the base layer, one path back out.
		//
		// Use the internal coating angles here, not the external air angles.
		float distance = thickness * ((1.0f / cosThetaInInternal) + (1.0f / cosThetaOutInternal));

		Colour T;
		T.r = expf(-sigmaa.r * distance);
		T.g = expf(-sigmaa.g * distance);
		T.b = expf(-sigmaa.b * distance);

		return T;
	}

	ShadingData makeBaseShadingData(const ShadingData& shadingData, const Vec3& woInternal)
	{
		ShadingData baseShadingData = shadingData;

		// The base BSDF should see the outgoing direction inside the coating.
		baseShadingData.wo = shadingData.frame.toWorld(woInternal).normalize();

		return baseShadingData;
	}

	Vec3 sample(const ShadingData& shadingData, Sampler* sampler, Colour& reflectedColour, float& pdf)
	{
		Vec3 woExternal = shadingData.frame.toLocal(shadingData.wo);

		if (woExternal.z <= 0.0f)
		{
			reflectedColour = Colour(0.0f, 0.0f, 0.0f);
			pdf = 0.0f;
			return Vec3(0.0f, 0.0f, 0.0f);
		}

		// Fresnel reflection at the external air/coating interface.
		float Fo = ShadingHelper::fresnelDielectric(fabsf(woExternal.z), extIOR, intIOR);
		Fo = clamp01(Fo);

		// First choose whether the path reflects from the top coating,
		// or enters the coating and samples the base material.
		if (sampler->next() < Fo)
		{
			// ------------------------------------------------------------
			// Perfect specular reflection from the top coating.
			// ------------------------------------------------------------
			Vec3 wiExternal = Vec3(-woExternal.x, -woExternal.y, woExternal.z).normalize();
			Vec3 wiWorld = shadingData.frame.toWorld(wiExternal).normalize();

			pdf = Fo;

			float cosTheta = fabsf(wiExternal.z);

			if (cosTheta <= 0.0f || pdf <= 0.0f)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return wiWorld;
			}

			// Delta event.
			//
			// Renderer multiplies by reflectedColour * cosTheta / pdf.
			// Since this branch is selected with probability Fo, this gives
			// a throughput of 1 when selected, whose expectation is Fo.
			reflectedColour = Colour(Fo, Fo, Fo) / cosTheta;

			return wiWorld;
		}
		else
		{
			// ------------------------------------------------------------
			// Refraction into coating, then sample base BSDF internally.
			// ------------------------------------------------------------
			Vec3 woInternal;

			if (refractHemisphereDirection(woExternal, extIOR, intIOR, woInternal) == false)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return Vec3(0.0f, 0.0f, 0.0f);
			}

			ShadingData baseShadingData = makeBaseShadingData(shadingData, woInternal);

			Colour baseReflectedColour;
			float basePDF = 0.0f;

			// This samples a direction inside the coating.
			Vec3 wiInternalWorld = base->sample(baseShadingData, sampler, baseReflectedColour, basePDF);
			Vec3 wiInternal = shadingData.frame.toLocal(wiInternalWorld);

			if (basePDF <= 0.0f || baseReflectedColour.Lum() <= 0.0f || wiInternal.z <= 0.0f)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return wiInternalWorld;
			}

			// Refract the internally sampled base direction back out to air.
			Vec3 wiExternal;

			if (refractHemisphereDirection(wiInternal, intIOR, extIOR, wiExternal) == false)
			{
				// Total internal reflection at the coating/air interface.
				// This simple one-layer model does not resample internal bounces,
				// so reject this sample.
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return shadingData.frame.toWorld(wiInternal).normalize();
			}

			Vec3 wiWorld = shadingData.frame.toWorld(wiExternal).normalize();

			// Fresnel reflection when leaving the coating.
			float Fi = ShadingHelper::fresnelDielectric(fabsf(wiInternal.z), intIOR, extIOR);
			Fi = clamp01(Fi);

			Colour T = transmittanceThroughLayer(woInternal.z, wiInternal.z);

			float jacobian = refractionJacobianInternalToExternal(wiInternal, wiExternal);

			if (jacobian <= 0.0f)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				pdf = 0.0f;
				return wiWorld;
			}

			// Mixture PDF:
			// choose base branch with probability (1 - Fo),
			// sample base in internal solid angle,
			// then convert internal solid angle PDF to external solid angle PDF.
			pdf = (1.0f - Fo) * basePDF * jacobian;

			if (pdf <= 0.0f)
			{
				reflectedColour = Colour(0.0f, 0.0f, 0.0f);
				return wiWorld;
			}

			// External layered BSDF value for the finite base branch.
			//
			// The etaScale term accounts for the change of solid angle through
			// the smooth coating interface. Combined with the PDF Jacobian above,
			// the renderer's throughput update becomes equivalent to sampling the
			// base BSDF inside the coating.
			float etaScale = SQ(extIOR / intIOR);

			reflectedColour = baseReflectedColour * T * ((1.0f - Fo) * (1.0f - Fi) * etaScale);

			return wiWorld;
		}
	}

	Colour evaluate(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 woExternal = shadingData.frame.toLocal(shadingData.wo);
		Vec3 wiExternal = shadingData.frame.toLocal(wiWorld);

		if (woExternal.z <= 0.0f || wiExternal.z <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Refract both directions into the coating before evaluating the base BSDF.
		Vec3 woInternal;
		Vec3 wiInternal;

		if (refractHemisphereDirection(woExternal, extIOR, intIOR, woInternal) == false)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		if (refractHemisphereDirection(wiExternal, extIOR, intIOR, wiInternal) == false)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float Fo = ShadingHelper::fresnelDielectric(fabsf(woExternal.z), extIOR, intIOR);
		float Fi = ShadingHelper::fresnelDielectric(fabsf(wiInternal.z), intIOR, extIOR);

		Fo = clamp01(Fo);
		Fi = clamp01(Fi);

		Colour T = transmittanceThroughLayer(woInternal.z, wiInternal.z);

		ShadingData baseShadingData = makeBaseShadingData(shadingData, woInternal);
		Vec3 wiInternalWorld = shadingData.frame.toWorld(wiInternal).normalize();

		// The perfect top-layer reflection is a delta event, so evaluate()
		// only returns the finite base layer seen through the coating.
		Colour baseValue = base->evaluate(baseShadingData, wiInternalWorld);

		float etaScale = SQ(extIOR / intIOR);

		return baseValue * T * ((1.0f - Fo) * (1.0f - Fi) * etaScale);
	}

	float PDF(const ShadingData& shadingData, const Vec3& wiWorld)
	{
		Vec3 woExternal = shadingData.frame.toLocal(shadingData.wo);
		Vec3 wiExternal = shadingData.frame.toLocal(wiWorld);

		if (woExternal.z <= 0.0f || wiExternal.z <= 0.0f)
		{
			return 0.0f;
		}

		Vec3 woInternal;
		Vec3 wiInternal;

		if (refractHemisphereDirection(woExternal, extIOR, intIOR, woInternal) == false)
		{
			return 0.0f;
		}

		if (refractHemisphereDirection(wiExternal, extIOR, intIOR, wiInternal) == false)
		{
			return 0.0f;
		}

		float Fo = ShadingHelper::fresnelDielectric(fabsf(woExternal.z), extIOR, intIOR);
		Fo = clamp01(Fo);

		ShadingData baseShadingData = makeBaseShadingData(shadingData, woInternal);
		Vec3 wiInternalWorld = shadingData.frame.toWorld(wiInternal).normalize();

		float basePDF = base->PDF(baseShadingData, wiInternalWorld);

		if (basePDF <= 0.0f)
		{
			return 0.0f;
		}

		float jacobian = refractionJacobianInternalToExternal(wiInternal, wiExternal);

		if (jacobian <= 0.0f)
		{
			return 0.0f;
		}

		// The top clearcoat reflection is delta and cannot be represented
		// as a normal solid-angle PDF here.
		//
		// For finite directions, only the refracted base branch contributes.
		return (1.0f - Fo) * basePDF * jacobian;
	}

	bool isPureSpecular()
	{
		// This BSDF is a mixture:
		// a delta clearcoat reflection + the finite/transformed base material.
		//
		// Returning false is safer for direct lighting because evaluate()
		// can still provide the finite base contribution through the layer.
		return false;
	}

	bool isTwoSided()
	{
		return true;
	}

	float mask(const ShadingData& shadingData)
	{
		return base->mask(shadingData);
	}
};