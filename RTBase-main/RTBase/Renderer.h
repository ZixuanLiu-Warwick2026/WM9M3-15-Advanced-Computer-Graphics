#pragma once

#include "Core.h"
#include "Sampling.h"
#include "Geometry.h"
#include "Imaging.h"
#include "Materials.h"
#include "Lights.h"
#include "Scene.h"
#include "GamesEngineeringBase.h"
#include <thread>
#include <functional>
#include <atomic>
#include <mutex>
#include <algorithm>


class VPL
{
public:
	ShadingData shadingData;
	Colour Le;

	VPL()
	{
		Le = Colour(0.0f, 0.0f, 0.0f);
	}

	VPL(const ShadingData& _shadingData, Colour _Le)
	{
		shadingData = _shadingData;
		Le = _Le;
	}

	Vec3 position() const
	{
		return shadingData.x;
	}

	Vec3 normal() const
	{
		return shadingData.sNormal;
	}

	BSDF* bsdf() const
	{
		return shadingData.bsdf;
	}
};

class RayTracer
{
public:
	Scene* scene;
	GamesEngineeringBase::Window* canvas;
	Film* film;
	MTRandom *samplers;
	std::thread **threads;
	int numProcs;

	// Tile-based multithreading data for path tracing.
	// The image is divided into square tiles. Worker threads dynamically
	// claim tile indices using nextTile.
	static const int pathTracingTileSize = 16;
	int pathTracingTilesX;
	int pathTracingTilesY;
	int pathTracingTotalTiles;
	std::atomic<int> nextTile;

	// Film::splat() writes into the shared Film buffer and may affect
	// neighbouring pixels through the reconstruction filter, so it must
	// be protected when multiple threads are rendering at once.
	std::mutex filmMutex;


	std::vector<VPL> vpls;

	void init(Scene* _scene, GamesEngineeringBase::Window* _canvas)
	{
		scene = _scene;
		canvas = _canvas;

		film = new Film();
		film->init((unsigned int)scene->camera.width, (unsigned int)scene->camera.height, new MitchellNetravaliFilter());

		SYSTEM_INFO sysInfo;
		GetSystemInfo(&sysInfo);
		numProcs = sysInfo.dwNumberOfProcessors;

		// Safety fallback in case the OS returns an unexpected value.
		if (numProcs <= 0)
		{
			numProcs = 1;
		}

		threads = new std::thread * [numProcs];

		// Important: initialise pointers so renderPathTracing() can safely
		// delete/reuse them after each frame.
		for (int i = 0; i < numProcs; i++)
		{
			threads[i] = NULL;
		}

		// One sampler per worker thread. Sharing one sampler between threads
		// would cause a data race in the random number generator.
		samplers = new MTRandom[numProcs];

		pathTracingTilesX = 0;
		pathTracingTilesY = 0;
		pathTracingTotalTiles = 0;
		nextTile.store(0);

		clear();
	}

	void clear()
	{
		film->clear();
	}

	void connectToCamera(Vec3 p, Vec3 n, Colour col)
	{
		// 1. Project the world-space point onto the camera film.
		float x;
		float y;

		if (!scene->camera.projectOntoCamera(p, x, y))
		{
			return;
		}

		// 2. Direction from the light-path vertex to the camera.
		Vec3 toCamera = scene->camera.origin - p;
		float distanceSquared = toCamera.lengthSq();

		if (distanceSquared <= EPSILON)
		{
			return;
		}

		float distance = sqrtf(distanceSquared);
		toCamera = toCamera / distance;

		// 3. Surface cosine term.
		//    n is the normal at the current light-path vertex.
		float cosSurface = Dot(n, toCamera);

		if (cosSurface <= 0.0f)
		{
			return;
		}

		// 4. Camera cosine term.
		//    camera.viewDirection points from the camera into the scene.
		//    -toCamera points from the camera towards p.
		float cosCamera = Dot(scene->camera.viewDirection, -toCamera);

		if (cosCamera <= 0.0f)
		{
			return;
		}

		// 5. Check visibility between the current point and the camera.
		//    Offset the start point slightly toward the camera to avoid
		//    self-intersection / self-shadowing.
		//Vec3 offsetP = p + toCamera * EPSILON;
		//Vec3 offsetP = p + n * EPSILON;
		Vec3 offsetP = p + ((Dot(n, toCamera) > 0.0f) ? n : -n) * EPSILON;

		if (!scene->visible(offsetP, scene->camera.origin))
		{
			return;
		}

		// 6. Geometry term between the surface point and the camera.
		//
		//    G(p <-> camera) = cosSurface * cosCamera / distance^2
		//
		float geometryTerm = (cosSurface * cosCamera) / distanceSquared;

		// 7. Sensor importance for a pinhole camera.
		//
		//    W_e = 1 / (Afilm * cosCamera^4)
		//
		float cosCamera2 = cosCamera * cosCamera;
		float cosCamera4 = cosCamera2 * cosCamera2;

		if (scene->camera.Afilm <= 0.0f || cosCamera4 <= 0.0f)
		{
			return;
		}

		float We = 1.0f / (scene->camera.Afilm * cosCamera4);

		// 8. Final contribution splatted onto the film.
		Colour contribution = col * (geometryTerm * We);

		if (contribution.Lum() <= 0.0f)
		{
			return;
		}

		film->splat(x, y, contribution);
	}

	void lightTracePath(Ray& r, Colour pathThroughput, Colour Le, Sampler* sampler)
	{
		const int maxDepth = 64;

		for (int depth = 0; depth < maxDepth; depth++)
		{
			// 1. Trace the current light ray into the scene.
			IntersectionData intersection = scene->traverse(r);

			// If the light ray misses the scene, the light path ends.
			if (intersection.t == FLT_MAX)
			{
				return;
			}

			// 2. Build shading data at the hit point.
			ShadingData shadingData = scene->calculateShadingData(intersection, r);

			if (shadingData.t == FLT_MAX || shadingData.bsdf == NULL)
			{
				return;
			}

			// 3. Connect this light-path vertex to the camera.
			//
			// Lecture formula:
			// col = pathThroughput * bsdf->evaluate(shadingData, wi) * Le
			//
			// where wi is the direction from the current surface point to the camera.
			Vec3 wiCamera = scene->camera.origin - shadingData.x;

			if (wiCamera.lengthSq() > EPSILON)
			{
				wiCamera = wiCamera.normalize();

				Colour bsdfToCamera = shadingData.bsdf->evaluate(shadingData, wiCamera);
				Colour cameraContribution = pathThroughput * bsdfToCamera * Le;

				if (cameraContribution.Lum() > 0.0f)
				{
					connectToCamera(shadingData.x, shadingData.sNormal, cameraContribution);
				}
			}

			// 4. Sample the BSDF to continue the light path.
			//
			// No direct lighting here.
			// This is the main difference from pathTrace().
			Colour reflectedColour;
			float pdf = 0.0f;

			Vec3 wi = shadingData.bsdf->sample(shadingData, sampler, reflectedColour, pdf);

			if (pdf <= 0.0f)
			{
				return;
			}

			if (reflectedColour.Lum() <= 0.0f)
			{
				return;
			}

			wi = wi.normalize();

			// 5. Cosine term for the surface scattering.
			//
			// Use abs() because two-sided and specular materials may flip orientation.
			float cosTheta = fabsf(Dot(wi, shadingData.sNormal));

			if (cosTheta <= 0.0f)
			{
				return;
			}

			// 6. Update path throughput.
			//
			// Same style as path tracing:
			// throughput *= f * cos(theta) / pdf
			pathThroughput = pathThroughput * reflectedColour * (cosTheta / pdf);

			if (pathThroughput.Lum() <= 0.0f)
			{
				return;
			}

			// 7. Russian Roulette termination.
			//
			// Same idea as your existing pathTrace(), but this loop version keeps
			// everything inside this function.
			if (depth >= 3)
			{
				float continueProbability = pathThroughput.Lum();

				if (continueProbability > 0.95f)
				{
					continueProbability = 0.95f;
				}

				if (continueProbability < 0.05f)
				{
					continueProbability = 0.05f;
				}

				if (sampler->next() > continueProbability)
				{
					return;
				}

				pathThroughput = pathThroughput / continueProbability;
			}

			// 8. Spawn next light ray.
			r.init(shadingData.x + (wi * EPSILON), wi);
		}
	}


	void lightTrace(Sampler* sampler)
	{
		// 1. Randomly choose one light from the scene.
		float lightPMF = 0.0f;
		Light* light = scene->sampleLight(sampler, lightPMF);

		if (light == NULL || lightPMF <= 0.0f)
		{
			return;
		}

		// For now, follow the lecture implementation path:
		// start light tracing only from area lights.
		if (!light->isArea())
		{
			return;
		}

		// 2. Sample a point on the light source.
		float pdfPosition = 0.0f;
		Vec3 p = light->samplePositionFromLight(sampler, pdfPosition);

		if (pdfPosition <= 0.0f)
		{
			return;
		}

		// Get the light surface normal.
		ShadingData dummyShadingData = {};
		Vec3 lightNormal = light->normal(dummyShadingData, Vec3(0.0f, 0.0f, 0.0f));

		// 3. Connect the sampled light position directly to the camera.
		//
		// This is the zero-bounce light tracing contribution:
		// light -> camera
		//
		// Direction from the light point to the camera.
		Vec3 toCamera = scene->camera.origin - p;

		if (toCamera.lengthSq() > EPSILON)
		{
			toCamera = toCamera.normalize();

			// AreaLight::evaluate() expects the direction pointing toward the light,
			// so use -toCamera here.
			Colour cameraConnectionLe = light->evaluate(-toCamera);

			if (cameraConnectionLe.Lum() > 0.0f)
			{
				Colour cameraConnectionCol = cameraConnectionLe / (pdfPosition * lightPMF);
				connectToCamera(p, lightNormal, cameraConnectionCol);
			}
		}

		// 4. Sample an outgoing direction from the light.
		float pdfDirection = 0.0f;
		Vec3 wi = light->sampleDirectionFromLight(sampler, pdfDirection);

		if (pdfDirection <= 0.0f)
		{
			return;
		}

		wi = wi.normalize();

		// Make sure the sampled direction leaves from the emitting side.
		float cosLight = Dot(wi, lightNormal);

		if (cosLight <= 0.0f)
		{
			return;
		}

		// 5. Evaluate emitted radiance along the sampled direction.
		//
		// AreaLight::evaluate() uses the opposite convention:
		// it returns emission for the direction pointing back toward the light.
		Colour Le = light->evaluate(-wi);

		if (Le.Lum() <= 0.0f)
		{
			return;
		}

		// Include the probability of choosing this light and this point.
		//
		// This matches the lecture's idea:
		// Le(x0 -> x1) / pA(x0)
		//
		// We also divide by lightPMF because this renderer samples one light
		// uniformly from scene->lights.
		Le = Le / (pdfPosition * lightPMF);

		// 6. Initial throughput for the sampled emission direction.
		//
		// For emitted flux from an area light, the cosine term appears at the
		// light surface. We divide by pdfDirection because wi was sampled.
		Colour pathThroughput = Colour(1.0f, 1.0f, 1.0f) * (cosLight / pdfDirection);

		if (pathThroughput.Lum() <= 0.0f)
		{
			return;
		}

		// 7. Create a ray from the light into the scene.
		Ray r;
		r.init(p + (wi * EPSILON), wi);

		// 8. Trace the rest of the light path.
		lightTracePath(r, pathThroughput, Le, sampler);
	}


	void createVPLPath(Ray& r, Colour pathThroughput, Colour Le, Sampler* sampler)
	{
		const int maxDepth = 64;

		for (int depth = 0; depth < maxDepth; depth++)
		{
			// 1. Trace the current light ray into the scene.
			IntersectionData intersection = scene->traverse(r);

			if (intersection.t == FLT_MAX)
			{
				return;
			}

			// 2. Create shading data at this light-path interaction.
			ShadingData shadingData = scene->calculateShadingData(intersection, r);

			if (shadingData.t == FLT_MAX || shadingData.bsdf == NULL)
			{
				return;
			}

			// 3. Do not create VPLs on emissive surfaces.
			//
			// The real light source itself is already stored as a VPL in createVPLs().
			// If a light path hits another emissive surface, storing it again usually
			// causes double counting.
			if (shadingData.bsdf->isLight())
			{
				return;
			}

			// 4. Store this interaction as a VPL.
			//
			// Instant Radiosity stores VPLs at light-path interactions.
			// Pure specular vertices are skipped because a point light approximation
			// is not meaningful for delta BSDFs such as perfect mirror or glass.
			if (!shadingData.bsdf->isPureSpecular())
			{
				Colour vplLe = pathThroughput * Le;

				if (vplLe.Lum() > 0.0f)
				{
					vpls.push_back(VPL(shadingData, vplLe));
				}
			}

			// 5. Sample the BSDF to continue the light path.
			Colour reflectedColour;
			float pdf = 0.0f;

			Vec3 wi = shadingData.bsdf->sample(shadingData, sampler, reflectedColour, pdf);

			if (pdf <= 0.0f)
			{
				return;
			}

			if (reflectedColour.Lum() <= 0.0f)
			{
				return;
			}

			wi = wi.normalize();

			// 6. Surface cosine term.
			//
			// Use abs() for two-sided and specular cases.
			float cosTheta = fabsf(Dot(wi, shadingData.sNormal));

			if (cosTheta <= 0.0f)
			{
				return;
			}

			// 7. Update path throughput.
			//
			// throughput *= BSDF * cos(theta) / PDF
			pathThroughput = pathThroughput * reflectedColour * (cosTheta / pdf);

			if (pathThroughput.Lum() <= 0.0f)
			{
				return;
			}

			// 8. Russian Roulette termination.
			//
			// Keep the first few bounces, then randomly terminate weak paths.
			if (depth >= 3)
			{
				float continueProbability = pathThroughput.Lum();

				if (continueProbability > 0.95f)
				{
					continueProbability = 0.95f;
				}

				if (continueProbability < 0.05f)
				{
					continueProbability = 0.05f;
				}

				if (sampler->next() > continueProbability)
				{
					return;
				}

				pathThroughput = pathThroughput / continueProbability;
			}

			// 9. Spawn the next light ray.
			r.init(shadingData.x + wi * EPSILON, wi);
		}
	}

	void createVPLs(Sampler* sampler)
	{
		// 1. Sample one light from the scene.
		float lightPMF = 0.0f;
		Light* light = scene->sampleLight(sampler, lightPMF);

		if (light == NULL || lightPMF <= 0.0f)
		{
			return;
		}

		// For this implementation, follow the lecture notes and start with area lights.
		// Environment-map VPL creation needs a different treatment.
		if (!light->isArea())
		{
			return;
		}

		// 2. Sample a position on the light source.
		float pdfPosition = 0.0f;
		Vec3 p = light->samplePositionFromLight(sampler, pdfPosition);

		if (pdfPosition <= 0.0f)
		{
			return;
		}

		// 3. Get the normal at the sampled light position.
		//
		// AreaLight::normal() ignores the ShadingData and direction arguments in
		// your current implementation, so a simple temporary ShadingData is enough.
		ShadingData lightShadingData(p, Vec3(0.0f, 1.0f, 0.0f));
		Vec3 lightNormal = light->normal(lightShadingData, Vec3(0.0f, 0.0f, 0.0f));
		lightNormal = lightNormal.normalize();

		lightShadingData.gNormal = lightNormal;
		lightShadingData.sNormal = lightNormal;
		lightShadingData.frame.fromVector(lightNormal);
		lightShadingData.bsdf = NULL;
		lightShadingData.t = 0.0f;

		// 4. Sample a direction emitted from the light.
		float pdfDirection = 0.0f;
		Vec3 wi = light->sampleDirectionFromLight(sampler, pdfDirection);

		if (pdfDirection <= 0.0f)
		{
			return;
		}

		wi = wi.normalize();

		// Make sure the sampled direction leaves from the emitting side.
		float cosLight = Dot(wi, lightNormal);

		if (cosLight <= 0.0f)
		{
			return;
		}

		// 5. Evaluate emitted radiance along the sampled direction.
		//
		// AreaLight::evaluate() expects the direction pointing back toward the light,
		// so use -wi.
		Colour Le = light->evaluate(-wi);

		if (Le.Lum() <= 0.0f)
		{
			return;
		}

		// Account for sampling this light and this point on the light.
		Le = Le / (lightPMF * pdfPosition);

		// 6. Store the sampled point on the real light as a VPL.
		//
		// This follows the slide: for area lights, initialize VPL ShadingData
		// from the sampled light position and light normal.
		vpls.push_back(VPL(lightShadingData, Le));

		// 7. Initial throughput for the emitted direction.
		//
		// If sampleDirectionFromLight() uses cosine-weighted hemisphere sampling,
		// pdfDirection = cosLight / PI, so this term becomes PI.
		Colour pathThroughput = Colour(1.0f, 1.0f, 1.0f) * (cosLight / pdfDirection);

		if (pathThroughput.Lum() <= 0.0f)
		{
			return;
		}

		// 8. Start tracing the light path into the scene.
		Ray r;
		r.init(p + wi * EPSILON, wi);

		createVPLPath(r, pathThroughput, Le, sampler);
	}

	Colour computeVPLContribution(ShadingData shadingData, VPL vpl)
	{
		// 1. Basic validity checks.
		if (shadingData.bsdf == NULL)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// 2. Direction from the current shading point to the VPL.
		Vec3 toVPL = vpl.position() - shadingData.x;
		float distanceSquared = toVPL.lengthSq();

		if (distanceSquared <= EPSILON)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float distance = sqrtf(distanceSquared);
		toVPL = toVPL / distance;

		// Direction from the VPL back to the current shading point.
		Vec3 fromVPL = -toVPL;

		// 3. Cosine terms for the geometry factor.
		float cosSurface = Dot(shadingData.sNormal, toVPL);
		if (cosSurface <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		float cosVPL = Dot(vpl.normal(), fromVPL);
		if (cosVPL <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// 4. Visibility check between the shading point and the VPL.
		// Offset the start point slightly to avoid self-intersection.
		Vec3 offsetP = shadingData.x + toVPL * EPSILON;

		if (!scene->visible(offsetP, vpl.position()))
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// 5. Evaluate the BSDF at the current shading point toward the VPL.
		Colour fSurface = shadingData.bsdf->evaluate(shadingData, toVPL);

		if (fSurface.Lum() <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// 6. Evaluate the VPL "emission" toward the current shading point.
		//
		// If the VPL comes from a real light source, its BSDF pointer may be NULL.
		// In that case, treat vpl.Le as already-emitted radiance.
		Colour vplEmission = vpl.Le;

		if (vpl.bsdf() != NULL)
		{
			Colour fVPL = vpl.bsdf()->evaluate(vpl.shadingData, fromVPL);

			if (fVPL.Lum() <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			vplEmission = vplEmission * fVPL;
		}

		// 7. Geometry term between the shading point and the VPL.
		float geometryTerm = (cosSurface * cosVPL) / distanceSquared;

		// Optional safety clamp against very bright singularities.
		// This is often useful for Instant Radiosity.
		if (geometryTerm > 1.0f)
		{
			geometryTerm = 1.0f;
		}

		// 8. Final contribution.
		Colour contribution = fSurface * vplEmission * geometryTerm;

		return contribution;
	}

	Colour computeInstantRadiosity(ShadingData shadingData)
	{
		Colour result = Colour(0.0f, 0.0f, 0.0f);

		if (shadingData.bsdf == NULL)
		{
			return result;
		}

		// Instant Radiosity is mainly for non-specular visible points.
		// Pure specular surfaces should be handled by path tracing-style recursion,
		// not by summing VPLs directly.
		if (shadingData.bsdf->isPureSpecular())
		{
			return result;
		}

		// Sum contribution from all stored Virtual Point Lights.
		for (int i = 0; i < (int)vpls.size(); i++)
		{
			result = result + computeVPLContribution(shadingData, vpls[i]);
		}

		return result;
	}

	Colour computeDirect(ShadingData shadingData, Sampler* sampler)
	{
		// If surface is specular, direct lighting cannot be evaluated by BSDF evaluation.
		if (shadingData.bsdf->isPureSpecular() == true)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Randomly select one light from the scene.
		float lightPMF;
		Light* light = scene->sampleLight(sampler, lightPMF);

		if (light == NULL || lightPMF <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		Colour emittedColour;
		float lightPDF;

		Vec3 lightSample = light->sample(shadingData, sampler, emittedColour, lightPDF);

		if (lightPDF <= 0.0f)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Area light sampling.
		if (light->isArea())
		{
			Vec3 toLight = lightSample - shadingData.x;
			float distanceSquared = toLight.lengthSq();

			if (distanceSquared <= EPSILON)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			float distance = sqrtf(distanceSquared);
			Vec3 wi = toLight / distance;

			Vec3 lightNormal = light->normal(shadingData, wi);

			float cosSurface = Dot(wi, shadingData.sNormal);
			float cosLight = Dot(-wi, lightNormal);

			if (cosSurface <= 0.0f || cosLight <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			if (!scene->visible(shadingData.x, lightSample))
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			Colour bsdf = shadingData.bsdf->evaluate(shadingData, wi);

			float geometryTerm = (cosSurface * cosLight) / distanceSquared;

			return (bsdf * emittedColour) * (geometryTerm / (lightPDF * lightPMF));
		}

		// Environment map / background light sampling.
		else
		{
			// For environment lights, light->sample returns a direction, not a point.
			Vec3 wi = lightSample.normalize();

			float cosSurface = Dot(wi, shadingData.sNormal);

			if (cosSurface <= 0.0f)
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			// Check visibility from the shading point to outside the scene bounds.
			Vec3 outsidePoint = shadingData.x + wi * (4.0f * use<SceneBounds>().sceneRadius);

			if (!scene->visible(shadingData.x, outsidePoint))
			{
				return Colour(0.0f, 0.0f, 0.0f);
			}

			Colour bsdf = shadingData.bsdf->evaluate(shadingData, wi);

			return (bsdf * emittedColour) * (cosSurface / (lightPDF * lightPMF));
		}
	}
	Colour pathTrace(Ray& r, Colour& pathThroughput, int depth, Sampler* sampler, bool previousSpecular)
	{
		// Safety cap. Russian Roulette should normally stop paths,
		// but this prevents accidental infinite recursion.
		const int maxDepth = 64;

		if (depth >= maxDepth)
		{
			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Trace the current ray into the scene.
		IntersectionData intersection = scene->traverse(r);

		// If the ray misses all geometry, it sees the background.
		//
		// We add background emission when:
		// 1. The camera ray directly sees the background.
		// 2. The previous bounce was specular, e.g. mirror/glass reflection.
		//
		// For diffuse bounces, environment lighting is already handled by NEE
		// in computeDirect(), so returning it again would double count.
		if (intersection.t == FLT_MAX)
		{
			if (depth == 0 || previousSpecular)
			{
				return pathThroughput * scene->background->evaluate(r.dir);
			}

			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Build shading data at the hit point.
		ShadingData shadingData = scene->calculateShadingData(intersection, r);

		// If the ray directly hits an emissive surface.
		//
		// Option 1 from the lecture:
		// only contribute when L = 1, or when the light is viewed through
		// a pure specular path.
		if (shadingData.bsdf->isLight())
		{
			if (depth == 0 || previousSpecular)
			{
				return pathThroughput * shadingData.bsdf->emit(shadingData, shadingData.wo);
			}

			return Colour(0.0f, 0.0f, 0.0f);
		}

		// Direct lighting from explicit light sampling.
		// This is NEE: next event estimation.
		//
		// Pure specular BSDFs cannot be sampled by solid-angle light sampling
		// in the usual finite-density way, so computeDirect() returns black
		// for them already. Keeping this here is fine.
		Colour directLighting = pathThroughput * computeDirect(shadingData, sampler);

		// Sample the BSDF to create the next path vertex.
		Colour reflectedColour;
		float pdf = 0.0f;

		Vec3 wi = shadingData.bsdf->sample(shadingData, sampler, reflectedColour, pdf);

		// Invalid sample guard.
		if (pdf <= 0.0f)
		{
			return directLighting;
		}

		if (reflectedColour.Lum() <= 0.0f)
		{
			return directLighting;
		}

		// Cosine term for the rendering equation.
		// Use abs for two-sided / specular cases so mirror paths do not get
		// killed by orientation flips.
		float cosTheta = fabsf(Dot(wi, shadingData.sNormal));

		if (cosTheta <= 0.0f)
		{
			return directLighting;
		}

		// Update path throughput:
		//
		// C <- C * fr(x, wi, wo) * cos(theta) / p(wi)
		Colour newPathThroughput = pathThroughput * reflectedColour * (cosTheta / pdf);

		if (newPathThroughput.Lum() <= 0.0f)
		{
			return directLighting;
		}

		// Russian Roulette.
		//
		// Do not start too early, otherwise short paths become noisy.
		// From depth >= 3, continue with probability based on throughput luminance.
		if (depth >= 3)
		{
			float continueProbability = newPathThroughput.Lum();

			if (continueProbability > 0.95f)
			{
				continueProbability = 0.95f;
			}

			if (continueProbability < 0.05f)
			{
				continueProbability = 0.05f;
			}

			if (sampler->next() > continueProbability)
			{
				return directLighting;
			}

			// Unbiased compensation.
			newPathThroughput = newPathThroughput / continueProbability;
		}

		// Spawn the next ray.
		Ray nextRay;
		nextRay.init(shadingData.x + (wi * EPSILON), wi);

		// Tell the next bounce whether this bounce was pure specular.
		bool currentSpecular = shadingData.bsdf->isPureSpecular();

		// Recursively compute indirect lighting.
		Colour indirectLighting = pathTrace(nextRay, newPathThroughput, depth + 1, sampler, currentSpecular);

		return directLighting + indirectLighting;
	}
	Colour direct(Ray& r, Sampler* sampler)
	{
		// Trace the camera ray into the scene.
		IntersectionData intersection = scene->traverse(r);

		// If the ray misses all geometry, return the background radiance.
		if (intersection.t == FLT_MAX)
		{
			return scene->background->evaluate(r.dir);
		}

		// Build shading data at the hit point.
		ShadingData shadingData = scene->calculateShadingData(intersection, r);

		// If the camera ray directly hits a light source, return its emission.
		if (shadingData.bsdf->isLight())
		{
			return shadingData.bsdf->emit(shadingData, shadingData.wo);
		}

		// Otherwise compute one-sample direct illumination.
		return computeDirect(shadingData, sampler);
	}
	Colour albedo(Ray& r)
	{
		IntersectionData intersection = scene->traverse(r);
		ShadingData shadingData = scene->calculateShadingData(intersection, r);
		if (shadingData.t < FLT_MAX)
		{
			if (shadingData.bsdf->isLight())
			{
				return shadingData.bsdf->emit(shadingData, shadingData.wo);
			}
			return shadingData.bsdf->evaluate(shadingData, Vec3(0, 1, 0));
		}
		return scene->background->evaluate(r.dir);
	}
	Colour viewNormals(Ray& r)
	{
		IntersectionData intersection = scene->traverse(r);
		if (intersection.t < FLT_MAX)
		{
			ShadingData shadingData = scene->calculateShadingData(intersection, r);
			return Colour(fabsf(shadingData.sNormal.x), fabsf(shadingData.sNormal.y), fabsf(shadingData.sNormal.z));
		}
		return Colour(0.0f, 0.0f, 0.0f);
	}
	void displayFilm()
	{
		for (unsigned int y = 0; y < film->height; y++)
		{
			for (unsigned int x = 0; x < film->width; x++)
			{
				unsigned char r;
				unsigned char g;
				unsigned char b;

				film->tonemap(x, y, r, g, b);
				canvas->draw(x, y, r, g, b);
			}
		}
	}

	void renderPathTracingPixel(unsigned int x, unsigned int y, Sampler* sampler)
	{
		// Jitter the sample position inside the pixel.
		float px = (float)x + sampler->next();
		float py = (float)y + sampler->next();

		Ray ray = scene->camera.generateRay(px, py);

		// Debug options:
		// Colour col = viewNormals(ray);
		// Colour col = albedo(ray);
		// Colour col = direct(ray, sampler);

		Colour pathThroughput(1.0f, 1.0f, 1.0f);
		Colour col = pathTrace(ray, pathThroughput, 0, sampler, true);

		// Film::splat() writes into the shared Film buffer.
		// The reconstruction filter can affect neighbouring pixels, so two
		// different tiles can still write to the same Film pixel. A mutex keeps
		// this simple version correct.
		{
			std::lock_guard<std::mutex> lock(filmMutex);
			film->splat(px, py, col);
		}
	}

	void renderPathTracingTile(int tileIndex, Sampler* sampler)
	{
		int tileX = tileIndex % pathTracingTilesX;
		int tileY = tileIndex / pathTracingTilesX;

		unsigned int startX = (unsigned int)(tileX * pathTracingTileSize);
		unsigned int startY = (unsigned int)(tileY * pathTracingTileSize);

		unsigned int endX = std::min(startX + (unsigned int)pathTracingTileSize, film->width);
		unsigned int endY = std::min(startY + (unsigned int)pathTracingTileSize, film->height);

		for (unsigned int y = startY; y < endY; y++)
		{
			for (unsigned int x = startX; x < endX; x++)
			{
				renderPathTracingPixel(x, y, sampler);
			}
		}
	}

	void renderPathTracingWorker(int threadID)
	{
		Sampler* sampler = &samplers[threadID];

		while (true)
		{
			// Dynamically claim the next available tile.
			int tileIndex = nextTile.fetch_add(1);

			if (tileIndex >= pathTracingTotalTiles)
			{
				break;
			}

			renderPathTracingTile(tileIndex, sampler);
		}
	}

	void renderPathTracing()
	{
		// One call to renderPathTracing() adds one sample per pixel.
		film->incrementSPP();

		// Compute the tile grid for the current film resolution.
		pathTracingTilesX = ((int)film->width + pathTracingTileSize - 1) / pathTracingTileSize;
		pathTracingTilesY = ((int)film->height + pathTracingTileSize - 1) / pathTracingTileSize;
		pathTracingTotalTiles = pathTracingTilesX * pathTracingTilesY;

		nextTile.store(0);

		// Launch worker threads.
		for (int i = 0; i < numProcs; i++)
		{
			threads[i] = new std::thread(&RayTracer::renderPathTracingWorker, this, i);
		}

		// Wait for all workers to finish.
		for (int i = 0; i < numProcs; i++)
		{
			if (threads[i] != NULL)
			{
				threads[i]->join();
				delete threads[i];
				threads[i] = NULL;
			}
		}

		// Display after all threads have finished writing to the Film.
		displayFilm();
	}

	void renderLightTracing()
	{
		// One render call represents one accumulated pass.
		// Emit roughly one light path per pixel.
		film->incrementSPP();

		Sampler* sampler = &samplers[0];

		unsigned int numberOfLightPaths = film->width * film->height;

		for (unsigned int i = 0; i < numberOfLightPaths; i++)
		{
			lightTrace(sampler);
		}

		// lightTrace() / lightTracePath() already splat into the film.
		displayFilm();
	}

	void renderInstantRadiosity()
	{
		film->incrementSPP();

		Sampler* sampler = &samplers[0];

		// -------------------------------------------------------------
		// PASS 1: Build VPLs
		// -------------------------------------------------------------
		vpls.clear();

		const unsigned int numberOfVPLPaths = 64;

		for (unsigned int i = 0; i < numberOfVPLPaths; i++)
		{
			createVPLs(sampler);
		}

		// -------------------------------------------------------------
		// PASS 2: Camera pass
		// -------------------------------------------------------------
		for (unsigned int y = 0; y < film->height; y++)
		{
			for (unsigned int x = 0; x < film->width; x++)
			{
				float px = x + sampler->next();
				float py = y + sampler->next();

				Ray ray = scene->camera.generateRay(px, py);

				Colour pathThroughput(1.0f, 1.0f, 1.0f);
				Colour col(0.0f, 0.0f, 0.0f);

				const int maxDepth = 64;

				for (int depth = 0; depth < maxDepth; depth++)
				{
					IntersectionData intersection = scene->traverse(ray);

					// Ray misses scene: show background if nothing else was hit.
					if (intersection.t == FLT_MAX)
					{
						if (depth == 0)
						{
							col = col + pathThroughput * scene->background->evaluate(ray.dir);
						}

						break;
					}

					ShadingData shadingData = scene->calculateShadingData(intersection, ray);

					if (shadingData.bsdf == NULL)
					{
						break;
					}

					// Directly visible emissive surface.
					if (shadingData.bsdf->isLight())
					{
						if (depth == 0)
						{
							col = col + pathThroughput * shadingData.bsdf->emit(shadingData, shadingData.wo);
						}

						break;
					}

					// Evaluate IR at the first non-specular vertex seen by the camera.
					if (!shadingData.bsdf->isPureSpecular())
					{
						Colour indirect = computeInstantRadiosity(shadingData);

						// Average over the number of light paths used to build VPLs.
						indirect = indirect / (float)numberOfVPLPaths;

						col = col + pathThroughput * indirect;
						break;
					}

					// Continue through pure specular chain until first non-specular hit.
					Colour reflectedColour;
					float pdf = 0.0f;

					Vec3 wi = shadingData.bsdf->sample(shadingData, sampler, reflectedColour, pdf);

					if (pdf <= 0.0f || reflectedColour.Lum() <= 0.0f)
					{
						break;
					}

					wi = wi.normalize();

					float cosTheta = fabsf(Dot(wi, shadingData.sNormal));

					if (cosTheta <= 0.0f)
					{
						break;
					}

					pathThroughput = pathThroughput * reflectedColour * (cosTheta / pdf);

					if (pathThroughput.Lum() <= 0.0f)
					{
						break;
					}

					ray.init(shadingData.x + wi * EPSILON, wi);
				}

				film->splat(px, py, col);
			}
		}

		displayFilm();
	}

	// Choose exactly one rendering mode below.
	void render()
	{
		renderPathTracing();
		//renderLightTracing();
		//renderInstantRadiosity();
		
	}

	int getSPP()
	{
		return film->SPP;
	}
	void saveHDR(std::string filename)
	{
		film->save(filename);
	}
	void savePNG(std::string filename)
	{
		stbi_write_png(filename.c_str(), canvas->getWidth(), canvas->getHeight(), 3, canvas->getBackBuffer(), canvas->getWidth() * 3);
	}
};