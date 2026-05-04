#pragma once

#include "Core.h"
#include "Sampling.h"
#include <cmath>

class Ray
{
public:
	Vec3 o;
	Vec3 dir;
	Vec3 invDir;
	Ray()
	{
	}
	Ray(Vec3 _o, Vec3 _d)
	{
		init(_o, _d);
	}
	void init(Vec3 _o, Vec3 _d)
	{
		o = _o;
		dir = _d;
		invDir = Vec3(1.0f / dir.x, 1.0f / dir.y, 1.0f / dir.z);
	}
	Vec3 at(const float t) const
	{
		return (o + (dir * t));
	}
};

#define EPSILON 0.001f

class Plane
{
public:
	Vec3 n;
	float d;
	void init(Vec3& _n, float _d)
	{
		n = _n;
		d = _d;
	}
	// Add code here
	bool rayIntersect(Ray& r, float& t)
	{
		float denom = Dot(n, r.dir);

		// The light ray is parallel to the plane.
		if (fabs(denom) < EPSILON)
		{
			return false;
		}

		t = -(Dot(n, r.o) + d) / denom;

		// The intersection point is behind the starting point of the light ray and is not considered a valid intersection.
		if (t < EPSILON)
		{
			return false;
		}

		return true;
	}
};



class Triangle
{
public:
	Vertex vertices[3];
	Vec3 e1; // Edge 1
	Vec3 e2; // Edge 2
	Vec3 n; // Geometric Normal
	float area; // Triangle area
	float d; // For ray triangle if needed
	unsigned int materialIndex;
	void init(Vertex v0, Vertex v1, Vertex v2, unsigned int _materialIndex)
	{
		materialIndex = _materialIndex;
		vertices[0] = v0;
		vertices[1] = v1;
		vertices[2] = v2;
		e1 = vertices[2].p - vertices[1].p;
		e2 = vertices[0].p - vertices[2].p;
		n = e1.cross(e2).normalize();
		area = e1.cross(e2).length() * 0.5f;
		d = Dot(n, vertices[0].p);
	}
	Vec3 centre() const
	{
		return (vertices[0].p + vertices[1].p + vertices[2].p) / 3.0f;
	}

	// Add code here
	bool rayIntersect(const Ray& r, float& t, float& u, float& v) const
	{
		Vec3 v0 = vertices[0].p;
		Vec3 v1 = vertices[1].p;
		Vec3 v2 = vertices[2].p;

		Vec3 edge1 = v1 - v0;
		Vec3 edge2 = v2 - v0;

		Vec3 pvec = Cross(r.dir, edge2);
		float det = Dot(edge1, pvec);

		if (fabsf(det) < EPSILON)
			return false;

		float invdet = 1.0f / det;

		Vec3 tvec = r.o - v0;
		u = Dot(tvec, pvec) * invdet;
		if (u < 0.0f || u > 1.0f)
			return false;

		Vec3 qvec = Cross(tvec, edge1);
		v = Dot(r.dir, qvec) * invdet;
		if (v < 0.0f || (u + v) > 1.0f)
			return false;

		t = Dot(edge2, qvec) * invdet;
		if (t < EPSILON)
			return false;

		return true;
	}

	void interpolateAttributes(const float alpha, const float beta, const float gamma, Vec3& interpolatedNormal, float& interpolatedU, float& interpolatedV) const
	{
		interpolatedNormal = vertices[0].normal * alpha + vertices[1].normal * beta + vertices[2].normal * gamma;
		interpolatedNormal = interpolatedNormal.normalize();
		interpolatedU = vertices[0].u * alpha + vertices[1].u * beta + vertices[2].u * gamma;
		interpolatedV = vertices[0].v * alpha + vertices[1].v * beta + vertices[2].v * gamma;
	}
	// Add code here
	Vec3 sample(Sampler* sampler, float& pdf)
	{
		float r1 = sampler->next();
		float r2 = sampler->next();

		float sqrtR1 = sqrtf(r1);

		float alpha = 1.0f - sqrtR1;
		float beta = sqrtR1 * (1.0f - r2);
		float gamma = sqrtR1 * r2;

		Vec3 sampledPoint =
			(vertices[0].p * alpha) +
			(vertices[1].p * beta) +
			(vertices[2].p * gamma);

		if (area > EPSILON)
		{
			pdf = 1.0f / area;
		}
		else
		{
			pdf = 0.0f;
		}

		return sampledPoint;
	}
	Vec3 gNormal()
	{
		return (n * (Dot(vertices[0].normal, n) > 0 ? 1.0f : -1.0f));
	}
};

class AABB
{
public:
	Vec3 max;
	Vec3 min;
	AABB()
	{
		reset();
	}
	void reset()
	{
		max = Vec3(-FLT_MAX, -FLT_MAX, -FLT_MAX);
		min = Vec3(FLT_MAX, FLT_MAX, FLT_MAX);
	}
	void extend(const Vec3 p)
	{
		max = Max(max, p);
		min = Min(min, p);
	}
	// Add code here
	bool rayAABB(const Ray& r, float& t)
	{
		Vec3 Tmin = (min - r.o) * r.invDir;
		Vec3 Tmax = (max - r.o) * r.invDir;

		Vec3 Tentry = Min(Tmin, Tmax);
		Vec3 Texit = Max(Tmin, Tmax);

		float tentry = std::max(Tentry.x, std::max(Tentry.y, Tentry.z));
		float texit = std::min(Texit.x, std::min(Texit.y, Texit.z));

		if (tentry > texit || texit < EPSILON)
		{
			return false;
		}

		t = (tentry > EPSILON) ? tentry : texit;
		return true;
	}

	bool rayAABB(const Ray& r)
	{
		Vec3 s = (min - r.o) * r.invDir;
		Vec3 l = (max - r.o) * r.invDir;

		Vec3 s1 = Min(s, l);
		Vec3 l1 = Max(s, l);

		float ts = std::max(s1.x, std::max(s1.y, s1.z));
		float tl = std::min(l1.x, std::min(l1.y, l1.z));

		return (ts <= tl && tl > EPSILON);
	}

	float area()
	{
		Vec3 size = max - min;
		return ((size.x * size.y) + (size.y * size.z) + (size.x * size.z)) * 2.0f;
	}
};

class Sphere
{
public:
	Vec3 centre;
	float radius;
	void init(Vec3& _centre, float _radius)
	{
		centre = _centre;
		radius = _radius;
	}

	// Add code here
	bool rayIntersect(Ray& r, float& t)
	{
		Vec3 l = r.o - centre;

		float b = Dot(l, r.dir);
		float c = Dot(l, l) - (radius * radius);

		float dis = (b * b) - c;

		if (dis < 0.0f)
		{
			return false;
		}

		float sqrtDis = sqrtf(dis);

		float t0 = -b - sqrtDis;
		float t1 = -b + sqrtDis;

		// If both intersection points are behind the starting point of the light ray, take the nearest one.
		if (t0 > EPSILON)
		{
			t = t0;
			return true;
		}

		// If the ray origin is inside the sphere, t0 may be less than 0, in which case t1 is used.
		if (t1 > EPSILON)
		{
			t = t1;
			return true;
		}

		return false;
	}
};

struct IntersectionData
{
	unsigned int ID;
	float t;
	float alpha;
	float beta;
	float gamma;
};

#define MAXNODE_TRIANGLES 8
#define TRAVERSE_COST 1.0f
#define TRIANGLE_COST 2.0f
#define BUILD_BINS 32

class BVHNode
{
public:
	AABB bounds;
	BVHNode* r;
	BVHNode* l;
	// This can store an offset and number of triangles in a global triangle list for example
	// But you can store this however you want!
	unsigned int offset;
	unsigned char num;
	BVHNode()
	{
		r = NULL;
		l = NULL;
		offset = 0;
		num = 0;
	}

	// Return the bounding box of the triangle.
	AABB triangleBounds(const Triangle& tri)
	{
		AABB box;
		box.extend(tri.vertices[0].p);
		box.extend(tri.vertices[1].p);
		box.extend(tri.vertices[2].p);
		return box;
	}

	// Get one component of a Vec3 according to the selected axis.
	float getAxisValue(const Vec3& v, const int axis)
	{
		if (axis == 0)
		{
			return v.x;
		}
		else if (axis == 1)
		{
			return v.y;
		}
		else
		{
			return v.z;
		}
	}

	// Make the current node a leaf node.
	void makeLeaf(const unsigned int start, const unsigned int end)
	{
		l = NULL;
		r = NULL;
		offset = start;
		num = (unsigned char)(end - start);
	}

	// build BVH recursively
	void buildRecursive(std::vector<Triangle>& triangles, const unsigned int start, const unsigned int end)
	{
		l = NULL;
		r = NULL;
		offset = start;
		num = 0;

		const unsigned int triangleCount = end - start;

		// 1. 计算当前节点的 bounds
		bounds.reset();
		for (unsigned int i = start; i < end; i++)
		{
			bounds.extend(triangles[i].vertices[0].p);
			bounds.extend(triangles[i].vertices[1].p);
			bounds.extend(triangles[i].vertices[2].p);
		}

		// 2. 三角形数量足够少，直接做叶子节点
		if (triangleCount <= MAXNODE_TRIANGLES)
		{
			makeLeaf(start, end);
			return;
		}

		// 3. 计算 centroid bounds，也就是所有三角形中心点的包围盒
		AABB centroidBounds;
		centroidBounds.reset();

		for (unsigned int i = start; i < end; i++)
		{
			centroidBounds.extend(triangles[i].centre());
		}

		float parentArea = bounds.area();
		if (parentArea < EPSILON)
		{
			parentArea = EPSILON;
		}

		float bestCost = FLT_MAX;
		int bestAxis = -1;
		int bestSplit = -1;

		// 4. 在 x, y, z 三个轴上做 SAH binning
		for (int axis = 0; axis < 3; axis++)
		{
			float axisMin = getAxisValue(centroidBounds.min, axis);
			float axisMax = getAxisValue(centroidBounds.max, axis);
			float axisExtent = axisMax - axisMin;

			// 如果这个方向上所有中心点几乎重合，则不能在这个轴上切
			if (axisExtent < EPSILON)
			{
				continue;
			}

			AABB binBounds[BUILD_BINS];
			unsigned int binCounts[BUILD_BINS];

			for (int i = 0; i < BUILD_BINS; i++)
			{
				binBounds[i].reset();
				binCounts[i] = 0;
			}

			// 把三角形放进 bins
			for (unsigned int i = start; i < end; i++)
			{
				float centreValue = getAxisValue(triangles[i].centre(), axis);
				int binIndex = (int)(((centreValue - axisMin) / axisExtent) * BUILD_BINS);

				if (binIndex < 0)
				{
					binIndex = 0;
				}
				if (binIndex >= BUILD_BINS)
				{
					binIndex = BUILD_BINS - 1;
				}

				binCounts[binIndex]++;

				AABB triBox = triangleBounds(triangles[i]);
				binBounds[binIndex].extend(triBox.min);
				binBounds[binIndex].extend(triBox.max);
			}

			// prefix bounds/counts
			AABB leftBounds[BUILD_BINS];
			unsigned int leftCounts[BUILD_BINS];

			AABB currentLeftBounds;
			currentLeftBounds.reset();
			unsigned int currentLeftCount = 0;

			for (int i = 0; i < BUILD_BINS; i++)
			{
				if (binCounts[i] > 0)
				{
					currentLeftBounds.extend(binBounds[i].min);
					currentLeftBounds.extend(binBounds[i].max);
				}

				currentLeftCount += binCounts[i];
				leftBounds[i] = currentLeftBounds;
				leftCounts[i] = currentLeftCount;
			}

			// suffix bounds/counts
			AABB rightBounds[BUILD_BINS];
			unsigned int rightCounts[BUILD_BINS];

			AABB currentRightBounds;
			currentRightBounds.reset();
			unsigned int currentRightCount = 0;

			for (int i = BUILD_BINS - 1; i >= 0; i--)
			{
				if (binCounts[i] > 0)
				{
					currentRightBounds.extend(binBounds[i].min);
					currentRightBounds.extend(binBounds[i].max);
				}

				currentRightCount += binCounts[i];
				rightBounds[i] = currentRightBounds;
				rightCounts[i] = currentRightCount;
			}

			// 5. 测试每一个 split plane 的 SAH cost
			for (int split = 0; split < BUILD_BINS - 1; split++)
			{
				unsigned int leftCount = leftCounts[split];
				unsigned int rightCount = rightCounts[split + 1];

				if (leftCount == 0 || rightCount == 0)
				{
					continue;
				}

				float leftArea = leftBounds[split].area();
				float rightArea = rightBounds[split + 1].area();

				float cost =
					TRAVERSE_COST +
					TRIANGLE_COST *
					(
						((float)leftCount * leftArea) +
						((float)rightCount * rightArea)
						) / parentArea;

				if (cost < bestCost)
				{
					bestCost = cost;
					bestAxis = axis;
					bestSplit = split;
				}
			}
		}

		// 6. 如果 SAH 找不到有效切分，就退化成简单二分
		if (bestAxis == -1 || bestSplit == -1)
		{
			unsigned int mid = start + triangleCount / 2;

			l = new BVHNode();
			r = new BVHNode();

			l->buildRecursive(triangles, start, mid);
			r->buildRecursive(triangles, mid, end);

			num = 0;
			return;
		}

		// 7. 根据最优 SAH split 对 triangles 原地重排
		float axisMin = getAxisValue(centroidBounds.min, bestAxis);
		float axisMax = getAxisValue(centroidBounds.max, bestAxis);
		float axisExtent = axisMax - axisMin;

		unsigned int mid = start;

		for (unsigned int i = start; i < end; i++)
		{
			float centreValue = getAxisValue(triangles[i].centre(), bestAxis);
			int binIndex = (int)(((centreValue - axisMin) / axisExtent) * BUILD_BINS);

			if (binIndex < 0)
			{
				binIndex = 0;
			}
			if (binIndex >= BUILD_BINS)
			{
				binIndex = BUILD_BINS - 1;
			}

			if (binIndex <= bestSplit)
			{
				Triangle temp = triangles[i];
				triangles[i] = triangles[mid];
				triangles[mid] = temp;
				mid++;
			}
		}

		// 8. 防止极端情况下切分失败
		if (mid == start || mid == end)
		{
			mid = start + triangleCount / 2;
		}

		// 9. 递归构建左右子树
		l = new BVHNode();
		r = new BVHNode();

		l->buildRecursive(triangles, start, mid);
		r->buildRecursive(triangles, mid, end);

		// 非叶子节点 num 设为 0
		num = 0;
	}

	// Note there are several options for how to implement the build method. Update this as required
	void build(std::vector<Triangle>& inputTriangles)
	{
		if (inputTriangles.size() == 0)
		{
			l = NULL;
			r = NULL;
			offset = 0;
			num = 0;
			bounds.reset();
			return;
		}

		buildRecursive(inputTriangles, 0, (unsigned int)inputTriangles.size());
	}
	void traverse(const Ray& ray, const std::vector<Triangle>& triangles, IntersectionData& intersection)
	{
		// First test whether the ray intersects this node's bounding box.
		float boxT;
		if (!bounds.rayAABB(ray, boxT))
		{
			return;
		}

		// If the bounding box is already farther than the closest hit found so far,
		// this node cannot contain a closer intersection.
		if (boxT > intersection.t)
		{
			return;
		}

		// Leaf node.
		// In this BVH layout, num > 0 means this node stores triangles directly.
		if (num > 0)
		{
			for (unsigned int i = offset; i < offset + num; i++)
			{
				float t;
				float beta;
				float gamma;

				if (triangles[i].rayIntersect(ray, t, beta, gamma))
				{
					if (t < intersection.t)
					{
						intersection.t = t;
						intersection.ID = i;

						// Triangle::rayIntersect returns beta and gamma-style barycentric values.
						// The remaining weight is alpha.
						intersection.alpha = 1.0f - beta - gamma;
						intersection.beta = beta;
						intersection.gamma = gamma;
					}
				}
			}

			return;
		}

		// Internal node.
		// Recursively traverse child nodes.
		if (l != NULL)
		{
			l->traverse(ray, triangles, intersection);
		}

		if (r != NULL)
		{
			r->traverse(ray, triangles, intersection);
		}
	}
	IntersectionData traverse(const Ray& ray, const std::vector<Triangle>& triangles)
	{
		IntersectionData intersection;
		intersection.t = FLT_MAX;
		traverse(ray, triangles, intersection);
		return intersection;
	}
	

	bool traverseVisible(const Ray& ray, const std::vector<Triangle>& triangles, const float maxT)
	{
		float boxT;
		if (!bounds.rayAABB(ray, boxT))
		{
			return true;
		}

		if (num > 0)
		{
			for (unsigned int i = offset; i < offset + num; i++)
			{
				float t;
				float beta;
				float gamma;

				if (triangles[i].rayIntersect(ray, t, beta, gamma))
				{
					if (t > EPSILON && t < maxT)
					{
						return false;
					}
				}
			}

			return true;
		}

		if (l != NULL)
		{
			if (!l->traverseVisible(ray, triangles, maxT))
			{
				return false;
			}
		}

		if (r != NULL)
		{
			if (!r->traverseVisible(ray, triangles, maxT))
			{
				return false;
			}
		}

		return true;
	}
};
