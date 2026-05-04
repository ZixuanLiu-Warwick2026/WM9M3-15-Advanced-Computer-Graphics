

#include "GEMLoader.h"
#include "Renderer.h"
#include "SceneLoader.h"
#define NOMINMAX
#include "GamesEngineeringBase.h"
#include <unordered_map>

// 1）rayIntersect -- ray&triangle intersection test.
//void runTests()
//{
//	 
//	Vertex v0, v1, v2;
//
//	v0.p = Vec3(-1, -1, 0);
//	v1.p = Vec3(1, -1, 0);
//	v2.p = Vec3(0, 1, 0);
//
//	Triangle tri;
//	tri.init(v0, v1, v2, 0);
//
//	Ray ray(Vec3(0, 0, -5), Vec3(0, 0, 1));
//
//	float t, u, v;
//
//	if (tri.rayIntersect(ray, t, u, v))
//	{
//		std::cout << "Hit triangle!" << std::endl;
//		std::cout << "t = " << t << std::endl;
//		std::cout << "u = " << u << std::endl;
//		std::cout << "v = " << v << std::endl;
//	}
//	else
//	{
//		std::cout << "Miss triangle!" << std::endl;
//	}
//
//}

// 2）AABB Intersection test.
//void runTests()
//{
//	AABB box;
//	box.min = Vec3(-1.0f, -1.0f, -1.0f);
//	box.max = Vec3(1.0f, 1.0f, 1.0f);
//
//	std::cout << "=== AABB Tests ===" << std::endl;
//
//	// Test 1: 从盒子前方射向盒子，应该命中
//	{
//		Ray ray(Vec3(0.0f, 0.0f, -5.0f), Vec3(0.0f, 0.0f, 1.0f));
//		float t;
//		bool hit1 = box.rayAABB(ray, t);
//		bool hit2 = box.rayAABB(ray);
//
//		std::cout << "Test 1: Front hit" << std::endl;
//		std::cout << "rayAABB(ray, t): " << hit1 << ", t = " << t << std::endl;
//		std::cout << "rayAABB(ray): " << hit2 << std::endl;
//		std::cout << std::endl;
//	}
//
//	// Test 2: 从右边往更右边射，应该打不中
//	{
//		Ray ray(Vec3(5.0f, 0.0f, 0.0f), Vec3(1.0f, 0.0f, 0.0f));
//		float t = -1.0f;
//		bool hit1 = box.rayAABB(ray, t);
//		bool hit2 = box.rayAABB(ray);
//
//		std::cout << "Test 2: Miss box" << std::endl;
//		std::cout << "rayAABB(ray, t): " << hit1 << ", t = " << t << std::endl;
//		std::cout << "rayAABB(ray): " << hit2 << std::endl;
//		std::cout << std::endl;
//	}
//
//	// Test 3: 光线起点在盒子里面，应该命中
//	{
//		Ray ray(Vec3(0.0f, 0.0f, 0.0f), Vec3(1.0f, 0.0f, 0.0f));
//		float t;
//		bool hit1 = box.rayAABB(ray, t);
//		bool hit2 = box.rayAABB(ray);
//
//		std::cout << "Test 3: Start inside box" << std::endl;
//		std::cout << "rayAABB(ray, t): " << hit1 << ", t = " << t << std::endl;
//		std::cout << "rayAABB(ray): " << hit2 << std::endl;
//		std::cout << std::endl;
//	}
//
//	 // Test 4: 测试面积
//	{
//		float a = box.area();
//		std::cout << "Test 4: Area" << std::endl;
//		std::cout << "Area = " << a << std::endl;
//		std::cout << "Expected = 24" << std::endl;
//		std::cout << std::endl;
//	}
//}

// 3）Sphere Intersection test.
//void runTests()
//{
//	std::cout << "=== Sphere Tests ===" << std::endl;
//
//	Vec3 c(0.0f, 0.0f, 0.0f);
//	Sphere s;
//	s.init(c, 1.0f);
//
//	// Test 1: 从球外正面射向球，应该命中
//	{
//		Ray ray(Vec3(0.0f, 0.0f, -5.0f), Vec3(0.0f, 0.0f, 1.0f));
//		float t = -1.0f;
//		bool hit = s.rayIntersect(ray, t);
//
//		std::cout << "Test 1: Outside hit" << std::endl;
//		std::cout << "Hit = " << hit << ", t = " << t << std::endl;
//		std::cout << "Expected: Hit = 1, t = 4" << std::endl;
//		std::cout << std::endl;
//	}
//
//	// Test 2: 光线打不中球
//	{
//		Ray ray(Vec3(0.0f, 0.0f, -5.0f), Vec3(0.0f, 1.0f, 0.0f));
//		float t = -1.0f;
//		bool hit = s.rayIntersect(ray, t);
//
//		std::cout << "Test 2: Miss sphere" << std::endl;
//		std::cout << "Hit = " << hit << ", t = " << t << std::endl;
//		std::cout << "Expected: Hit = 0" << std::endl;
//		std::cout << std::endl;
//	}
//
//	// Test 3: 光线起点在球里面，应该命中并取较大的正根
//	{
//		Ray ray(Vec3(0.0f, 0.0f, 0.0f), Vec3(1.0f, 0.0f, 0.0f));
//		float t = -1.0f;
//		bool hit = s.rayIntersect(ray, t);
//
//		std::cout << "Test 3: Start inside sphere" << std::endl;
//		std::cout << "Hit = " << hit << ", t = " << t << std::endl;
//		std::cout << "Expected: Hit = 1, t = 1" << std::endl;
//		std::cout << std::endl;
//	}
//
//	// Test 4: 光线与球相切
//	{
//		Ray ray(Vec3(1.0f, 0.0f, -5.0f), Vec3(0.0f, 0.0f, 1.0f));
//		float t = -1.0f;
//		bool hit = s.rayIntersect(ray, t);
//
//		std::cout << "Test 4: Tangent hit" << std::endl;
//		std::cout << "Hit = " << hit << ", t = " << t << std::endl;
//		std::cout << "Expected: Hit = 1, t = 5" << std::endl;
//		std::cout << std::endl;
//	}
//}

int main(int argc, char *argv[])
{
	// Add call to tests if required
	//runTests();
	
	// Initialize default parameters
	std::string sceneName = "MaterialsScene"; 
	//std::string sceneName = "cornell-box"; 
	std::string filename = "GI.hdr";
	unsigned int SPP = 8192; //8192

	if (argc > 1)
	{
		std::unordered_map<std::string, std::string> args;
		for (int i = 1; i < argc; ++i)
		{
			std::string arg = argv[i];
			if (!arg.empty() && arg[0] == '-')
			{
				std::string argName = arg;
				if (i + 1 < argc)
				{
					std::string argValue = argv[++i];
					args[argName] = argValue;
				} else
				{
					std::cerr << "Error: Missing value for argument '" << arg << "'\n";
				}
			} else
			{
				std::cerr << "Warning: Ignoring unexpected argument '" << arg << "'\n";
			}
		}
		for (const auto& pair : args)
		{
			if (pair.first == "-scene")
			{
				sceneName = pair.second;
			}
			if (pair.first == "-outputFilename")
			{
				filename = pair.second;
			}
			if (pair.first == "-SPP")
			{
				SPP = stoi(pair.second);
			}
		}
	}
	Scene* scene = loadScene(sceneName);
	GamesEngineeringBase::Window canvas;
	canvas.create((unsigned int)scene->camera.width, (unsigned int)scene->camera.height, "Tracer", false);
	RayTracer rt;
	rt.init(scene, &canvas);
	bool running = true;
	GamesEngineeringBase::Timer timer;
	while (running)
	{
		canvas.checkInput();
		canvas.clear();
		if (canvas.keyPressed(VK_ESCAPE))
		{
			break;
		}
		if (canvas.keyPressed('W'))
		{
			viewcamera.forward();
			rt.clear();
		}
		if (canvas.keyPressed('S'))
		{
			viewcamera.back();
			rt.clear();
		}
		if (canvas.keyPressed('A'))
		{
			viewcamera.left();
			rt.clear();
		}
		if (canvas.keyPressed('D'))
		{
			viewcamera.right();
			rt.clear();
		}
		if (canvas.keyPressed('E'))
		{
			viewcamera.flyUp();
			rt.clear();
		}
		if (canvas.keyPressed('Q'))
		{
			viewcamera.flyDown();
			rt.clear();
		}
		// Time how long a render call takes
		timer.reset();
		rt.render();
		float t = timer.dt();
		// Write
		std::cout << t << std::endl;
		if (canvas.keyPressed('P'))
		{
			rt.saveHDR(filename);
		}
		if (canvas.keyPressed('L'))
		{
			size_t pos = filename.find_last_of('.');
			std::string ldrFilename = filename.substr(0, pos) + ".png";
			rt.savePNG(ldrFilename);
		}
		if (SPP == rt.getSPP())
		{
			rt.saveHDR(filename);
			break;
		}
		canvas.present();
	}
	return 0;
}