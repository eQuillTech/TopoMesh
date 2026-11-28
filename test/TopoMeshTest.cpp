// unit test

#include <random>
#include <chrono>

#include "unit-test.hpp"

#include "TopoMesh.hpp"

const std::string sBox = std::string(TOPOMESH_TEST_DATA_DIR) + "/Box/Box.obj";
const std::string sBoxHole = std::string(TOPOMESH_TEST_DATA_DIR) + "/BoxHole/BoxHole.obj";
const std::string sBoxShell = std::string(TOPOMESH_TEST_DATA_DIR) + "/BoxShell/BoxShell.obj";

const std::string sTorus = std::string(TOPOMESH_TEST_DATA_DIR) + "/Torus/Torus.obj";

static const int nSpeedIters = 10;

static const std::vector<pnt3>& boxPoints(const Mesh::Range& range)
{
	static const std::vector<pnt3> Ps = [&range]
	{
		double w[3]{};
		for (int i = 0; i < 3; ++i) w[i] = range.extent(i);
		pnt3 Pmin = range.min();
		std::vector<pnt3> v{};
		v.reserve(100);
		for (int i = 0; i < 1000; ++i)
		{
			double x = Pmin.x() + mth::random()*w[0];
			double y = Pmin.y() + mth::random()*w[1];
			double z = Pmin.z() + mth::random()*w[2];
			v.emplace_back(x, y, z);
		}
		return v;
	}();
	return Ps;
}

static const std::vector<pnt3>& torusPoints(const Mesh::Range& range)
{
	static const std::vector<pnt3> Ps = [&range]
	{
		double w[3]{};
		for (int i = 0; i < 3; ++i) w[i] = range.extent(i);
		pnt3 Pmin = range.min();
		std::vector<pnt3> v{};
		v.reserve(1000);
		for (int i = 0; i < 1000; ++i)
		{
			double x = Pmin.x() + mth::random()*w[0];
			double y = Pmin.y() + mth::random()*w[1];
			double z = Pmin.z() + mth::random()*w[2];
			v.emplace_back(x, y, z);
		}
		return v;
	}();
	return Ps;
}

/*
 * TopoMesh tests
 */
TEST(TopoMeshTest, is_in_box)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sBox));
	EXPECT_EQ(mesh.numTriang(), 12u);
	
	auto Ps = boxPoints(mesh._range);
	for (auto& P: Ps)
	{
		bool expRes = (std::abs(P.x()) < 40.) && (std::abs(P.y()) < 40.) && (std::abs(P.z()) < 40.);
		EXPECT_EQ(mesh.isIn(P), expRes);
	}
}

TEST(TopoMeshTest, is_in_boxhole)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sBoxHole));
	
	auto Ps = boxPoints(mesh._range);
	for (auto& P: Ps)
	{
		bool expRes =
			(std::abs(P.x()) < 40.) &&
			(std::abs(P.y()) < 40.) &&
			(std::abs(P.z()) < 40.) &&
			((std::abs(P.x()) > 20.) || (std::abs(P.z()) > 20.));
		
		EXPECT_EQ(mesh.isIn(P), expRes) << P;
	}
}

TEST(TopoMeshTest, is_in_box_outershell)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sBoxShell));
	
	auto& Ps = boxPoints(mesh._range);
	for (auto& P: Ps)
	{
		vtr3 r = P - pnt3::origin;
		bool in = (std::abs(r.x()) < 40.) && (std::abs(r.y()) < 40.) && (std::abs(r.z()) < 40.);
		bool expRes = in;
		
		EXPECT_EQ(mesh.isIn(P, {"outer_box"}), expRes) << P;
	}
}

TEST(TopoMeshTest, is_in_torus)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sTorus));
	
	EXPECT_EQ(mesh.numTriang(), 16384u);
	
	auto Ps = torusPoints(mesh._range);
	for (auto& P: Ps)
	{
		pnt3 ringP = pnt3::origin + 40.*vtr3(P.x(), 0., P.z()).norm();
		double dr = (P - ringP).len();
		const double tol = 0.1;
		bool boundary = std::abs(dr - 20.) < tol;
		bool expRes = dr < 20 || boundary;
		EXPECT_EQ(mesh.isIn(P) || boundary, expRes) << P << "," << ringP << "," << dr;
	}
}

TEST(TopoMeshTest, is_in_torus_BVH)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sTorus));
	mesh.buildZones();
	
	auto Ps = torusPoints(mesh._range);
	for (auto& P: Ps)
	{
		pnt3 ringP = pnt3::origin + 40.*vtr3(P.x(), 0., P.z()).norm();
		double dr = (P - ringP).len();
		const double tol = 0.1;
		bool boundary = std::abs(dr - 20.) < tol;
		bool expRes = dr < 20 || boundary;
		EXPECT_EQ(mesh.isIn(P) || boundary, expRes) << P << "," << ringP << "," << dr;
	}
}

TEST(TopoMeshTest, is_in_torus_speed)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sTorus));
	
	// iterate to compare speed w/o BVH
	auto& Ps = torusPoints(mesh._range);
	for (int i = 0; i < nSpeedIters; ++i)
		for (auto& P: Ps)
			mesh.isIn(P);
}

TEST(TopoMeshTest, is_in_torus_build_speed)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sTorus));
	
	// iterate to compare speed w/o BVH
	auto& Ps = torusPoints(mesh._range);
	for (int i = 0; i < nSpeedIters; ++i)
		for (auto& P: Ps)
			mesh.isIn(P);
	mesh.buildZones();
}

TEST(TopoMeshTest, is_in_torus_BVH_speed)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sTorus));
	mesh.buildZones();
	
	// iterate to compare speed w BVH
	auto& Ps = torusPoints(mesh._range);
	for (int i = 0; i < nSpeedIters; ++i)
		for (auto& P: Ps)
			mesh.isIn(P);
}

