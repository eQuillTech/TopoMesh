// unit test

#include <random>
#include <chrono>
#include <fstream>
#include <filesystem>
#include <set>
#include <cstring>

#include "unit-test.hpp"

#include "TopoMesh.hpp"

const std::string sBox = std::string(TOPOMESH_TEST_DATA_DIR) + "/Box/Box.obj";
const std::string sBoxHole = std::string(TOPOMESH_TEST_DATA_DIR) + "/BoxHole/BoxHole.obj";
const std::string sBoxShell = std::string(TOPOMESH_TEST_DATA_DIR) + "/BoxShell/BoxShell.obj";

const std::string sTopo = std::string(TOPOMESH_TEST_DATA_DIR) + "/topo.tif";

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
// Write a tiny .obj to the temp directory and read it back
static bool readObjText(const std::string& text, Mesh& mesh)
{
	const auto path = std::filesystem::temp_directory_path() / "topomesh_test_tmp.obj";
	{ std::ofstream(path) << text; }
	const bool ok = mesh.read(path.string());
	std::filesystem::remove(path);
	return ok;
}

TEST(TopoMeshTest, read_index_invariant)
{
	const std::string verts = "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nvt 0 0\n";
	Mesh full, bare, mixed;

	ASSERT_TRUE(readObjText(verts + "f 1/1/1 2/1/1 3/1/1\nf 1/1/1 3/1/1 2/1/1\n", full));
	auto& f = *full._submesh.begin()->second;
	EXPECT_TRUE(f.hasNormals());
	EXPECT_TRUE(f.hasTex());
	EXPECT_EQ(f._iNormal.size(), f._iCoord.size());
	EXPECT_EQ(f._iTex.size(), f._iCoord.size());

	ASSERT_TRUE(readObjText(verts + "f 1 2 3\n", bare));
	auto& b = *bare._submesh.begin()->second;
	EXPECT_FALSE(b.hasNormals());
	EXPECT_FALSE(b.hasTex());

	// faces with and without normals/tex must be rejected
	EXPECT_FALSE(readObjText(verts + "f 1/1/1 2/1/1 3/1/1\nf 1 2 3\n", mixed));
	EXPECT_FALSE(readObjText(verts + "f 1 2 3\nf 1/1/1 2/1/1 3/1/1\n", mixed));
}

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
TEST(TopoMeshTest, is_in_torus_build_speed)
{
	Mesh mesh;
	ASSERT_TRUE(mesh.read(sTorus));
	
	// compare speed w/o BVH
	auto& Ps = torusPoints(mesh._range);
	for (int i = 0; i < nSpeedIters; ++i)
		for (auto& P: Ps)
			mesh.isIn(P);
	mesh.buildZones(); // build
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


// Minimal reader for the baseline TIFF used by the tests: little-endian,
// uncompressed, single-sample 32-bit float, strip-organized, top row first.
static bool readFloatTiff(const std::string& path, std::vector<float>& data, std::size_t& width, std::size_t& height)
{
	std::ifstream file(path, std::ios::binary);
	if (!file) return false;
	const std::vector<char> b((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
	auto u16 = [&](std::size_t o) { std::uint16_t v; std::memcpy(&v, &b[o], 2); return v; };
	auto u32 = [&](std::size_t o) { std::uint32_t v; std::memcpy(&v, &b[o], 4); return v; };
	if (b.size() < 8 || b[0] != 'I' || b[1] != 'I' || u16(2) != 42) return false;

	std::size_t nStrips = 0, offsetsAt = 0, countsAt = 0;
	std::uint32_t bits = 0, compression = 0, nStripOffsets = 0;
	width = height = 0;
	std::size_t ifd = u32(4);
	const std::size_t nTags = u16(ifd);
	for (std::size_t i = 0; i < nTags; ++i)
	{
		const std::size_t e = ifd + 2 + 12*i;
		const std::uint16_t tag = u16(e), type = u16(e + 2);
		const std::uint32_t count = u32(e + 4);
		const std::uint32_t val = (type == 3) ? u16(e + 8) : u32(e + 8);
		switch (tag)
		{
			case 256: width = val; break;
			case 257: height = val; break;
			case 258: bits = val; break;
			case 259: compression = val; break;
			case 273: nStripOffsets = count; offsetsAt = (count == 1) ? e + 8 : val; break;
			case 279: countsAt = (count == 1) ? e + 8 : val; break;
		}
	}
	if (bits != 32 || compression != 1 || width == 0 || height == 0 || nStripOffsets == 0) return false;
	nStrips = nStripOffsets;

	data.assign(width*height, 0.f);
	std::size_t written = 0; // bytes
	for (std::size_t i = 0; i < nStrips; ++i)
	{
		const std::size_t off = u32(offsetsAt + 4*i), len = u32(countsAt + 4*i);
		if (off + len > b.size() || written + len > data.size()*sizeof(float)) return false;
		std::memcpy(reinterpret_cast<char*>(data.data()) + written, &b[off], len);
		written += len;
	}
	return written == data.size()*sizeof(float);
}

TEST(TopoMeshTest, topo_tri)
{
	std::vector<float> img;
	std::size_t width = 0, height = 0;
	ASSERT_TRUE(readFloatTiff(sTopo, img, width, height));
	ASSERT_EQ(width, 1024u);
	ASSERT_EQ(height, 1024u);

	// same parameters as TriCalc
	TopoTri topo(img, width, height, true, -1.f, 0.001f, true);

	ASSERT_EQ(topo._submesh.size(), 1u);
	auto& sm = *topo._submesh.at("topo");

	// vertices, normals and tex coordinates are parallel; submesh indices are filled
	const std::size_t nVerts = topo._coord.size();
	const std::size_t nTris = sm.numTriang();
	EXPECT_EQ(topo._normal.size(), nVerts);
	EXPECT_EQ(topo._tex.size(), nVerts);
	EXPECT_TRUE(sm.hasNormals());
	EXPECT_TRUE(sm.hasTex());
	EXPECT_EQ(sm._iNormal.size(), nTris);
	EXPECT_EQ(sm._iTex.size(), nTris);

	// count unique edges and the triangles sharing each
	std::map<std::pair<long, long>, int> edges;
	for (auto& t: sm._iCoord)
	{
		for (int k = 0; k < 3; ++k)
		{
			long a = t._p[k], b = t._p[(k + 1) % 3];
			ASSERT_GE(a, 0);
			ASSERT_LT(static_cast<std::size_t>(a), nVerts);
			++edges[{std::min(a, b), std::max(a, b)}];
		}
	}
	std::size_t nBoundary = 0;
	for (auto& [e, n]: edges)
	{
		EXPECT_LE(n, 2) << "edge shared by more than 2 triangles";
		if (n == 1) ++nBoundary;
	}
	const std::size_t nEdges = edges.size();

	// regression values for topo.tif at resolution factor 0.001
	EXPECT_EQ(nVerts, 1499u);
	EXPECT_EQ(nEdges, 4346u);
	EXPECT_EQ(nTris, 2848u);
	EXPECT_EQ(nBoundary, 148u);

	// Euler characteristic of a surface patch topologically equal to a disk
	EXPECT_EQ(static_cast<long>(nVerts) - static_cast<long>(nEdges) + static_cast<long>(nTris), 1);

	// every triangle faces up (right-handed), and normals are unit length pointing up
	for (auto& t: sm._iCoord)
	{
		const pnt3 &A = topo._coord[t._i], &B = topo._coord[t._j], &C = topo._coord[t._k];
		EXPECT_GT((B - A).cross(C - A).z(), 0.);
	}
	for (auto& n: topo._normal)
	{
		EXPECT_NEAR(n.len(), 1., 1.e-9);
		EXPECT_GT(n.z(), 0.);
	}

	// the image is 1024 x 1024 pixels
	EXPECT_EQ(topo._range.min(0), 0.);
	EXPECT_EQ(topo._range.max(0), 1024.);
	EXPECT_EQ(topo._range.min(1), 0.);
	EXPECT_EQ(topo._range.max(1), 1024.);
}

// On a tilted plane every least-squares normal is exact and equals the face normal
TEST(TopoMeshTest, topo_tri_plane_normals)
{
	const std::size_t w = 16, h = 16;
	std::vector<float> img(w*h);
	for (std::size_t iy = 0; iy < h; ++iy)
		for (std::size_t ix = 0; ix < w; ++ix)
			img[ix + w*iy] = 0.5f*ix + 0.25f*iy + 1.f;

	TopoTri topo(img, w, h, true, -1.f, 1.f, true); // resolution 1 keeps interior vertices
	auto& sm = *topo._submesh.at("topo");
	ASSERT_GT(sm.numTriang(), 0u);
	ASSERT_EQ(topo._normal.size(), topo._coord.size());

	for (auto& t: sm._iCoord)
	{
		const pnt3 &A = topo._coord[t._i], &B = topo._coord[t._j], &C = topo._coord[t._k];
		const vtr3 face = (B - A).cross(C - A).norm(); // up, by the right-handed fix
		for (int k = 0; k < 3; ++k)
		{
			const pnt3 &P = topo._coord[t._p[k]];
			if (P.x() < 3. || P.x() > w - 3. || P.y() < 3. || P.y() > h - 3.) continue; // border is not planar
			const vtr3 &n = topo._normal[t._p[k]];
			EXPECT_NEAR(n.x(), face.x(), 1.e-9);
			EXPECT_NEAR(n.y(), face.y(), 1.e-9);
			EXPECT_NEAR(n.z(), face.z(), 1.e-9);
		}
	}
}
