// Mesh - P.Ahrenkiel, 2023
#include <cstdlib>
#include <math.h>

#include <queue>
#include <list>
#include <stack>
#include <fstream>
#include <sstream>
#include <numeric>

#include "Mesh.hpp"

bool Mesh::_showData(false);

//find the WFTIndex in the vector, or push it to the back if not found. Return its vector index.
std::size_t findIndexOrPushVertex(WFTIndexVector &wftIndexVector,const WFTIndex &wftIndex)
{
	bool found=false;
	std::size_t index=0;
	std::size_t nWFT=wftIndexVector.size();
	for(std::size_t i=0;i<nWFT;++i)
	{
		const WFTIndex v=wftIndexVector[i];
		if(wftIndex==v)
		{
			found=true;
			index=i;
			break;
		}
	}
	if(!found)
	{
		index=nWFT;
		wftIndexVector.push_back(wftIndex);
	}
	return index;
}

bool Mesh::Range::isIn(const pnt3 &P)
{
	vtr3 d = _max - _min;
	ags3 box(bas3(d(0)*vtr3::X, d(1)*vtr3::Y, d(2)*vtr3::Z), _min);
	return box.isIn(P);
}

Mesh::Mesh()
{
	
	_coord = { pnt3(-1.,-1.,0), pnt3(1.,-1.,0), pnt3(1.,1.,0), pnt3(-1.,1.,0) };
	_normal = { vtr3::Z, vtr3::Z, vtr3::Z, vtr3::Z };
	_tex = { pnt2(0.,1.), pnt2(1.,1.), pnt2(1.,0.), pnt2(0.,0.) };

	_currentSubmesh=(_submesh["empty"]=std::make_unique<Submesh>(this)).get();
	_currentSubmesh->_iCoord = { {0,1,2}, {0,2,3} };
	_currentSubmesh->_iNormal = { {0,1,2}, {0,2,3} };
	_currentSubmesh->_iTex = { {0,1,2}, {0,2,3} };
}

Mesh::~Mesh()
{
	clear();
}

//
void Mesh::clear()
{
	_submesh.clear();
	_currentSubmesh=nullptr;
	
	_coord.clear();
	_normal.clear();
	_tex.clear();
}

// Resolve a (possibly negative, i.e. relative) 1-based .obj index to a 0-based index.
static long resolveObjIndex(long i,std::size_t count)
{
	return (i<0)?static_cast<long>(count)+i:i-1;
}

//
bool Mesh::read(const std::string &sPath)
{
	std::ifstream file(sPath);
	if(!file) return false;

	clear();

	//std::map<std::pair<long,long>,std::size_t> vertexIndex{}; // (position,normal) -> mesh vertex
	bool ok=true;
	auto useSubmesh=[&](const std::string &name)
	{
		auto it=_submesh.find(name);
		if(it==_submesh.end())
		{
			it=_submesh.emplace(name,std::make_unique<Submesh>(this)).first;
		}
		_currentSubmesh=it->second.get();
	};

	std::string line;
	while(ok&&std::getline(file,line))
	{
		std::istringstream ss(line);
		std::string tag;
		ss>>tag;
		if(tag=="v")
		{
			double x,y,z;
			if(ss>>x>>y>>z) _coord.emplace_back(x,y,z);
			else ok=false;
		}
		else if(tag=="vn")
		{
			double x,y,z;
			if(ss>>x>>y>>z) _normal.emplace_back(x,y,z);
			else ok=false;
		}
		else if(tag=="vt")
		{
			double x,y;
			if(ss>>x>>y)_tex.emplace_back(x,y);
			else ok=false;
		}
		else if(tag=="usemtl")
		{
			std::string name;
			std::getline(ss>>std::ws,name);
			while(!name.empty()&&isspace(static_cast<unsigned char>(name.back()))) name.pop_back();
			useSubmesh(name);
		}
		else if(tag=="f")
		{		// token is v, v/vt, v//vn or v/vt/vn
			if(!_currentSubmesh) useSubmesh("default");
			
			std::vector<long> iv{}, ivn{}, ivt{};
			std::string token;
			while(ss>>token)
			{
				const std::size_t s1=token.find('/');
				iv.emplace_back(std::strtol(token.c_str(),nullptr,10) - 1);
				if(s1!=std::string::npos)
				{
					const std::size_t s2=token.find('/',s1+1);
					if(s2==std::string::npos)
					{
						ivt.emplace_back(std::strtol(token.c_str()+s1+1,nullptr,10) - 1);
					}
					else
					{
						ivn.emplace_back(std::strtol(token.c_str()+s1+1,nullptr,10) - 1);
						ivt.emplace_back(std::strtol(token.c_str()+s2+1,nullptr,10) - 1);
					}
				}
			}
			if(ok&&iv.size()<3) ok=false;
			if(!ok) break;
			
			switch(iv.size())
			{
				case 3:
					_currentSubmesh->_iCoord.emplace_back(iv[0],iv[1],iv[2]);
					if(ivn.size() == 3) _currentSubmesh->_iNormal.emplace_back(ivn[0],ivn[1],ivn[2]);
					if(ivt.size() == 3) _currentSubmesh->_iTex.emplace_back(ivt[0],ivt[1],ivt[2]);
					break;
					
				case 4: // split into triangles
					_currentSubmesh->_iCoord.emplace_back(iv[0],iv[1],iv[2]);
					_currentSubmesh->_iCoord.emplace_back(iv[2],iv[3],iv[0]);
					
					if(ivn.size() == 4){
						_currentSubmesh->_iNormal.emplace_back(ivn[0],ivn[1],ivn[2]);
						_currentSubmesh->_iNormal.emplace_back(ivn[2],ivn[3],ivn[0]);
					}
					if(ivt.size() == 4)
					{
						_currentSubmesh->_iTex.emplace_back(ivt[0],ivt[1],ivt[2]);
						_currentSubmesh->_iTex.emplace_back(ivt[2],ivt[3],ivt[0]);
					}
					break;
				default:
					continue;
			}

			// enforce the Submesh invariant: normals/tex on all faces or none
			const Submesh &sm=*_currentSubmesh;
			if((!sm._iNormal.empty()&&sm._iNormal.size()!=sm._iCoord.size())
				||(!sm._iTex.empty()&&sm._iTex.size()!=sm._iCoord.size()))
			{
				ok=false; // faces with and without normals/tex are mixed
				break;
			}
		}
	}

	if(!ok)
	{
		clear();
		return false;
	}
	findRange();
	return true;
}
 
void Mesh::operator*=(const atr3 &T)
{
	for(auto &P:_coord)
	{
		P*=T;
	}
	_range.min()*=T;
	_range.max()*=T;
	
	for (auto& sm: _submesh)
	{
		*sm.second *= T;
	}

}

void Mesh::operator/=(const atr3 &T)
{
	*this*=T.inv();
}

void Mesh::findRange()
{
	_range.init();
	for(auto &P:_coord)
	{
		_range.expand(P);
	}
}


// Determine sign +/-1 for crossings, +/-0.5 for edges, or if colinear
Mesh::TriData Mesh::makeTriData(const TriIndex &t) const
{
	TriData td;
	for(int i=0;i<3;++i)
	{
		td.p[i] = _coord[t._p[i]];
	}
	td.n = (td.p[1] - td.p[0]).cross(td.p[2] - td.p[0]);
	td.g = td.n.dot(td.p[2] - pnt3::origin);
	return td;
}

double Mesh::crossings(const Ray& ray, TriIndex t, bool &colinear)
{
	return crossings(ray, makeTriData(t), colinear);
}

// Determine sign +/-1 for crossings, +/-0.5 for edges, or 0 if none (colinear is set if ray hits a vertex)
double Mesh::crossings(const Ray &ray, const TriData &t, bool &colinear)
{
	return crossings(ray.P, ray.d, t, colinear);
}

double Mesh::crossings(const pnt3 &P, const vtr3 &d, const TriData &t, bool &colinear)
{
		colinear = false;
		const pnt3 (&pt)[3] = t.p;
	
		// check if in forward direction (sign test, no division)
		double num = t.g - t.n.dot(P - pnt3::origin);
		double den = t.n.dot(d);
		if (den == 0.)
		{
			if (num < 0.) return 0.;
		}
		else if (num*den <= 0.) return 0.; // opposite ray
	
		// get signed volumes
		vtr3 vt[3] = {P - pt[0], P - pt[1], P - pt[2]};
		double sv[3] = {
			d.dot(vt[1].cross(vt[2])),
			d.dot(vt[2].cross(vt[0])),
			d.dot(vt[0].cross(vt[1]))
		};

		// count signs
		int nInter = 0;
		int nPos = 0, nNeg = 0;
		for (int i = 0; i < 3; ++i)
		{
			if (sv[i] == 0.) ++nInter;
			else if (sv[i] > 0.) ++nPos;
			else if (sv[i] < 0.) ++nNeg;
		}

		if (nPos > 0 && nNeg > 0) // mixed
		{
			return 0.; //outside
		}
				
		if (nInter > 1)
		{
			colinear = true;
			return 0.; // intersects two vertices, change Q
		}

		if (nInter == 1) { // intersects a shared edge
			return nPos > 0 ? 0.5: -0.5;
		}
		
		return mth::sgn(sv[0]);
}

// Count ray crossings
double Mesh::Submesh::crossings(const pnt3 &P)
{
	double nCrossings = 0; // initialize
	if(numTriang() == 0) return 0;
	
	const int maxAttempts = 5000;

	// find ray point Q
	bool colinear = false;
	for (int attempt = 0; attempt < maxAttempts; ++attempt)
	{
		int it = static_cast<double>(_iCoord.size())*mth::random();
		auto& t = _iCoord[it]; // random triangle
		pnt3 p[3] = {_mesh->_coord[t._i], _mesh->_coord[t._j], _mesh->_coord[t._k]};
		double u = mth::random(), v = mth::random();
		if (u + v > 1.) { u = 1. - u; v = 1. - v;}
		pnt3 Q = p[0] + u*(p[1] - p[0]) + v*(p[2] - p[0]); // random point in triangle
		if((Q - P).len() < _mesh->tol) continue;
	
		Ray ray(P, Q);
		colinear = false;
		if (_zone) // use BVH
		{
			nCrossings = _zone->crossings(ray, colinear);
		}
		else
		{
			nCrossings = 0.;
			for (auto& tri: _iCoord)
			{
				nCrossings += _mesh->crossings(ray, tri, colinear);
				if (colinear) break;
			}
		}
		if (!colinear) break;
	}
	return nCrossings;
}

// Count ray crossings
double Mesh::Submesh::crossings(const Ray& ray, bool &colinear)
{
	double nCrossings = 0; // initialize

	for (auto& tri: _iCoord )
	{
		nCrossings += _mesh->crossings(ray, tri, colinear);
		if (colinear) return 0;
	}
	return nCrossings;
}

// Collect triangles into contiguous storage
void Mesh::Submesh::Zone::collectTris(std::vector<TriData>& tris)
{
	_begin = tris.size();
	for (int iTri: _iTris)
	{
		tris.push_back(_submesh->_mesh->makeTriData(_submesh->_iCoord[iTri]));
	}
	_end = tris.size();
	for (auto& sz: _subzones)
	{
		if (sz) sz->collectTris(tris);
	}
}

// Count ray crossings
double Mesh::Submesh::Zone::crossings(const Ray &ray, bool &colinear)
{
	// slab test against the loose box, using the precomputed inverse direction
	double t0 = 0., t1 = std::numeric_limits<double>::infinity();
	for (int i = 0; i < 3; ++i)
	{
		const double Pi = ray.P(i);
		if (ray.parallel[i])
		{
			if (Pi < _boxMin(i) || Pi > _boxMax(i)) return 0; // outside slab
			continue;
		}
		double ta = (_boxMin(i) - Pi)*ray.invD[i];
		double tb = (_boxMax(i) - Pi)*ray.invD[i];
		if (ta > tb) std::swap(ta, tb);
		t0 = std::max(t0, ta);
		t1 = std::min(t1, tb);
		if (t0 > t1) return 0; // misses box
	}

	// Ray penetrates box; check triangles
	double s = 0;
	const TriData* td = _submesh->_triData.data();
	for (std::size_t i = _begin; i < _end; ++i)
	{
		s += Mesh::crossings(ray, td[i], colinear);
		if (colinear) return 0;
	}

	for (auto& sz: _subzones)
	{
		if (sz) s += sz->crossings(ray, colinear);
		if (colinear) return 0;
	}
	return s;
}

// single (closed) submesh
const bool Mesh::Submesh::isIn(const pnt3 &P)
{
	return crossings(P) != 0.;
}

// all submeshes
const bool Mesh::isIn(const pnt3 &P)
{
	double nCrossings = 0; // initialize
	for(auto& sm: _submesh)
	{
		nCrossings += sm.second->crossings(P);
	}
	return nCrossings != 0.;
}

const bool Mesh::isIn(const pnt3 &P, const std::vector<std::string>& submeshNames)
{
	double nCrossings = 0; // initialize
	for(auto& name: submeshNames)
	{
		if (_submesh.contains(name))
			nCrossings += _submesh[name]->crossings(P);
	}
	return nCrossings != 0.;
}

Mesh::Submesh::Zone::Zone(Range range, Submesh* submesh):_range(range), _submesh(submesh)
{
	const vtr3 diag = _range.diag();
	_boxMin = _range.min() - (kExpand - 1.)/2.*diag;
	_boxMax = _boxMin + kExpand*diag;
}

// build octree for a submesh
void Mesh::Submesh::buildZones()
{
	vtr3 diag = _mesh->_range.diag();
	for (int i: {0, 1, 2})
	{
		if (_mesh->_range.diag()(i) < _mesh->tol) return; // TODO: quadtree
	}
	_zone = std::make_unique<Zone>(_mesh->_range, this);
	auto iTris = std::vector<int>(_iCoord.size());
	std::iota(iTris.begin(), iTris.end(), 0);
	_zone->build(iTris);
	_triData.clear();
	_triData.reserve(_iCoord.size());
	_zone->collectTris(_triData);
}

// build octree for all submeshes
void Mesh::buildZones()
{
	tol = _range.diag().len()/1.e12; // initialize tolerance
	for (auto& sm: _submesh)
	{
		sm.second->buildZones();
	}
}


void Mesh::Submesh::Zone::build(const std::vector<int>& iTris)
{
	vtr3 subDiag = _range.diag()/2;
	if ((iTris.size() <= minTris) || (subDiag.len() < Zone::minDiag)) // preset resolution
	{
		_iTris = iTris;
		return;
	}
	const auto& verts = _submesh->_mesh->_coord;
	const auto& tris = _submesh->_iCoord;
	std::vector<int> subTris[8]{};
	for (auto iTri: iTris)
	{
		const auto& tri = tris[iTri];
		pnt3 V[3] = {verts[tri._i], verts[tri._j], verts[tri._k]};
		
		auto& C = _range._min;
		vtr3 dr =((V[0] - C) + (V[1] - C) + (V[2] - C))/3.;
		int i = 2.*dr(0)/_range.diag()(0) > 1. ? 1 : 0;
		int j = 2.*dr(1)/_range.diag()(1) > 1. ? 1 : 0;
		int k = 2.*dr(2)/_range.diag()(2) > 1. ? 1 : 0;
		int iZone = 4*i + 2*j + k;
		
		pnt3 boxCenter = C + vtr3((i + 0.5)*subDiag(0), (j + 0.5)*subDiag(1), (k + 0.5)*subDiag(2));
		vtr3 boxDiag = kExpand*subDiag;
		gfrm3 box(boxCenter, boxDiag, idx3::Imid);
		
		if(box.isIn(V[0])&&box.isIn(V[1])&&box.isIn(V[2]))
			subTris[iZone].push_back(iTri);// insert in subzone
		else
			_iTris.push_back(iTri); // insert in this zone
	}
	for (int iZone = 0; iZone < 8; ++iZone) // now distribute tris
	{
		auto& zt = subTris[iZone];
		if (zt.size() > 0)
		{
			if (!_subzones[iZone])
			{
				int i = iZone/4;
				int j = (iZone - 4*i)/2;
				int k = iZone - 4*i - 2*j;
				auto C = _range.min() + vtr3(i*subDiag(0), j*subDiag(1), k*subDiag(2));
				_subzones[iZone] = std::make_unique<Zone>(Range(C, subDiag), _submesh);
			}
			_subzones[iZone]->build(zt);
		}
	}
}

std::size_t Mesh::numTriang() const
{
	double nTris = 0; // initialize
	for(auto& sm: _submesh)
	{
		nTris += sm.second->numTriang();
		
	}
	return nTris;
}

void Mesh::Submesh::operator*=(const atr3 &T)
{
	_T*=T;
}

void Mesh::Submesh::operator/=(const atr3 &T)
{
	for (auto& iNorms: _iNormal)
	{
		for (auto& p: iNorms._p)
			_mesh->_normal[p] *= T.A();
	}
	_T/=T;
}

