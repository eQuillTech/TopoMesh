//  Mesh.hpp
//  Created by Phil Ahrenkiel on 4/7/23.
//

#ifndef _MESH_
#define _MESH_

#include <queue>
#include <list>
#include <stack>
#include <map>
#include <memory>
#include <string>
#include <cmath>
#include <limits>

#include "weiss.hpp"
#include "gfrm3.hpp"

//Wavefront vertex assignment
struct WFTIndex
{
	union
	{
		struct
		{
			long _iPos,_iNorm,_iTex;
		};
		long _p[3]; //array representation
	};
	WFTIndex(){}
	WFTIndex(const long iPos,const long iNorm,const long iTex):
		_iPos(iPos),_iNorm(iNorm),_iTex(iTex){}
	bool operator==(const WFTIndex &rhs) const
	{
		return ((_p[0]==rhs._p[0])&&(_p[1]==rhs._p[1])&&(_p[2]==rhs._p[2]));
	}
};

typedef std::vector<WFTIndex> WFTIndexVector;
std::size_t findIndexOrPushVertex(WFTIndexVector &wftIndexVector,const WFTIndex &wftIndex);

struct TriIndex
{
	union
	{
		struct
		{
			long _i,_j,_k;
		};
		long _p[3]; //array representation
	};
	TriIndex(){}
	TriIndex(const long i,const long j,const long k):_i(i),_j(j),_k(k){}
	TriIndex(const size_t index[3]):_i(index[0]),_j(index[1]),_k(index[2]){}
	bool operator==(const TriIndex &rhs) const
	{
		return ((_p[0]==rhs._p[0])&&(_p[1]==rhs._p[1])&&(_p[2]==rhs._p[2]));
	}
};


//
typedef std::vector<TriIndex> TriIndexVector;


//
struct Mesh
{
public:
		
	struct Range
	{
		pnt3 _min;
		pnt3 _max;
	 
		Range(){init();}
		Range(const pnt3& C, const vtr3& diag):_min(C), _max(C + diag) {}
		Range(const gfrm3& f):_min(f.corner000()), _max(f.corner111()) {}
		void init(){_min=pnt3(1.e12,1.e12,1.e12);_max=pnt3(-1.e12,-1.e12,-1.e12);}

		pnt3 &min(){return _min;}
		pnt3 const &min() const{return _min;}

		pnt3 &max(){return _max;}
		pnt3 const &max() const{return _max;}

		double &min(const uint32_t i){return _min(i);}
		double const &min(const uint32_t i) const{return _min(i);}

		double &max(const uint32_t i){return _max(i);}
		double const &max(const uint32_t i) const{return _max(i);}

		vtr3 diag() const{return _max-_min;}
		pnt3 center() const{return _min+0.5*diag();}

		operator gfrm3() const{return gfrm3(center(),diag());}
		double const extent(const uint32_t i) const{return _max(i)-_min(i);}

		bool isIn(const pnt3 &P);
		
		void expand(const pnt3 &P)
		{
		 for(uint32_t i=0;i<3;++i)
		 {
			 if(P(i)<_min(i))
			 {
				 _min(i)=P(i);
			 }
			 if(P(i)>_max(i))
			 {
				 _max(i)=P(i);
			 }
		 }
		}
	} _range;
	
	// Per-triangle constants for the ray test: vertex positions, plane normal n and offset g (n.x = g)
	struct TriData
	{
		pnt3 p[3];
		vtr3 n;
		double g;
	};

	// Pre-calc ray data (P toward Q)
	struct Ray
	{
		pnt3 P;
		vtr3 d;            // Q - P
		double invD[3];    // 1/d(i); unused if parallel[i]
		bool parallel[3];  // ray is parallel to the slab normal to axis i

		Ray(const pnt3 &P_, const pnt3 &Q):P(P_),d(Q - P_)
		{
			const double dTol = 1.e-12*d.len();
			for (int i = 0; i < 3; ++i)
			{
				parallel[i] = std::abs(d(i)) <= dTol;
				invD[i] = parallel[i] ? 0. : 1./d(i);
			}
		}
	};

	struct Submesh
	{
	public:
		struct Zone
		{
			Range _range;
			pnt3 _boxMin, _boxMax; // loose box used for ray culling
			std::vector<int> _iTris{}; // indices of enclosed triangles
			std::size_t _begin = 0, _end = 0; // this zone's triangles in Submesh::_triData
			std::unique_ptr<Zone> _subzones[8]{}; // owned; null if empty
			Submesh* _submesh;
			
			inline static const double kExpand = 1.5; // seems fastest
			inline static const double minDiag = 1.; // resolution
			inline static const std::size_t minTris = 8;
			
			Zone(Range range, Submesh* submesh);
			void build(const std::vector<int>& tris);
			void collectTris(std::vector<TriData>& tris); // copy triangle data
			double crossings(pnt3 P);// top-level call
			double crossings(const Ray &ray, bool &colinear);
			
		};
		std::unique_ptr<Zone> _zone; // null until buildZones
		
	private:
		Mesh* _mesh;
		
	public:
		// Per-triangle indices into Mesh::_coord, _normal and _tex.
		// Invariant: _iNormal and _iTex are each either empty (attribute absent)
		// or exactly as long as _iCoord (entry k belongs to triangle k).
		TriIndexVector _iCoord{};
		TriIndexVector _iNormal{};
		TriIndexVector _iTex{};
		bool hasNormals() const { return !_iNormal.empty(); }
		bool hasTex() const { return !_iTex.empty(); }
		std::vector<TriData> _triData{}; // contiguous, in zone order (valid after buildZones)

		atr3 _T;

		Submesh(Mesh* m) { _mesh = m; }
		std::size_t numTriang() const{return _iCoord.size();}

		void operator*=(const atr3 &T);
		void operator/=(const atr3 &T);

		void buildZones();
		const bool isIn(const pnt3 &P);
		
		double crossings(const pnt3 &P);
		double crossings(const Ray& ray, bool &colinear);
	};
	
	std::map<std::string,std::unique_ptr<Submesh>> _submesh; // owned
	Submesh* _currentSubmesh = nullptr; // non-owning; points into _submesh
	
	double tol = 1.e-12; // update for range
	std::vector<pnt3> _coord{};
	std::vector<vtr3> _normal{};
	std::vector<pnt2> _tex{};

	Mesh();
	~Mesh();
	void clear();

	// Read a Wavefront .obj file (geometry only; textures and .mtl files are ignored).
	// Faces with more than 3 vertices are fan-triangulated. Each "usemtl" name becomes a submesh.
	// Returns false (leaving the mesh empty) if the file cannot be opened or parsed.
	bool read(const std::string &sPath);

	std::size_t numVertex() const{return _coord.size();}
	std::size_t numTriang() const;

	void operator*=(const trf3 &T){operator*=(atr3(T));}
	void operator*=(const atr3 &T);
	
	void operator/=(const trf3 &T){operator/=(atr3(T));}
	void operator/=(const atr3 &T);
	
	static bool _showData;
	void findRange();
	void buildZones();
	pnt3 center(){return _range.min()+0.5*(_range.max()-_range.min());}
	double size(std::size_t iDim){return _range.max()(iDim)-_range.min()(iDim);}
	
	TriData makeTriData(const TriIndex &t) const;
	double crossings(const Ray &ray, TriIndex t, bool &colinear);
	//static double crossings(const pnt3 &P, const pnt3 &Q, const TriData &t, bool &colinear);
	static double crossings(const Ray &ray, const TriData &t, bool &colinear);
	static double crossings(const pnt3 &P, const vtr3 &d, const TriData &t, bool &colinear); // core test

	const bool isIn(const pnt3 &P);
	const bool isIn(const pnt3 &P, const std::vector<std::string>& submeshNames);

};

#endif // !_MESH_
