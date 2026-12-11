/*
===========================================================================
Rigid body physics of the things - Jolt Physics behind the small C face of md_physics.h (DH 2026-12-10)

The map: every solid brush of the world model becomes a convex hull (the corners where three of its planes meet and
that lie inside all the others), all of them one static compound body. Inline models (lifts, doors) the same, one
kinematic body each, moved where the game puts them. A box body's place is the middle of its box; the entity's origin
is worked out from it and its turn (a crate's model stands on its origin, so its box sits above the origin).

Runs on the game's thread (one job system without threads): it is small - tens of crates, not thousands.
===========================================================================
*/
#include "md_physics.h"

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/IssueReporting.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <vector>

namespace
{
	constexpr float U2M = 0.0254f; // a game unit (an inch) in metres
	constexpr float M2U = 1.0f / U2M;
	constexpr float D2R = 3.14159265358979323846f / 180.0f;
	constexpr int MAX_ENTS = 4096; // (MAX_GENTITIES in SP and MP)
	constexpr int MAX_CONTACTS = 256;
	constexpr JPH::ObjectLayer LAYER_STATIC = 0;
	constexpr JPH::ObjectLayer LAYER_MOVING = 1;

	const mdPhysImport_t* s_imp = nullptr;

	void Say(const char* fmt, ...)
	{
		char text[1024];
		va_list args;
		va_start(args, fmt);
		vsnprintf(text, sizeof text, fmt, args);
		va_end(args);
		if (s_imp && s_imp->Print)
		{
			s_imp->Print(text);
		}
	}

	void JoltTrace(const char* fmt, ...)
	{
		char text[1024];
		va_list args;
		va_start(args, fmt);
		vsnprintf(text, sizeof text, fmt, args);
		va_end(args);
		Say("Jolt: %s\n", text);
	}

	class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface
	{
	public:
		JPH::uint GetNumBroadPhaseLayers() const override { return 2; }
		JPH::BroadPhaseLayer GetBroadPhaseLayer(const JPH::ObjectLayer layer) const override
		{
			return JPH::BroadPhaseLayer(layer == LAYER_STATIC ? 0 : 1);
		}
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
		const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const override { return "layer"; }
#endif
	};

	class ObjectVsBroadPhase final : public JPH::ObjectVsBroadPhaseLayerFilter
	{
	public:
		bool ShouldCollide(const JPH::ObjectLayer layer, const JPH::BroadPhaseLayer bp) const override
		{
			return layer == LAYER_MOVING ? true : bp == JPH::BroadPhaseLayer(1);
		}
	};

	class ObjectPairs final : public JPH::ObjectLayerPairFilter
	{
	public:
		bool ShouldCollide(const JPH::ObjectLayer a, const JPH::ObjectLayer b) const override
		{
			return a == LAYER_MOVING || b == LAYER_MOVING;
		}
	};

	int EntOf(const JPH::Body& body)
	{
		const JPH::uint64 data = body.GetUserData();
		return data == 0 ? MDP_WORLD : static_cast<int>(data) - 16;
	}

	std::mutex s_contactLock;
	std::vector<mdPhysContact_t> s_contacts;

	bool InnerEdgeContact(const JPH::Body& one, const JPH::Body& two, JPH::RVec3Arg base, const JPH::CollideShapeResult& hit);

	// the hits: every contact that begins, with how fast the two came together there
	class Contacts final : public JPH::ContactListener
	{
	public:
		JPH::ValidateResult OnContactValidate(const JPH::Body& one, const JPH::Body& two, const JPH::RVec3Arg base,
			const JPH::CollideShapeResult& hit) override
		{
			return InnerEdgeContact(one, two, base, hit) ? JPH::ValidateResult::RejectContact : JPH::ValidateResult::AcceptContact;
		}

		void OnContactAdded(const JPH::Body& a, const JPH::Body& b, const JPH::ContactManifold& manifold, JPH::ContactSettings&) override
		{
			if (a.IsStatic() && b.IsStatic() || manifold.mRelativeContactPointsOn1.empty())
			{
				return;
			}
			const JPH::RVec3 point = manifold.GetWorldSpaceContactPointOn1(0);
			const JPH::Vec3 normal = manifold.mWorldSpaceNormal;
			const float towardsB = a.GetPointVelocity(point).Dot(normal); // (A's own speed at B, B's own at A)
			const float towardsA = -b.GetPointVelocity(point).Dot(normal);
			const float speed = (towardsB + towardsA) * M2U;
			if (speed <= 1.0f)
			{
				return;
			}
			mdPhysContact_t c = {};
			c.entA = EntOf(a);
			c.entB = EntOf(b);
			c.speed = speed;
			c.lead = towardsA > towardsB ? 1 : 0;
			for (int i = 0; i < 3; i++)
			{
				c.point[i] = static_cast<float>(point[i]) * M2U;
				c.normal[i] = normal[i];
			}
			std::lock_guard<std::mutex> lock(s_contactLock);
			if (s_contacts.size() < MAX_CONTACTS)
			{
				s_contacts.push_back(c);
			}
		}

		// A contact that goes on rests: it does not bounce, only a new one does. (Jolt deciding on a bounce takes back the push
		// the step's forces gave, not the turn: the weight of one who stood off a crate's middle turned its corner under him
		// into the floor faster than the bounce limit every step, the corner bounced and the crate tipped up at the side he
		// stood on, 2 degrees a second, into his feet - DH 2026-12-11: "die kiste shaked auch wenn ich so auf ihr stehe".)
		void OnContactPersisted(const JPH::Body&, const JPH::Body&, const JPH::ContactManifold&, JPH::ContactSettings& settings) override
		{
			settings.mCombinedRestitution = 0.0f;
		}
	};

	// the map as read from its .bsp
	struct BspPlane
	{
		double normal[3];
		double dist;
	};
	struct BspBrush
	{
		int firstSide, numSides, contents;
	};
	struct BspModel
	{
		int firstBrush, numBrushes;
		int firstSurface, numSurfaces;
	};
	struct BspPatch // a curved surface of the map (round pillars, arches, pipes): not a brush, its control grid
	{
		int surface; // (its number: the model it belongs to has it among its surfaces)
		int width, height; // control points across / up, each odd
		std::vector<double> points; // x y z of each, row by row
	};

	struct Body
	{
		JPH::BodyID id;
		JPH::Vec3 local; // where the body's place (the middle of its box) is from the entity's origin, unturned, in units
		JPH::Quat look; // how the entity was drawn when the body was made unturned (a crate the map turned by its yaw)
		bool dynamic;
		float mass; // (a box: what it weighs)
		float half[3]; // a box: half its length, width, height, in units (0: no box - a brush model)
	};

	bool s_started = false;
	JPH::TempAllocatorImpl* s_temp = nullptr;
	JPH::JobSystemSingleThreaded* s_jobs = nullptr;
	JPH::PhysicsSystem* s_system = nullptr;
	BroadPhaseLayers s_bpLayers;
	ObjectVsBroadPhase s_objVsBp;
	ObjectPairs s_objPairs;
	Contacts s_contactListener;
	Body s_bodies[MAX_ENTS];
	JPH::BodyID s_mapBody; // the world's brushes
	JPH::BodyID s_curveBody; // its curved surfaces
	std::vector<BspPlane> s_planes;
	std::vector<int> s_sidePlanes; // by brush side: its plane
	std::vector<BspBrush> s_brushes;
	std::vector<BspModel> s_models;
	std::vector<BspPatch> s_patches; // the solid ones
	int s_solidContents = 0;

	JPH::BodyInterface& Bodies()
	{
		return s_system->GetBodyInterface();
	}

	bool Valid(const int ent)
	{
		return s_system && ent >= 0 && ent < MAX_ENTS && !s_bodies[ent].id.IsInvalid();
	}

	// the game's angles (pitch, yaw, roll) as a turn
	JPH::Quat TurnOf(const float* angles)
	{
		if (!angles)
		{
			return JPH::Quat::sIdentity();
		}
		const float sp = sinf(angles[0] * D2R), cp = cosf(angles[0] * D2R);
		const float sy = sinf(angles[1] * D2R), cy = cosf(angles[1] * D2R);
		const float sr = sinf(angles[2] * D2R), cr = cosf(angles[2] * D2R);
		const JPH::Vec3 forward(cp * cy, cp * sy, -sp);
		const JPH::Vec3 left(sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp);
		const JPH::Vec3 up(cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp);
		const JPH::Mat44 m(JPH::Vec4(forward, 0.0f), JPH::Vec4(left, 0.0f), JPH::Vec4(up, 0.0f), JPH::Vec4(0.0f, 0.0f, 0.0f, 1.0f));
		return m.GetQuaternion().Normalized();
	}

	// ... and back
	void AnglesOf(const JPH::Quat& turn, float* angles)
	{
		const JPH::Mat44 m = JPH::Mat44::sRotation(turn);
		const JPH::Vec3 forward = m.GetAxisX(), left = m.GetAxisY(), up = m.GetAxisZ();
		const float level = sqrtf(forward.GetX() * forward.GetX() + forward.GetY() * forward.GetY());
		angles[0] = atan2f(-forward.GetZ(), level) / D2R;
		if (level > 1.0e-4f)
		{
			angles[1] = atan2f(forward.GetY(), forward.GetX()) / D2R;
			angles[2] = atan2f(left.GetZ(), up.GetZ()) / D2R;
		}
		else
		{
			angles[1] = atan2f(-left.GetX(), left.GetY()) / D2R; // (straight up or down: the roll is in the yaw)
			angles[2] = 0.0f;
		}
	}

	JPH::Vec3 Metres(const float* v)
	{
		return JPH::Vec3(v[0] * U2M, v[1] * U2M, v[2] * U2M);
	}

	// a face of a brush as a corner list (units)
	struct FacePoint
	{
		double v[3];
	};

	// a square on 'plane' far bigger than any map (the map compiler's start of a face)
	void FaceSquare(const BspPlane& plane, std::vector<FacePoint>& face)
	{
		const double* n = plane.normal;
		int axis = 0;
		for (int i = 1; i < 3; i++)
		{
			if (fabs(n[i]) > fabs(n[axis]))
			{
				axis = i;
			}
		}
		double up[3] = { 0.0, 0.0, 0.0 };
		up[axis == 2 ? 0 : 2] = 1.0;
		const double along = up[0] * n[0] + up[1] * n[1] + up[2] * n[2];
		for (int i = 0; i < 3; i++)
		{
			up[i] -= along * n[i];
		}
		const double length = sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
		const double big = 262144.0;
		double right[3] = { up[1] * n[2] - up[2] * n[1], up[2] * n[0] - up[0] * n[2], up[0] * n[1] - up[1] * n[0] };
		for (int i = 0; i < 3; i++)
		{
			up[i] *= big / length;
			right[i] *= big / length;
		}
		face.resize(4);
		for (int i = 0; i < 3; i++)
		{
			const double middle = n[i] * plane.dist;
			face[0].v[i] = middle - right[i] + up[i];
			face[1].v[i] = middle + right[i] + up[i];
			face[2].v[i] = middle + right[i] - up[i];
			face[3].v[i] = middle - right[i] - up[i];
		}
	}

	// what of 'face' is behind 'plane': cut exactly, a thousandth of a unit beyond it - the face never loses any of the
	// brush and reaches no further than that (a give of its own would let corners slide far along nearly flat edges)
	void CutFace(const std::vector<FacePoint>& face, const BspPlane& plane, std::vector<FacePoint>& out)
	{
		out.clear();
		const double* n = plane.normal;
		const size_t count = face.size();
		for (size_t k = 0; k < count; k++)
		{
			const FacePoint& a = face[k];
			const FacePoint& b = face[(k + 1) % count];
			const double da = n[0] * a.v[0] + n[1] * a.v[1] + n[2] * a.v[2] - plane.dist - 0.001;
			const double db = n[0] * b.v[0] + n[1] * b.v[1] + n[2] * b.v[2] - plane.dist - 0.001;
			if (da <= 0.0)
			{
				out.push_back(a);
			}
			if ((da <= 0.0) != (db <= 0.0))
			{
				const double f = da / (da - db);
				FacePoint cut;
				for (int i = 0; i < 3; i++)
				{
					cut.v[i] = a.v[i] + f * (b.v[i] - a.v[i]);
				}
				out.push_back(cut);
			}
		}
	}

	// the corners of a brush: each side's face - a big square on its plane cut by all the other sides, as the map compiler
	// makes them - and the points they share. (Every three sides met and tested against all the others, with a give of
	// 0.05 units, was n^4 - on maps with many-sided brushes most of the load - and let corners of slivers stick out.)
	bool BrushCorners(const BspBrush& brush, JPH::Array<JPH::Vec3>& corners)
	{
		corners.clear();
		const int n = brush.numSides;
		if (n < 4 || n > 64 || brush.firstSide < 0 || brush.firstSide + n > static_cast<int>(s_sidePlanes.size()))
		{
			return false;
		}
		const BspPlane* planes[64];
		for (int s = 0; s < n; s++)
		{
			const int p = s_sidePlanes[brush.firstSide + s];
			if (p < 0 || p >= static_cast<int>(s_planes.size()))
			{
				return false;
			}
			planes[s] = &s_planes[p];
		}
		std::vector<double> found; // (x y z, units)
		std::vector<FacePoint> face, cut;
		for (int i = 0; i < n; i++)
		{
			FaceSquare(*planes[i], face);
			for (int j = 0; j < n && face.size() >= 3; j++)
			{
				if (j != i)
				{
					CutFace(face, *planes[j], cut);
					face.swap(cut);
				}
			}
			if (face.size() < 3)
			{
				continue;
			}
			for (const FacePoint& p : face)
			{
				bool known = false;
				for (size_t f = 0; f + 2 < found.size() && !known; f += 3)
				{
					if (fabs(found[f] - p.v[0]) < 0.05 && fabs(found[f + 1] - p.v[1]) < 0.05 && fabs(found[f + 2] - p.v[2]) < 0.05)
					{
						known = true;
					}
				}
				if (!known)
				{
					found.push_back(p.v[0]);
					found.push_back(p.v[1]);
					found.push_back(p.v[2]);
				}
			}
		}
		if (found.size() < 12)
		{
			return false;
		}
		for (size_t f = 0; f + 2 < found.size(); f += 3)
		{
			corners.push_back(JPH::Vec3(static_cast<float>(found[f] * U2M), static_cast<float>(found[f + 1] * U2M),
				static_cast<float>(found[f + 2] * U2M)));
		}
		return true;
	}

	// a brush that is an upright box (six sides square to the axes - most of a map): its middle and half size in metres.
	// A box shape is the same as the hull of its corners and is made at once
	bool BrushBox(const BspBrush& brush, JPH::Vec3& middle, JPH::Vec3& half)
	{
		if (brush.numSides != 6 || brush.firstSide < 0 || brush.firstSide + 6 > static_cast<int>(s_sidePlanes.size()))
		{
			return false;
		}
		double lo[3] = { 0.0, 0.0, 0.0 }, hi[3] = { 0.0, 0.0, 0.0 };
		int have = 0;
		for (int s = 0; s < 6; s++)
		{
			const int p = s_sidePlanes[brush.firstSide + s];
			if (p < 0 || p >= static_cast<int>(s_planes.size()))
			{
				return false;
			}
			const BspPlane& plane = s_planes[p];
			int axis = -1;
			for (int i = 0; i < 3; i++)
			{
				if (fabs(fabs(plane.normal[i]) - 1.0) < 1.0e-9 && fabs(plane.normal[(i + 1) % 3]) < 1.0e-9
					&& fabs(plane.normal[(i + 2) % 3]) < 1.0e-9)
				{
					axis = i;
				}
			}
			if (axis < 0)
			{
				return false;
			}
			const int bit = plane.normal[axis] > 0.0 ? 1 << (axis * 2 + 1) : 1 << axis * 2;
			if (have & bit)
			{
				return false; // (two sides the same way)
			}
			have |= bit;
			if (plane.normal[axis] > 0.0)
			{
				hi[axis] = plane.dist;
			}
			else
			{
				lo[axis] = -plane.dist;
			}
		}
		if (have != 63 || hi[0] <= lo[0] || hi[1] <= lo[1] || hi[2] <= lo[2])
		{
			return false;
		}
		middle = JPH::Vec3(static_cast<float>((lo[0] + hi[0]) * 0.5 * U2M), static_cast<float>((lo[1] + hi[1]) * 0.5 * U2M),
			static_cast<float>((lo[2] + hi[2]) * 0.5 * U2M));
		half = JPH::Vec3(static_cast<float>((hi[0] - lo[0]) * 0.5 * U2M), static_cast<float>((hi[1] - lo[1]) * 0.5 * U2M),
			static_cast<float>((hi[2] - lo[2]) * 0.5 * U2M));
		return true;
	}

	// how many steps a quadratic piece of a curved surface is cut into, from its bend (|a - 2b + c| of its three control
	// points): a chord of a piece cut in n is at most bend / (4 n^2) from the curve - here within about a unit
	int CurveSteps(const double bend)
	{
		const int steps = static_cast<int>(ceil(sqrt(bend / 4.0)));
		return steps < 1 ? 1 : steps > 16 ? 16 : steps;
	}

	// a curved surface as triangles, each way round: the game's own collision has it solid from both sides (a thin
	// slab, cm_patch "add opposite plane"), Jolt has a triangle solid from its front only
	void PatchTriangles(const BspPatch& p, JPH::VertexList& verts, JPH::IndexedTriangleList& front,
		JPH::IndexedTriangleList& back)
	{
		auto at = [&](const int col, const int row) { return &p.points[(row * p.width + col) * 3]; };
		auto bend = [](const double* a, const double* b, const double* c)
		{
			const double x = a[0] - 2.0 * b[0] + c[0], y = a[1] - 2.0 * b[1] + c[1], z = a[2] - 2.0 * b[2] + c[2];
			return sqrt(x * x + y * y + z * z);
		};
		double most_across = 0.0, most_up = 0.0;
		for (int row = 0; row < p.height; row++)
		{
			for (int col = 0; col + 2 < p.width; col += 2)
			{
				const double b = bend(at(col, row), at(col + 1, row), at(col + 2, row));
				most_across = b > most_across ? b : most_across;
			}
		}
		for (int col = 0; col < p.width; col++)
		{
			for (int row = 0; row + 2 < p.height; row += 2)
			{
				const double b = bend(at(col, row), at(col, row + 1), at(col, row + 2));
				most_up = b > most_up ? b : most_up;
			}
		}
		const int steps_across = CurveSteps(most_across), steps_up = CurveSteps(most_up);
		const int pieces_across = (p.width - 1) / 2, pieces_up = (p.height - 1) / 2;
		const int cols = pieces_across * steps_across + 1, rows = pieces_up * steps_up + 1;
		const JPH::uint32 first = static_cast<JPH::uint32>(verts.size());
		for (int j = 0; j < rows; j++)
		{
			const int piece_up = j / steps_up < pieces_up ? j / steps_up : pieces_up - 1;
			const double v = static_cast<double>(j - piece_up * steps_up) / steps_up;
			const double wv[3] = { (1.0 - v) * (1.0 - v), 2.0 * v * (1.0 - v), v * v };
			for (int i = 0; i < cols; i++)
			{
				const int piece_across = i / steps_across < pieces_across ? i / steps_across : pieces_across - 1;
				const double u = static_cast<double>(i - piece_across * steps_across) / steps_across;
				const double wu[3] = { (1.0 - u) * (1.0 - u), 2.0 * u * (1.0 - u), u * u };
				double point[3] = { 0.0, 0.0, 0.0 };
				for (int a = 0; a < 3; a++)
				{
					for (int b = 0; b < 3; b++)
					{
						const double* q = at(piece_across * 2 + a, piece_up * 2 + b);
						const double w = wu[a] * wv[b];
						point[0] += w * q[0];
						point[1] += w * q[1];
						point[2] += w * q[2];
					}
				}
				verts.push_back(JPH::Float3(static_cast<float>(point[0] * U2M), static_cast<float>(point[1] * U2M),
					static_cast<float>(point[2] * U2M)));
			}
		}
		for (int j = 0; j + 1 < rows; j++)
		{
			for (int i = 0; i + 1 < cols; i++)
			{
				const JPH::uint32 a = first + j * cols + i, b = a + 1, c = a + cols, d = c + 1;
				front.push_back(JPH::IndexedTriangle(a, b, d));
				front.push_back(JPH::IndexedTriangle(a, d, c));
				back.push_back(JPH::IndexedTriangle(a, d, b));
				back.push_back(JPH::IndexedTriangle(a, c, d));
			}
		}
	}

	// the solid curved surfaces of model 'model' into 'compound', a lot of whole surfaces at a time as two meshes (one for
	// each side); how many. (A part of a shape is known by 32 bits - which part of the compound, which triangle of its
	// mesh: one mesh with every curve of a big map took too many with its brushes, the map was not made - t3_bounty.)
	int AddModelPatches(const int model, JPH::StaticCompoundShapeSettings& compound)
	{
		const size_t lot = 1024; // triangles a side
		const BspModel& m = s_models[model];
		JPH::VertexList verts;
		JPH::IndexedTriangleList front, back;
		int taken = 0;
		auto add = [&]()
		{
			for (const JPH::IndexedTriangleList* side : { &front, &back })
			{
				JPH::MeshShapeSettings mesh(verts, *side);
				JPH::ShapeSettings::ShapeResult made = mesh.Create();
				if (made.HasError())
				{
					Say("^3physics: model %d curves: %s\n", model, made.GetError().c_str());
					break;
				}
				compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), made.Get());
			}
			verts.clear();
			front.clear();
			back.clear();
		};
		for (const BspPatch& p : s_patches)
		{
			if (p.surface >= m.firstSurface && p.surface < m.firstSurface + m.numSurfaces)
			{
				PatchTriangles(p, verts, front, back);
				taken++;
				if (front.size() >= lot)
				{
					add();
				}
			}
		}
		if (!front.empty())
		{
			add();
		}
		return taken;
	}

	// the solid brushes and curved surfaces of model 'model' as one shape (nullptr: none of them could be made); 'curves'
	// 0: the brushes alone
	JPH::RefConst<JPH::Shape> ModelShape(const int model, int* taken, int* curves)
	{
		*taken = 0;
		if (curves)
		{
			*curves = 0;
		}
		if (model < 0 || model >= static_cast<int>(s_models.size()))
		{
			return nullptr;
		}
		JPH::StaticCompoundShapeSettings compound;
		JPH::Array<JPH::Vec3> corners;
		const BspModel& m = s_models[model];
		for (int b = m.firstBrush; b < m.firstBrush + m.numBrushes && b < static_cast<int>(s_brushes.size()); b++)
		{
			if (b < 0 || !(s_brushes[b].contents & s_solidContents))
			{
				continue;
			}
			// (each part knows its brush: InnerEdgeContact)
			const JPH::uint32 tag = static_cast<JPH::uint32>(b + 1);
			JPH::Vec3 middle, half;
			if (BrushBox(s_brushes[b], middle, half) && half.ReduceMin() > 0.005f)
			{
				compound.AddShape(middle, JPH::Quat::sIdentity(), new JPH::BoxShape(half, 0.005f), tag);
				(*taken)++;
				continue;
			}
			if (!BrushCorners(s_brushes[b], corners))
			{
				continue;
			}
			JPH::ConvexHullShapeSettings hull(corners, 0.005f);
			JPH::ShapeSettings::ShapeResult made = hull.Create();
			if (made.HasError())
			{
				continue;
			}
			compound.AddShape(JPH::Vec3::sZero(), JPH::Quat::sIdentity(), made.Get(), tag);
			(*taken)++;
		}
		if (curves)
		{
			*curves = AddModelPatches(model, compound);
		}
		if (compound.mSubShapes.empty())
		{
			return nullptr;
		}
		JPH::ShapeSettings::ShapeResult made = compound.Create();
		if (made.HasError())
		{
			Say("^3physics: model %d: %s\n", model, made.GetError().c_str());
			return nullptr;
		}
		return made.Get();
	}

	// the solid curved surfaces of model 'model' as a shape of their own (nullptr: none). (The world's: in one shape with
	// its brushes they would share the 32 bits that tell its parts apart with 10000 brushes and more - too few.)
	JPH::RefConst<JPH::Shape> CurveShape(const int model, int* curves)
	{
		*curves = 0;
		if (model < 0 || model >= static_cast<int>(s_models.size()))
		{
			return nullptr;
		}
		JPH::StaticCompoundShapeSettings compound;
		*curves = AddModelPatches(model, compound);
		if (compound.mSubShapes.empty())
		{
			return nullptr;
		}
		JPH::ShapeSettings::ShapeResult made = compound.Create();
		if (made.HasError())
		{
			Say("^3physics: model %d curves: %s\n", model, made.GetError().c_str());
			*curves = 0;
			return nullptr;
		}
		return made.Get();
	}

	// is 'p' (units) inside brush 'b', at least 'margin' in from its faces?
	bool InBrush(const int b, const double p[3], const double margin)
	{
		if (b < 0 || b >= static_cast<int>(s_brushes.size()) || !(s_brushes[b].contents & s_solidContents))
		{
			return false;
		}
		for (int s = s_brushes[b].firstSide; s < s_brushes[b].firstSide + s_brushes[b].numSides; s++)
		{
			const int plane = s >= 0 && s < static_cast<int>(s_sidePlanes.size()) ? s_sidePlanes[s] : -1;
			if (plane < 0 || plane >= static_cast<int>(s_planes.size()))
			{
				return false;
			}
			const BspPlane& pl = s_planes[plane];
			if (pl.normal[0] * p[0] + pl.normal[1] * p[1] + pl.normal[2] * p[2] - pl.dist > -margin)
			{
				return false;
			}
		}
		return true;
	}

	// is 'p' (units) inside a solid brush of the map body 'map', at least 'margin' in from its faces? (the brushes near it
	// as the map's own tree finds them - a big map has more than 10000)
	bool InWorldSolid(const JPH::Body& map, const double p[3], const double margin)
	{
		class Near : public JPH::TransformedShapeCollector
		{
		public:
			Near(const JPH::StaticCompoundShape* shape, const double* at, const double in) : mShape(shape), mAt(at), mIn(in) {}
			void AddHit(const JPH::TransformedShape& part) override
			{
				JPH::SubShapeID rest;
				const JPH::uint index = mShape->GetSubShapeIndexFromID(part.mSubShapeIDCreator.GetID(), rest);
				if (InBrush(static_cast<int>(mShape->GetCompoundUserData(index)) - 1, mAt, mIn)) // (0: a curved surface)
				{
					solid = true;
					ForceEarlyOut();
				}
			}
			bool solid = false;

		private:
			const JPH::StaticCompoundShape* mShape;
			const double* mAt;
			double mIn;
		};
		const JPH::StaticCompoundShape* shape = static_cast<const JPH::StaticCompoundShape*>(map.GetShape());
		const JPH::Vec3 at(static_cast<float>(p[0] * U2M), static_cast<float>(p[1] * U2M), static_cast<float>(p[2] * U2M));
		Near near(shape, p, margin);
		shape->CollectTransformedShapes(JPH::AABox(at - JPH::Vec3::sReplicate(0.001f), at + JPH::Vec3::sReplicate(0.001f)),
			JPH::Vec3(map.GetCenterOfMassPosition()), map.GetRotation(), JPH::Vec3::sOne(), JPH::SubShapeIDCreator(), near,
			JPH::ShapeFilter());
		return near.solid;
	}

	// A body against the map, at an edge where two of the map's brushes meet flush (two pieces of floor, of a wall): not a
	// real edge. A crate resting on the floor is in it by a little (the penetration slop); sliding from one piece onto the
	// next it met the next one's top edge, and that contact pushed it back and up - it tipped over on flat floor (hangar,
	// y 396: upright at 300 / s). Jolt's own remedy (mEnhancedInternalEdgeRemoval) needs the two to share their corners,
	// which brushes seldom do. So: a contact at an edge of a brush (square on none of its faces) is left out when, just
	// past one face of that edge and just in from the other, the map is solid still - the edge is inside its surface.
	bool InnerEdgeContact(const JPH::Body& one, const JPH::Body& two, const JPH::RVec3Arg base, const JPH::CollideShapeResult& hit)
	{
		(void)one;
		if (two.GetID() != s_mapBody || two.GetShape()->GetSubType() != JPH::EShapeSubType::StaticCompound)
		{
			return false; // (body 2 is the one that moves least: the map, when it is in the pair)
		}
		const JPH::StaticCompoundShape* map = static_cast<const JPH::StaticCompoundShape*>(two.GetShape());
		JPH::SubShapeID rest;
		const JPH::uint part = map->GetSubShapeIndexFromID(hit.mSubShapeID2, rest);
		const int brush = static_cast<int>(map->GetCompoundUserData(part)) - 1;
		if (brush < 0 || brush >= static_cast<int>(s_brushes.size()) || hit.mPenetrationAxis.LengthSq() < 1.0e-12f)
		{
			return false; // (a curved surface)
		}
		const JPH::Vec3 normal = -hit.mPenetrationAxis.Normalized(); // (from the map to the body)
		const JPH::RVec3 at = base + hit.mContactPointOn2;
		const double p[3] = { at.GetX() * M2U, at.GetY() * M2U, at.GetZ() * M2U };
		const BspPlane* through[8]; // the brush's faces the point is on
		int count = 0;
		for (int s = s_brushes[brush].firstSide; s < s_brushes[brush].firstSide + s_brushes[brush].numSides; s++)
		{
			const int plane = s >= 0 && s < static_cast<int>(s_sidePlanes.size()) ? s_sidePlanes[s] : -1;
			if (plane < 0 || plane >= static_cast<int>(s_planes.size()))
			{
				return false;
			}
			const BspPlane& pl = s_planes[plane];
			if (fabs(pl.normal[0] * p[0] + pl.normal[1] * p[1] + pl.normal[2] * p[2] - pl.dist) > 0.5)
			{
				continue;
			}
			if (pl.normal[0] * normal.GetX() + pl.normal[1] * normal.GetY() + pl.normal[2] * normal.GetZ() > 0.998)
			{
				return false; // square on a face: a real contact
			}
			if (count < 8)
			{
				through[count++] = &pl;
			}
		}
		for (int a = 0; a < count; a++)
		{
			for (int b = 0; b < count; b++)
			{
				if (a == b)
				{
					continue;
				}
				double q[3];
				for (int i = 0; i < 3; i++)
				{
					q[i] = p[i] + through[b]->normal[i] - through[a]->normal[i]; // (a unit past face b, a unit in from face a)
				}
				if (InWorldSolid(two, q, 0.25))
				{
					return true;
				}
			}
		}
		return false;
	}

	void RemoveBody(Body& body)
	{
		if (!body.id.IsInvalid())
		{
			Bodies().RemoveBody(body.id);
			Bodies().DestroyBody(body.id);
		}
		body.id = JPH::BodyID();
		body.dynamic = false;
	}

	JPH::RVec3 PlaceOf(const Body& body, const float* origin, const JPH::Quat& turn)
	{
		return Metres(origin) + turn * (body.local * U2M);
	}

	// the body's turn for the angles the entity is drawn with, and back
	JPH::Quat TurnFor(const Body& body, const float* angles)
	{
		return (TurnOf(angles) * body.look.Conjugated()).Normalized();
	}

	JPH::Quat DrawnOf(const Body& body, const JPH::Quat& turn)
	{
		return (turn * body.look).Normalized();
	}
}

extern "C" {

int MDP_Start(const mdPhysImport_t* imp)
{
	s_imp = imp;
	if (s_started)
	{
		return 1;
	}
	JPH::RegisterDefaultAllocator();
	JPH::Trace = JoltTrace;
	JPH::Factory::sInstance = new JPH::Factory();
	JPH::RegisterTypes();
	s_temp = new JPH::TempAllocatorImpl(16 * 1024 * 1024);
	s_jobs = new JPH::JobSystemSingleThreaded(JPH::cMaxPhysicsJobs);
	s_system = new JPH::PhysicsSystem();
	s_system->Init(MAX_ENTS + 64, 0, 16384, 8192, s_bpLayers, s_objVsBp, s_objPairs);
	s_system->SetContactListener(&s_contactListener);
	JPH::PhysicsSettings settings = s_system->GetPhysicsSettings();
	settings.mPenetrationSlop = 0.005f; // (the default 2 cm is near a game unit: a crate at rest sank that far into the floor)
	s_system->SetPhysicsSettings(settings);
	for (Body& body : s_bodies)
	{
		body.id = JPH::BodyID();
		body.look = JPH::Quat::sIdentity();
		body.dynamic = false;
	}
	s_mapBody = JPH::BodyID();
	s_curveBody = JPH::BodyID();
	s_started = true;
	return 1;
}

void MDP_Stop(void)
{
	if (!s_started)
	{
		return;
	}
	MDP_ClearAll();
	delete s_system;
	s_system = nullptr;
	delete s_jobs;
	s_jobs = nullptr;
	delete s_temp;
	s_temp = nullptr;
	JPH::UnregisterTypes();
	delete JPH::Factory::sInstance;
	JPH::Factory::sInstance = nullptr;
	s_started = false;
}

void MDP_ClearAll(void)
{
	if (!s_system)
	{
		return;
	}
	for (Body& body : s_bodies)
	{
		RemoveBody(body);
	}
	for (JPH::BodyID* world : { &s_mapBody, &s_curveBody })
	{
		if (!world->IsInvalid())
		{
			Bodies().RemoveBody(*world);
			Bodies().DestroyBody(*world);
			*world = JPH::BodyID();
		}
	}
	s_planes.clear();
	s_sidePlanes.clear();
	s_brushes.clear();
	s_models.clear();
	s_patches.clear();
	std::lock_guard<std::mutex> lock(s_contactLock);
	s_contacts.clear();
}

int MDP_MapLoaded(void)
{
	return s_system && !s_mapBody.IsInvalid() ? 1 : 0;
}

int MDP_LoadMap(const char* bsp_path, const int solid_contents)
{
	if (!s_system || !s_imp || !s_imp->ReadFile)
	{
		return -1;
	}
	MDP_ClearAll();
	s_solidContents = solid_contents;
	void* buffer = nullptr;
	const int length = s_imp->ReadFile(bsp_path, &buffer);
	if (length < 8 + 18 * 8 || !buffer)
	{
		if (buffer)
		{
			s_imp->FreeFile(buffer);
		}
		Say("^3physics: no map %s\n", bsp_path);
		return -1;
	}
	const unsigned char* data = static_cast<const unsigned char*>(buffer);
	auto read_int = [&](const int at) { int v; memcpy(&v, data + at, 4); return v; };
	auto read_float = [&](const int at) { float v; memcpy(&v, data + at, 4); return v; };
	const int ident = read_int(0), version = read_int(4);
	if (ident != ('R' | 'B' << 8 | 'S' << 16 | 'P' << 24) || version != 1)
	{
		s_imp->FreeFile(buffer);
		Say("^3physics: %s is no Jedi Academy map\n", bsp_path);
		return -1;
	}
	auto lump = [&](const int n, const int size, int* count) -> int
	{
		const int ofs = read_int(8 + n * 8), len = read_int(8 + n * 8 + 4);
		if (ofs < 0 || len < 0 || ofs + len > length || len % size)
		{
			*count = 0;
			return 0;
		}
		*count = len / size;
		return ofs;
	};
	int num_shaders = 0, num_planes = 0, num_models = 0, num_brushes = 0, num_sides = 0, num_verts = 0, num_surfaces = 0;
	const int shaders = lump(1, 64 + 8, &num_shaders);
	const int planes = lump(2, 16, &num_planes);
	const int models = lump(7, 40, &num_models);
	const int brushes = lump(8, 12, &num_brushes);
	const int sides = lump(9, 12, &num_sides);
	const int verts = lump(10, 80, &num_verts); // (a vertex: xyz first)
	const int surfaces = lump(13, 148, &num_surfaces);
	s_planes.resize(num_planes);
	for (int p = 0; p < num_planes; p++)
	{
		for (int i = 0; i < 3; i++)
		{
			s_planes[p].normal[i] = read_float(planes + p * 16 + i * 4);
		}
		s_planes[p].dist = read_float(planes + p * 16 + 12);
	}
	s_sidePlanes.resize(num_sides);
	for (int s = 0; s < num_sides; s++)
	{
		s_sidePlanes[s] = read_int(sides + s * 12);
	}
	s_brushes.resize(num_brushes);
	for (int b = 0; b < num_brushes; b++)
	{
		s_brushes[b].firstSide = read_int(brushes + b * 12);
		s_brushes[b].numSides = read_int(brushes + b * 12 + 4);
		const int shader = read_int(brushes + b * 12 + 8);
		s_brushes[b].contents = shader >= 0 && shader < num_shaders ? read_int(shaders + shader * 72 + 68) : 0;
	}
	s_models.resize(num_models);
	for (int m = 0; m < num_models; m++)
	{
		s_models[m].firstSurface = read_int(models + m * 40 + 24);
		s_models[m].numSurfaces = read_int(models + m * 40 + 28);
		s_models[m].firstBrush = read_int(models + m * 40 + 32);
		s_models[m].numBrushes = read_int(models + m * 40 + 36);
	}
	for (int s = 0; s < num_surfaces; s++)
	{
		const int at = surfaces + s * 148;
		const int shader = read_int(at), type = read_int(at + 8), first_vert = read_int(at + 12);
		const int width = read_int(at + 140), height = read_int(at + 144);
		if (type != 2 || shader < 0 || shader >= num_shaders || !(read_int(shaders + shader * 72 + 68) & s_solidContents))
		{
			continue; // (2: a patch; not solid ones the game does not collide with either)
		}
		if (width < 3 || height < 3 || !(width & 1) || !(height & 1) || first_vert < 0 || first_vert + width * height > num_verts)
		{
			continue;
		}
		BspPatch patch;
		patch.surface = s;
		patch.width = width;
		patch.height = height;
		patch.points.resize(static_cast<size_t>(width) * height * 3);
		for (int k = 0; k < width * height * 3; k++)
		{
			patch.points[k] = read_float(verts + (first_vert + k / 3) * 80 + (k % 3) * 4);
		}
		s_patches.push_back(std::move(patch));
	}
	s_imp->FreeFile(buffer);

	int taken = 0, curves = 0;
	const JPH::RefConst<JPH::Shape> shape = ModelShape(0, &taken, nullptr);
	if (!shape)
	{
		Say("^3physics: %s: no solid brushes\n", bsp_path);
		return 0;
	}
	JPH::BodyCreationSettings settings(shape, JPH::RVec3::sZero(), JPH::Quat::sIdentity(), JPH::EMotionType::Static, LAYER_STATIC);
	settings.mFriction = 0.7f;
	settings.mRestitution = 0.1f;
	settings.mUserData = 0; // (the world: the curves' body too)
	s_mapBody = Bodies().CreateAndAddBody(settings, JPH::EActivation::DontActivate);
	const JPH::RefConst<JPH::Shape> curved = CurveShape(0, &curves);
	if (curved)
	{
		settings.SetShape(curved);
		s_curveBody = Bodies().CreateAndAddBody(settings, JPH::EActivation::DontActivate);
	}
	s_system->OptimizeBroadPhase();
	Say("physics: %s - %d of %d brushes solid, %d curved surfaces\n", bsp_path, taken, s_models.empty() ? 0 : s_models[0].numBrushes,
		curves);
	return taken;
}

int MDP_AddBox(const int ent, const float origin[3], const float angles[3], const float mins[3], const float maxs[3],
	const float mass, const int dynamic)
{
	if (!s_system || ent < 0 || ent >= MAX_ENTS)
	{
		return 0;
	}
	Body& body = s_bodies[ent];
	RemoveBody(body);
	float half[3];
	float smallest = 1.0e9f;
	for (int i = 0; i < 3; i++)
	{
		half[i] = 0.5f * (maxs[i] - mins[i]) * U2M;
		if (half[i] < 0.01f)
		{
			half[i] = 0.01f; // (a flat thing is a thin box)
		}
		smallest = half[i] < smallest ? half[i] : smallest;
		body.half[i] = half[i] * M2U;
	}
	body.local = JPH::Vec3(0.5f * (mins[0] + maxs[0]), 0.5f * (mins[1] + maxs[1]), 0.5f * (mins[2] + maxs[2]));
	const float rounding = smallest * 0.5f < 0.02f ? smallest * 0.5f : 0.02f;
	JPH::BoxShapeSettings box(JPH::Vec3(half[0], half[1], half[2]), rounding);
	JPH::ShapeSettings::ShapeResult made = box.Create();
	if (made.HasError())
	{
		return 0;
	}
	body.look = TurnOf(angles); // (its box is the one given, as it stands now: the body starts unturned)
	const JPH::Quat turn = JPH::Quat::sIdentity();
	JPH::BodyCreationSettings settings(made.Get(), PlaceOf(body, origin, turn), turn,
		dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Kinematic, LAYER_MOVING);
	settings.mAllowDynamicOrKinematic = true;
	settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
	settings.mMassPropertiesOverride.mMass = mass > 1.0f ? mass : 1.0f;
	settings.mFriction = 0.9f; // (DH 2026-12-10: with the floor's 0.7 that is 0.79 - a crate 48 wide, 64 tall thrown upright
	// tips over when it lands sliding instead of sliding on; a box tips once the friction is over its width / height)
	settings.mRestitution = 0.15f;
	settings.mLinearDamping = 0.05f;
	settings.mAngularDamping = 0.1f;
	settings.mMotionQuality = JPH::EMotionQuality::LinearCast; // (a fast throw does not pass through a wall: Jolt casts it
	// along its way when it moves more than about 3/4 of its own size in one step)
	settings.mUserData = static_cast<JPH::uint64>(ent + 16);
	body.id = Bodies().CreateAndAddBody(settings, dynamic ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
	body.dynamic = dynamic != 0;
	body.mass = settings.mMassPropertiesOverride.mMass;
	return body.id.IsInvalid() ? 0 : 1;
}

int MDP_AddBrushModel(const int ent, const int model, const float origin[3], const float angles[3])
{
	if (!s_system || ent < 0 || ent >= MAX_ENTS)
	{
		return 0;
	}
	Body& body = s_bodies[ent];
	RemoveBody(body);
	int taken = 0, curves = 0;
	const JPH::RefConst<JPH::Shape> shape = ModelShape(model, &taken, &curves);
	if (!shape)
	{
		return 0;
	}
	body.local = JPH::Vec3::sZero();
	body.look = JPH::Quat::sIdentity();
	body.half[0] = body.half[1] = body.half[2] = 0.0f;
	const JPH::Quat turn = TurnOf(angles);
	JPH::BodyCreationSettings settings(shape, Metres(origin), turn, JPH::EMotionType::Kinematic, LAYER_MOVING);
	settings.mFriction = 0.7f;
	settings.mRestitution = 0.1f;
	settings.mUserData = static_cast<JPH::uint64>(ent + 16);
	body.id = Bodies().CreateAndAddBody(settings, JPH::EActivation::DontActivate);
	body.dynamic = false;
	return body.id.IsInvalid() ? 0 : 1;
}

int MDP_Has(const int ent)
{
	return Valid(ent) ? 1 : 0;
}

int MDP_IsDynamic(const int ent)
{
	return Valid(ent) && s_bodies[ent].dynamic ? 1 : 0;
}

void MDP_Remove(const int ent)
{
	if (Valid(ent))
	{
		RemoveBody(s_bodies[ent]);
	}
}

void MDP_MakeDynamic(const int ent, const int dynamic)
{
	if (!Valid(ent) || s_bodies[ent].dynamic == (dynamic != 0))
	{
		return;
	}
	Body& body = s_bodies[ent];
	if (!dynamic)
	{
		Bodies().SetLinearVelocity(body.id, JPH::Vec3::sZero());
		Bodies().SetAngularVelocity(body.id, JPH::Vec3::sZero());
	}
	Bodies().SetMotionType(body.id, dynamic ? JPH::EMotionType::Dynamic : JPH::EMotionType::Kinematic, JPH::EActivation::Activate);
	body.dynamic = dynamic != 0;
}

void MDP_MoveTo(const int ent, const float origin[3], const float angles[3], const float dt)
{
	if (!Valid(ent))
	{
		return;
	}
	const Body& body = s_bodies[ent];
	const JPH::Quat turn = TurnFor(body, angles);
	const JPH::RVec3 place = PlaceOf(body, origin, turn);
	if (dt > 0.0f)
	{
		Bodies().MoveKinematic(body.id, place, turn, dt);
	}
	else
	{
		Bodies().SetPositionAndRotation(body.id, place, turn, JPH::EActivation::Activate);
	}
}

void MDP_Teleport(const int ent, const float origin[3], const float angles[3])
{
	if (!Valid(ent))
	{
		return;
	}
	const Body& body = s_bodies[ent];
	const JPH::Quat turn = TurnFor(body, angles);
	Bodies().SetPositionAndRotation(body.id, PlaceOf(body, origin, turn), turn, JPH::EActivation::Activate);
	Bodies().SetLinearVelocity(body.id, JPH::Vec3::sZero());
	Bodies().SetAngularVelocity(body.id, JPH::Vec3::sZero());
}

void MDP_Get(const int ent, float origin[3], float angles[3], float vel[3])
{
	if (!Valid(ent))
	{
		return;
	}
	const Body& body = s_bodies[ent];
	JPH::RVec3 place;
	JPH::Quat turn;
	Bodies().GetPositionAndRotation(body.id, place, turn);
	const JPH::RVec3 at = place - turn * (body.local * U2M);
	for (int i = 0; i < 3; i++)
	{
		origin[i] = static_cast<float>(at[i]) * M2U;
	}
	if (angles)
	{
		AnglesOf(DrawnOf(body, turn), angles);
	}
	if (vel)
	{
		const JPH::Vec3 v = Bodies().GetLinearVelocity(body.id);
		for (int i = 0; i < 3; i++)
		{
			vel[i] = v[i] * M2U;
		}
	}
}

void MDP_GetBounds(const int ent, float mins[3], float maxs[3])
{
	if (!Valid(ent))
	{
		return;
	}
	float origin[3];
	MDP_Get(ent, origin, nullptr, nullptr);
	JPH::BodyLockRead lock(s_system->GetBodyLockInterface(), s_bodies[ent].id);
	if (!lock.Succeeded())
	{
		return;
	}
	const JPH::AABox& box = lock.GetBody().GetWorldSpaceBounds();
	for (int i = 0; i < 3; i++)
	{
		mins[i] = box.mMin[i] * M2U - origin[i];
		maxs[i] = box.mMax[i] * M2U - origin[i];
	}
}

int MDP_GetBox(const int ent, float half[3], float angles[3])
{
	if (!Valid(ent) || s_bodies[ent].half[0] <= 0.0f)
	{
		return 0;
	}
	const Body& body = s_bodies[ent];
	AnglesOf(Bodies().GetRotation(body.id), angles); // (its own turn: not the drawn one, which has the map's look in it)
	for (int i = 0; i < 3; i++)
	{
		half[i] = body.half[i];
	}
	return 1;
}

void MDP_GetCentre(const int ent, float centre[3])
{
	if (!Valid(ent))
	{
		return;
	}
	const JPH::RVec3 place = Bodies().GetPosition(s_bodies[ent].id);
	for (int i = 0; i < 3; i++)
	{
		centre[i] = static_cast<float>(place[i]) * M2U;
	}
}

int MDP_Awake(const int ent)
{
	return Valid(ent) && Bodies().IsActive(s_bodies[ent].id) ? 1 : 0;
}

void MDP_Wake(const int ent)
{
	if (Valid(ent))
	{
		Bodies().ActivateBody(s_bodies[ent].id);
	}
}

void MDP_SetVelocity(const int ent, const float vel[3])
{
	if (Valid(ent) && s_bodies[ent].dynamic)
	{
		Bodies().SetLinearVelocity(s_bodies[ent].id, Metres(vel));
		Bodies().ActivateBody(s_bodies[ent].id);
	}
}

void MDP_AddVelocity(const int ent, const float vel[3])
{
	if (Valid(ent) && s_bodies[ent].dynamic)
	{
		Bodies().AddLinearVelocity(s_bodies[ent].id, Metres(vel));
	}
}

float MDP_Mass(const int ent)
{
	return Valid(ent) && s_bodies[ent].dynamic ? s_bodies[ent].mass : 0.0f;
}

void MDP_Kick(const int ent, const float dv[3], const float point[3])
{
	if (!Valid(ent) || !s_bodies[ent].dynamic)
	{
		return;
	}
	const Body& body = s_bodies[ent];
	const JPH::Vec3 impulse = JPH::Vec3(dv[0], dv[1], dv[2]) * (U2M * body.mass);
	Bodies().AddImpulse(body.id, impulse, Metres(point)); // (off its middle: it turns too)
}

void MDP_Press(const int ent, const float force[3], const float point[3], const int wake)
{
	if (!Valid(ent) || !s_bodies[ent].dynamic)
	{
		return;
	}
	const Body& body = s_bodies[ent];
	if (!wake && !Bodies().IsActive(body.id))
	{
		return; // (it rests under it as it is: a force on a sleeping body would wait there, summed, until it woke)
	}
	Bodies().AddForce(body.id, JPH::Vec3(force[0], force[1], force[2]) * U2M, Metres(point), JPH::EActivation::Activate);
}

void MDP_Shove(const int ent, const float dv[3], const float point[3], const float most_turn)
{
	if (!Valid(ent) || !s_bodies[ent].dynamic)
	{
		return;
	}
	const Body& body = s_bodies[ent];
	const float before = Bodies().GetAngularVelocity(body.id).Length();
	Bodies().AddImpulse(body.id, JPH::Vec3(dv[0], dv[1], dv[2]) * (U2M * body.mass), Metres(point));
	const float most = before + most_turn * JPH::JPH_PI / 180.0f;
	const JPH::Vec3 spin = Bodies().GetAngularVelocity(body.id);
	if (spin.Length() > most)
	{
		Bodies().SetAngularVelocity(body.id, spin * (most / spin.Length()));
	}
}

void MDP_ScaleSpin(const int ent, const float scale)
{
	if (Valid(ent) && s_bodies[ent].dynamic)
	{
		Bodies().SetAngularVelocity(s_bodies[ent].id, Bodies().GetAngularVelocity(s_bodies[ent].id) * scale);
	}
}

void MDP_SetFriction(const int ent, const float friction)
{
	if (Valid(ent))
	{
		Bodies().SetFriction(s_bodies[ent].id, friction);
	}
}

void MDP_SetGravityFactor(const int ent, const float factor)
{
	if (Valid(ent) && s_bodies[ent].dynamic)
	{
		Bodies().SetGravityFactor(s_bodies[ent].id, factor);
	}
}

void MDP_Step(float dt, const float gravity)
{
	if (!s_system)
	{
		return;
	}
	{
		std::lock_guard<std::mutex> lock(s_contactLock);
		s_contacts.clear();
	}
	if (dt <= 0.0f)
	{
		return;
	}
	if (dt > 0.1f)
	{
		dt = 0.1f; // (a hitch: the world goes on as if a tenth of a second had passed)
	}
	s_system->SetGravity(JPH::Vec3(0.0f, 0.0f, -gravity * U2M));
	const int steps = static_cast<int>(ceilf(dt * 60.0f - 0.01f));
	s_system->Update(dt, steps < 1 ? 1 : steps, s_temp, s_jobs);
}

int MDP_Contacts(mdPhysContact_t* out, const int most)
{
	std::lock_guard<std::mutex> lock(s_contactLock);
	int n = 0;
	for (const mdPhysContact_t& c : s_contacts)
	{
		if (n >= most)
		{
			break;
		}
		out[n++] = c;
	}
	return n;
}

} // extern "C"
