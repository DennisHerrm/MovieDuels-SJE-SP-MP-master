/*
===========================================================================
Cut-off body parts as bodies (g_limbBody 1; 0 = the point physics of LimbThink)

A "limb" entity - a classic limb or a saber slice piece - was a single point
with a small box at its cut bone: its mesh hung over steps, stood in walls and
lay as flat-pose rules said. Here a part is a BODY: points at the joints it
really has (read from its own frozen skeleton), each with the thickness of the
flesh round it, each traced against the world. Every step the points move by
themselves (speed, gravity, water), are stopped by the world (bounce, friction)
and are then put back into the part's shape, turned and moved as a whole to
where they fit best (shape matching: the rotation is taken out of the points'
places step by step, so two or three points in a line are no problem). The
part turns, rolls and comes to lie by itself; the entity's origin and angles
come out of the points.

Drawn through TR_LINEAR_STOP trajectories from the state of the last think to
this one (the cgame reads them from the entity): 50 ms behind, never through
anything.

The table is not saved: a part in motion after a load is built again from
where it is (G_LimbBodyReset from InitGame).

Included by g_combat.cpp only, after the saber slice helpers.
===========================================================================
*/
#pragma once

constexpr int LIMB_BODY_POINTS = 12;
constexpr int LIMB_BODY_COUNT = 64;
constexpr float LIMB_BODY_STEP = 0.025f; // seconds: two steps per think
constexpr int LIMB_BODY_THINK = 50; // ms

struct limbBody_t
{
	int entNum; // 0 = free (entity 0 is the player)
	int count;
	qboolean awake;
	qboolean touching; // a point touched the world in the last think
	qboolean wet; // its centre is in water
	int restSince; // since when it has hardly moved; 0 = it moves
	int wakeTime;
	int airTime; // since when no point has touched anything
	float mass[LIMB_BODY_POINTS];
	float radius[LIMB_BODY_POINTS];
	vec3_t rest[LIMB_BODY_POINTS]; // each point against the points' centre, in the part's own space
	vec3_t centre; // that centre in the part's own space (the entity's origin is 0 0 0 there)
	vec3_t pos[LIMB_BODY_POINTS]; // world, now
	vec3_t old[LIMB_BODY_POINTS]; // world, one step ago: pos - old is the point's way per step
	float quat[4]; // w x y z: the part's own space -> world
	vec3_t drawOrg, drawAng; // the entity's origin and angles at the last think
};

static limbBody_t s_limbBody[LIMB_BODY_COUNT];
static short s_limbBodyOf[MAX_GENTITIES]; // slot + 1 by entity number

static cvar_t* G_LimbBodyCvar()
{
	static cvar_t* cv = nullptr;
	if (!cv)
	{
		cv = gi.cvar("g_limbBody", "1", CVAR_ARCHIVE);
	}
	return cv;
}

// a new game or a loaded one: no body is known (the table is not saved)
void G_LimbBodyReset()
{
	memset(s_limbBody, 0, sizeof(s_limbBody));
	memset(s_limbBodyOf, 0, sizeof(s_limbBodyOf));
}

static limbBody_t* LimbBody_Of(const gentity_t* ent)
{
	const int slot = s_limbBodyOf[ent->s.number];
	if (slot > 0 && s_limbBody[slot - 1].entNum == ent->s.number)
	{
		return &s_limbBody[slot - 1];
	}
	return nullptr;
}

static qboolean LimbBody_Has(const gentity_t* ent)
{
	return LimbBody_Of(ent) && G_LimbBodyCvar()->integer ? qtrue : qfalse;
}

static limbBody_t* LimbBody_Alloc(const gentity_t* ent)
{
	limbBody_t* b = LimbBody_Of(ent);
	if (!b)
	{
		for (auto& slot : s_limbBody)
		{
			const gentity_t* user = slot.entNum > 0 ? &g_entities[slot.entNum] : nullptr;
			if (!user || !user->inuse || user->e_ThinkFunc != thinkF_LimbThink || s_limbBodyOf[slot.entNum] != &slot - s_limbBody + 1)
			{
				b = &slot;
				break;
			}
		}
	}
	if (!b)
	{
		return nullptr;
	}
	memset(b, 0, sizeof(*b));
	b->entNum = ent->s.number;
	s_limbBodyOf[ent->s.number] = static_cast<short>(b - s_limbBody + 1);
	return b;
}

// ---------------------------------------------------------------- small maths
// m = the turn as a matrix: world = m * own (columns: the part's forward, left, up)
static void LimbBody_QuatMatrix(const float* q, float m[3][3])
{
	const float w = q[0], x = q[1], y = q[2], z = q[3];
	m[0][0] = 1 - 2 * (y * y + z * z); m[0][1] = 2 * (x * y - w * z); m[0][2] = 2 * (x * z + w * y);
	m[1][0] = 2 * (x * y + w * z); m[1][1] = 1 - 2 * (x * x + z * z); m[1][2] = 2 * (y * z - w * x);
	m[2][0] = 2 * (x * z - w * y); m[2][1] = 2 * (y * z + w * x); m[2][2] = 1 - 2 * (x * x + y * y);
}

static void LimbBody_MatrixQuat(const float m[3][3], float* q)
{
	const float trace = m[0][0] + m[1][1] + m[2][2];
	if (trace > 0.0f)
	{
		const float s = sqrtf(trace + 1.0f) * 2.0f;
		q[0] = 0.25f * s; q[1] = (m[2][1] - m[1][2]) / s; q[2] = (m[0][2] - m[2][0]) / s; q[3] = (m[1][0] - m[0][1]) / s;
	}
	else if (m[0][0] > m[1][1] && m[0][0] > m[2][2])
	{
		const float s = sqrtf(1.0f + m[0][0] - m[1][1] - m[2][2]) * 2.0f;
		q[0] = (m[2][1] - m[1][2]) / s; q[1] = 0.25f * s; q[2] = (m[0][1] + m[1][0]) / s; q[3] = (m[0][2] + m[2][0]) / s;
	}
	else if (m[1][1] > m[2][2])
	{
		const float s = sqrtf(1.0f + m[1][1] - m[0][0] - m[2][2]) * 2.0f;
		q[0] = (m[0][2] - m[2][0]) / s; q[1] = (m[0][1] + m[1][0]) / s; q[2] = 0.25f * s; q[3] = (m[1][2] + m[2][1]) / s;
	}
	else
	{
		const float s = sqrtf(1.0f + m[2][2] - m[0][0] - m[1][1]) * 2.0f;
		q[0] = (m[1][0] - m[0][1]) / s; q[1] = (m[0][2] + m[2][0]) / s; q[2] = (m[1][2] + m[2][1]) / s; q[3] = 0.25f * s;
	}
}

static void LimbBody_AnglesMatrix(const vec3_t angles, float m[3][3])
{
	vec3_t axis[3] = {};
	AnglesToAxis(angles, axis); // forward, left, up
	for (int r = 0; r < 3; r++)
	{
		for (int c = 0; c < 3; c++)
		{
			m[r][c] = axis[c][r];
		}
	}
}

// the angles AnglesToAxis makes this matrix from (pitch -90..90)
static void LimbBody_MatrixAngles(const float m[3][3], vec3_t angles)
{
	float down = -m[2][0]; // forward's z is -sin(pitch)
	down = down > 1.0f ? 1.0f : down < -1.0f ? -1.0f : down;
	angles[PITCH] = RAD2DEG(asinf(down));
	if (fabsf(down) > 0.9999f)
	{
		// straight up or down: yaw and roll are the same turn - all of it into yaw
		angles[YAW] = RAD2DEG(atan2f(-m[0][1], m[1][1]));
		angles[ROLL] = 0.0f;
	}
	else
	{
		angles[YAW] = RAD2DEG(atan2f(m[1][0], m[0][0]));
		angles[ROLL] = RAD2DEG(atan2f(m[2][1], m[2][2])); // left's z over up's z
	}
}

static void LimbBody_Turn(const float m[3][3], const vec3_t in, vec3_t out)
{
	out[0] = m[0][0] * in[0] + m[0][1] * in[1] + m[0][2] * in[2];
	out[1] = m[1][0] * in[0] + m[1][1] * in[1] + m[1][2] * in[2];
	out[2] = m[2][0] * in[0] + m[2][1] * in[1] + m[2][2] * in[2];
}

// ---------------------------------------------------------------- the points of a part
// a bone's place in the part's own space (model space: the entity's origin is 0 0 0, no angles)
static qboolean LimbBody_BonePos(gentity_t* ent, const char* bone, vec3_t out, mdxaBone_t* matrix_out = nullptr)
{
	const int bolt = gi.G2API_AddBolt(&ent->ghoul2[ent->playerModel], bone);
	if (bolt < 0)
	{
		return qfalse;
	}
	mdxaBone_t m = {};
	gi.G2API_GetBoltMatrix(ent->ghoul2, ent->playerModel, bolt, &m, vec3_origin, vec3_origin, cg.time ? cg.time : level.time, nullptr,
		ent->s.modelScale);
	vec3_t at = {};
	gi.G2API_GiveMeVectorFromMatrix(m, ORIGIN, at);
	VectorCopy(at, out);
	if (matrix_out)
	{
		*matrix_out = m;
	}
	return qtrue;
}

struct limbMark_t
{
	const char* bone;
	float radius; // of the flesh round the joint
	float mass;
};

// the joints of a humanoid, limb by limb from the trunk outwards
static const limbMark_t s_limbArmR[] = { { "rhumerus", 3.4f, 1.0f }, { "rradius", 2.6f, 0.8f }, { "rhand", 2.2f, 0.6f } };
static const limbMark_t s_limbArmL[] = { { "lhumerus", 3.4f, 1.0f }, { "lradius", 2.6f, 0.8f }, { "lhand", 2.2f, 0.6f } };
static const limbMark_t s_limbLegR[] = { { "rfemurYZ", 4.6f, 1.6f }, { "rtibia", 3.4f, 1.2f }, { "rtalus", 2.8f, 0.8f } };
static const limbMark_t s_limbLegL[] = { { "lfemurYZ", 4.6f, 1.6f }, { "ltibia", 3.4f, 1.2f }, { "ltalus", 2.8f, 0.8f } };
static const limbMark_t s_limbNeck[] = { { "cervical", 3.2f, 0.8f }, { "cranium", 4.4f, 1.4f } };
static const limbMark_t s_limbSpine[] = { { "pelvis", 6.2f, 3.0f }, { "thoracic", 6.4f, 3.0f } };
struct limbChain_t
{
	const limbMark_t* marks;
	int count;
	float tip; // the flesh goes on this far past the last joint (hand, foot, skull)
};
static const limbChain_t s_limbChains[] = {
	{ s_limbArmR, 3, 5.0f }, { s_limbArmL, 3, 5.0f }, { s_limbLegR, 3, 4.0f }, { s_limbLegL, 3, 4.0f }, { s_limbNeck, 2, 6.0f }, { s_limbSpine, 2, 0.0f }
};
constexpr int LIMB_CHAIN_COUNT = 6;

struct limbBuild_t
{
	int count;
	vec3_t pos[LIMB_BODY_POINTS];
	float radius[LIMB_BODY_POINTS];
	float mass[LIMB_BODY_POINTS];
};

static void LimbBody_Add(limbBuild_t* build, const vec3_t pos, const float radius, const float mass)
{
	if (build->count < LIMB_BODY_POINTS)
	{
		VectorCopy(pos, build->pos[build->count]);
		build->radius[build->count] = radius;
		build->mass[build->count] = mass;
		build->count++;
	}
}

// the joints of chain 'c' from index 'from' up to (not with) 'to', and the tip past the last one if the chain is whole. 'planes' / 'signs': a joint has to be on
// the kept side of each (sign +1: the positive side is kept).
static void LimbBody_AddChain(gentity_t* ent, limbBuild_t* build, const int c, const int from, const int to, float (*planes)[4], const float* signs,
	const int plane_count, const float scale)
{
	const limbChain_t& chain = s_limbChains[c];
	vec3_t last = {}, before = {};
	qboolean have_last = qfalse, have_before = qfalse;
	for (int i = 0; i < chain.count && i < to; i++)
	{
		vec3_t p = {};
		if (!LimbBody_BonePos(ent, chain.marks[i].bone, p))
		{
			continue;
		}
		if (i < from)
		{
			VectorCopy(p, before);
			have_before = qtrue;
			continue;
		}
		qboolean kept = qtrue;
		for (int k = 0; k < plane_count; k++)
		{
			if ((DotProduct(planes[k], p) - planes[k][3]) * signs[k] < -1.0f)
			{
				kept = qfalse;
			}
		}
		if (!kept)
		{
			continue;
		}
		if (have_last)
		{
			VectorCopy(last, before);
			have_before = qtrue;
		}
		VectorCopy(p, last);
		have_last = qtrue;
		LimbBody_Add(build, p, chain.marks[i].radius * scale, chain.marks[i].mass);
	}
	if (have_last && have_before && chain.tip > 0.0f && to >= chain.count)
	{
		vec3_t dir = {}, tip = {};
		VectorSubtract(last, before, dir);
		if (VectorNormalize(dir) > 0.1f)
		{
			VectorMA(last, chain.tip * scale, dir, tip);
			LimbBody_Add(build, tip, chain.marks[chain.count - 1].radius * scale, 0.4f);
		}
	}
}

// which chain and which place in it a bone is (-1: none of them)
static int LimbBody_FindMark(const char* bone, int* index)
{
	for (int c = 0; c < LIMB_CHAIN_COUNT; c++)
	{
		for (int i = 0; i < s_limbChains[c].count; i++)
		{
			if (Q_stricmp(s_limbChains[c].marks[i].bone, bone) == 0)
			{
				*index = i;
				return c;
			}
		}
	}
	return -1;
}

// the points of a part, in its own space. qfalse: not a part this knows (it keeps the point physics).
static qboolean LimbBody_Build(gentity_t* ent, limbBuild_t* build)
{
	build->count = 0;
	if (!ent->ghoul2.size() || ent->playerModel < 0)
	{
		return qfalse;
	}
	const float scale = ent->s.modelScale[2] > 0.0f ? ent->s.modelScale[2] : 1.0f;
	if (ent->count == -1)
	{
		// a saber slice piece: the side of its own cut that flies, less what earlier cuts had taken off the body
		float planes[MAX_SABER_SLICES][4] = {};
		float signs[MAX_SABER_SLICES] = {};
		int plane_count = 0, own = -1, own_slot = -1;
		int chain_end[LIMB_CHAIN_COUNT] = {};
		for (int c = 0; c < LIMB_CHAIN_COUNT; c++)
		{
			chain_end[c] = s_limbChains[c].count;
		}
		const saberSliceSeg_t* own_seg = nullptr;
		for (int s = 0; s < ent->saberSliceCount && s < MAX_SABER_SLICES; s++)
		{
			const saberSliceSeg_t* seg = SaberSlice_FindSeg(ent->saberSliceBone[s], G_SaberSliceHasBone, &ent->ghoul2[ent->playerModel]);
			mdxaBone_t m = {};
			vec3_t joint = {};
			if (!seg || !LimbBody_BonePos(ent, seg->bone, joint, &m) || !SaberSlice_PlaneFromBone(m.matrix, &ent->saberSliceLocal[s * 6], planes[plane_count]))
			{
				continue;
			}
			const qboolean is_own = ent->saberSliceInvert & 1 << s ? qtrue : qfalse;
			if (!is_own && !SaberSlice_IsTorso(ent->saberSliceBone[s]))
			{
				// an earlier cut through a limb: that limb ends at the cut bone's joint
				int index = 0;
				const int c = LimbBody_FindMark(seg->bone, &index);
				if (c >= 0)
				{
					chain_end[c] = index + 1;
				}
				continue;
			}
			signs[plane_count] = is_own ? 1.0f : -1.0f;
			if (is_own)
			{
				own = plane_count;
				own_slot = ent->saberSliceBone[s];
				own_seg = seg;
			}
			plane_count++;
		}
		if (own < 0 || !own_seg)
		{
			return qfalse;
		}
		// where the cut crosses its bone: the part's cut end
		vec3_t joint = {}, child = {}, along = {}, cut = {};
		if (!LimbBody_BonePos(ent, own_seg->bone, joint) || !LimbBody_BonePos(ent, own_seg->child, child))
		{
			return qfalse;
		}
		VectorSubtract(child, joint, along);
		const float across = DotProduct(planes[own], along);
		float t = fabsf(across) > 0.001f ? (planes[own][3] - DotProduct(planes[own], joint)) / across : 0.5f;
		t = t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t;
		VectorMA(joint, t, along, cut);
		LimbBody_Add(build, cut, own_seg->radius * scale * 0.8f, 1.0f);
		if (SaberSlice_IsTorso(own_slot))
		{
			// through the trunk: every joint on the far side
			for (int c = 0; c < LIMB_CHAIN_COUNT; c++)
			{
				LimbBody_AddChain(ent, build, c, 0, chain_end[c], planes, signs, plane_count, scale);
			}
		}
		else
		{
			// through a limb or the neck: what hangs on it below the cut
			int index = 0;
			const int c = LimbBody_FindMark(own_seg->bone, &index);
			if (c >= 0)
			{
				LimbBody_AddChain(ent, build, c, index + 1, 99, planes, signs, plane_count, scale);
			}
			if (build->count < 2)
			{
				// a skeleton this does not know: the far end of the cut bone
				LimbBody_Add(build, child, own_seg->radius * scale * 0.8f, 1.0f);
			}
		}
	}
	else
	{
		// a classic limb: by the surface it is made of
		const char* name = ent->target2;
		if (!name || ent->owner && ent->owner->client && ent->owner->client->NPC_class == CLASS_PROTOCOL)
		{
			return qfalse; // (the protocol droid's halves play their own animation)
		}
		// frozen in the pose it has (it went on with the body's animation)
		for (const int bone : { static_cast<int>(ent->rootBone), static_cast<int>(ent->lowerLumbarBone), static_cast<int>(ent->motionBone) })
		{
			if (bone >= 0)
			{
				gi.G2API_PauseBoneAnimIndex(&ent->ghoul2[ent->playerModel], bone, cg.time ? cg.time : level.time);
			}
		}
		if (Q_stricmpn(name, "r_leg", 5) == 0)
		{
			LimbBody_AddChain(ent, build, 2, 0, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "l_leg", 5) == 0)
		{
			LimbBody_AddChain(ent, build, 3, 0, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "r_arm", 5) == 0)
		{
			LimbBody_AddChain(ent, build, 0, 0, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "l_arm", 5) == 0)
		{
			LimbBody_AddChain(ent, build, 1, 0, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "r_hand", 6) == 0)
		{
			LimbBody_AddChain(ent, build, 0, 2, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "l_hand", 6) == 0)
		{
			LimbBody_AddChain(ent, build, 1, 2, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "head", 4) == 0)
		{
			LimbBody_AddChain(ent, build, 4, 0, 99, nullptr, nullptr, 0, scale);
		}
		else if (Q_stricmpn(name, "torso", 5) == 0)
		{
			vec3_t chest = {};
			if (LimbBody_BonePos(ent, "thoracic", chest))
			{
				LimbBody_Add(build, chest, 6.4f * scale, 3.0f);
			}
			LimbBody_AddChain(ent, build, 0, 0, 99, nullptr, nullptr, 0, scale);
			LimbBody_AddChain(ent, build, 1, 0, 99, nullptr, nullptr, 0, scale);
			LimbBody_AddChain(ent, build, 4, 0, 99, nullptr, nullptr, 0, scale);
		}
	}
	return build->count >= 2 ? qtrue : qfalse;
}

// ---------------------------------------------------------------- the step
// the points back into the part's shape: the turn that fits their places best (taken out step by step from the turn
// it had), about their centre
static void LimbBody_Match(limbBody_t* b)
{
	vec3_t centre = {};
	float total = 0.0f;
	for (int i = 0; i < b->count; i++)
	{
		VectorMA(centre, b->mass[i], b->pos[i], centre);
		total += b->mass[i];
	}
	VectorScale(centre, 1.0f / total, centre);
	float a[3][3] = {};
	for (int i = 0; i < b->count; i++)
	{
		vec3_t d = {};
		VectorSubtract(b->pos[i], centre, d);
		for (int r = 0; r < 3; r++)
		{
			for (int c = 0; c < 3; c++)
			{
				a[r][c] += b->mass[i] * d[r] * b->rest[i][c];
			}
		}
	}
	float m[3][3] = {};
	for (int iter = 0; iter < 4; iter++)
	{
		LimbBody_QuatMatrix(b->quat, m);
		vec3_t omega = {};
		float dots = 0.0f;
		for (int c = 0; c < 3; c++)
		{
			const vec3_t rc = { m[0][c], m[1][c], m[2][c] };
			const vec3_t ac = { a[0][c], a[1][c], a[2][c] };
			vec3_t cross = {};
			CrossProduct(rc, ac, cross);
			VectorAdd(omega, cross, omega);
			dots += DotProduct(rc, ac);
		}
		VectorScale(omega, 1.0f / (fabsf(dots) + 1.0e-9f), omega);
		const float angle = VectorNormalize(omega);
		if (angle < 1.0e-6f)
		{
			break;
		}
		const float half = angle * 0.5f, s = sinf(half);
		const float dq[4] = { cosf(half), omega[0] * s, omega[1] * s, omega[2] * s };
		const float* q = b->quat;
		const float nq[4] = {
			dq[0] * q[0] - dq[1] * q[1] - dq[2] * q[2] - dq[3] * q[3],
			dq[0] * q[1] + dq[1] * q[0] + dq[2] * q[3] - dq[3] * q[2],
			dq[0] * q[2] - dq[1] * q[3] + dq[2] * q[0] + dq[3] * q[1],
			dq[0] * q[3] + dq[1] * q[2] - dq[2] * q[1] + dq[3] * q[0] };
		const float len = sqrtf(nq[0] * nq[0] + nq[1] * nq[1] + nq[2] * nq[2] + nq[3] * nq[3]);
		for (int k = 0; k < 4; k++)
		{
			b->quat[k] = nq[k] / len;
		}
	}
	LimbBody_QuatMatrix(b->quat, m);
	for (int i = 0; i < b->count; i++)
	{
		vec3_t turned = {};
		LimbBody_Turn(m, b->rest[i], turned);
		VectorAdd(centre, turned, b->pos[i]);
	}
}

// A point that sits in the world - a door has closed on it, a lift has come up under it, the part was made there: to the
// nearest free spot, upwards first (a lift), then sideways (a door is thin).
static qboolean LimbBody_Unstick(const gentity_t* ent, vec3_t point, const float radius)
{
	const vec3_t mins = { -radius, -radius, -radius }, maxs = { radius, radius, radius };
	const int pass = ent->owner ? ent->owner->s.number : ENTITYNUM_NONE;
	static const float way[9][3] = { { 0, 0, 1 }, { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 },
		{ 0.7f, 0.7f, 0 }, { 0.7f, -0.7f, 0 }, { -0.7f, 0.7f, 0 }, { -0.7f, -0.7f, 0 } };
	for (int far_out = 0; far_out <= 20; far_out += 4)
	{
		for (int w = 0; w < (far_out ? 9 : 1); w++)
		{
			trace_t tr;
			vec3_t at = {};
			VectorMA(point, static_cast<float>(far_out), way[w], at);
			gi.trace(&tr, at, mins, maxs, at, pass, ent->clipmask, static_cast<EG2_Collision>(0), 0);
			if (!tr.startsolid && !tr.allsolid)
			{
				VectorCopy(at, point);
				return qtrue;
			}
		}
	}
	return qfalse;
}

// one step of 'h' seconds. Returns the hardest hit of a point into the world (units/s), 'hit_at' / 'hit_normal' = where.
static float LimbBody_Substep(const gentity_t* ent, limbBody_t* b, const float h, vec3_t hit_at, vec3_t hit_normal)
{
	vec3_t prev[LIMB_BODY_POINTS] = {}, want[LIMB_BODY_POINTS] = {}, aim[LIMB_BODY_POINTS] = {}, normal[LIMB_BODY_POINTS] = {};
	qboolean hit[LIMB_BODY_POINTS] = {};
	const float gravity = g_gravity->value;
	const int pass = ent->owner ? ent->owner->s.number : ENTITYNUM_NONE;
	float hardest = 0.0f;
	for (int i = 0; i < b->count; i++)
	{
		VectorCopy(b->pos[i], prev[i]);
		VectorSubtract(b->pos[i], b->old[i], want[i]);
		if (b->wet)
		{
			VectorScale(want[i], 1.0f - LIMB_WATER_DRAG * h, want[i]);
			want[i][2] -= gravity * (1.0f - LIMB_WATER_LIFT) * h * h;
		}
		else
		{
			want[i][2] -= gravity * h * h;
		}
		VectorAdd(prev[i], want[i], b->pos[i]);
	}
	for (int round = 0; round < 2; round++)
	{
		LimbBody_Match(b);
		for (int i = 0; i < b->count; i++)
		{
			const float r = b->radius[i];
			const vec3_t mins = { -r, -r, -r }, maxs = { r, r, r };
			trace_t tr;
			VectorSubtract(b->pos[i], prev[i], aim[i]); // the way the part's shape wants this point to go
			gi.trace(&tr, prev[i], mins, maxs, b->pos[i], pass, ent->clipmask, static_cast<EG2_Collision>(0), 0);
			if (tr.startsolid || tr.allsolid)
			{
				// it sat in the world already: out of it, and from there
				vec3_t out = {};
				VectorCopy(prev[i], out);
				if (LimbBody_Unstick(ent, out, r))
				{
					VectorCopy(out, b->pos[i]);
					VectorSet(normal[i], 0.0f, 0.0f, 1.0f);
					hit[i] = qtrue;
				}
				else
				{
					// no way out: it holds the part there
					VectorCopy(prev[i], b->pos[i]);
					VectorSet(normal[i], 0.0f, 0.0f, 1.0f);
					hit[i] = qtrue;
				}
				continue;
			}
			if (tr.fraction < 1.0f)
			{
				// stopped by the world: the rest of its way goes along the surface
				vec3_t rest_way = {}, slide_to = {};
				trace_t slide;
				VectorSubtract(b->pos[i], tr.endpos, rest_way);
				VectorMA(rest_way, -DotProduct(rest_way, tr.plane.normal), tr.plane.normal, rest_way);
				VectorAdd(tr.endpos, rest_way, slide_to);
				gi.trace(&slide, tr.endpos, mins, maxs, slide_to, pass, ent->clipmask, static_cast<EG2_Collision>(0), 0);
				VectorCopy(slide.startsolid || slide.allsolid ? tr.endpos : slide.endpos, b->pos[i]);
				VectorCopy(tr.plane.normal, normal[i]);
				hit[i] = qtrue;
			}
		}
	}
	// what each point takes into the next step. The points that touch carry the whole part: each presses as much
	// harder as they are few (a part that slid on one end was hardly braked).
	float all_mass = 0.0f, held_mass = 0.0f;
	for (int i = 0; i < b->count; i++)
	{
		all_mass += b->mass[i];
		held_mass += hit[i] ? b->mass[i] : 0.0f;
	}
	const float share = held_mass > 0.0f ? (all_mass / held_mass > 6.0f ? 6.0f : all_mass / held_mass) : 1.0f;
	b->touching = qfalse;
	for (int i = 0; i < b->count; i++)
	{
		if (!hit[i])
		{
			VectorCopy(prev[i], b->old[i]);
			continue;
		}
		b->touching = qtrue;
		// how hard it presses on the surface: what it wanted to go into it by itself (its speed and its weight) - the
		// part's shape has long taken that out of where it really went
		const float into = -DotProduct(want[i], normal[i]);
		vec3_t along = {}, next = {};
		VectorMA(aim[i], -DotProduct(aim[i], normal[i]), normal[i], along); // its way along the surface
		const float along_len = VectorLength(along);
		if (into > 0.0f && along_len > 0.0f)
		{
			// friction: as much of its way along the surface as it presses on it
			const float left = along_len - LIMB_FRICTION * (1.0f + LIMB_RESTITUTION) * into * share;
			VectorScale(along, left > 0.0f ? left / along_len : 0.0f, along);
		}
		// it comes back off the surface if it came in fast (its own weight alone is not a bounce)
		const float bounce = into > 4.0f * gravity * h * h ? into * LIMB_RESTITUTION : 0.0f;
		VectorMA(along, bounce, normal[i], next);
		VectorSubtract(b->pos[i], next, b->old[i]);
		if (into / h > hardest)
		{
			hardest = into / h;
			VectorCopy(b->pos[i], hit_at);
			VectorCopy(normal[i], hit_normal);
		}
	}
	return hardest;
}

// the entity's origin and angles out of the points, and the trajectories it is drawn by: from the state of the last
// think to this one
static void LimbBody_Out(gentity_t* ent, limbBody_t* b, const int ms)
{
	float m[3][3] = {};
	vec3_t centre = {}, turned = {}, origin = {}, angles = {};
	float total = 0.0f;
	for (int i = 0; i < b->count; i++)
	{
		VectorMA(centre, b->mass[i], b->pos[i], centre);
		total += b->mass[i];
	}
	VectorScale(centre, 1.0f / total, centre);
	LimbBody_QuatMatrix(b->quat, m);
	LimbBody_Turn(m, b->centre, turned);
	VectorSubtract(centre, turned, origin);
	LimbBody_MatrixAngles(m, angles);

	const float per_second = ms > 0 ? 1000.0f / static_cast<float>(ms) : 0.0f;
	VectorCopy(b->drawOrg, ent->s.pos.trBase);
	VectorSubtract(origin, b->drawOrg, ent->s.pos.trDelta);
	VectorScale(ent->s.pos.trDelta, per_second, ent->s.pos.trDelta);
	ent->s.pos.trTime = level.time - ms;
	ent->s.pos.trDuration = ms;
	ent->s.pos.trType = TR_LINEAR_STOP;
	VectorCopy(b->drawAng, ent->s.apos.trBase);
	for (int i = 0; i < 3; i++)
	{
		ent->s.apos.trDelta[i] = AngleNormalize180(angles[i] - b->drawAng[i]) * per_second;
	}
	ent->s.apos.trTime = level.time - ms;
	ent->s.apos.trDuration = ms;
	ent->s.apos.trType = TR_LINEAR_STOP;
	VectorCopy(origin, b->drawOrg);
	VectorCopy(angles, b->drawAng);
	VectorCopy(origin, ent->currentOrigin);
	VectorCopy(angles, ent->currentAngles);
	gi.linkentity(ent);
}

// it lies: the entity stands still where the body is
static void LimbBody_Sleep(gentity_t* ent, limbBody_t* b)
{
	b->awake = qfalse;
	b->restSince = 0;
	G_SetOrigin(ent, b->drawOrg);
	VectorCopy(b->drawAng, ent->currentAngles);
	VectorCopy(b->drawAng, ent->s.apos.trBase);
	VectorClear(ent->s.apos.trDelta);
	ent->s.apos.trTime = level.time;
	ent->s.apos.trDuration = 0;
	ent->s.apos.trType = TR_STATIONARY;
	ent->bounceCount = 0;
	// (splashDamage, unused for a "limb" entity and saved with it: it lies as a BODY - its origin is no spot to stand
	// on. After a load no body is known, and LimbGround would set the box round its origin on the floor.)
	ent->splashDamage = 1;
	gi.linkentity(ent);
}

// the points where the entity is now, going with 'velocity' and turning with 'spin' (radians/s about a world axis)
static void LimbBody_Place(gentity_t* ent, limbBody_t* b, const vec3_t origin, const vec3_t angles, const vec3_t velocity, const vec3_t spin)
{
	float m[3][3] = {};
	vec3_t centre = {}, turned = {}, anchor = {};
	LimbBody_AnglesMatrix(angles, m);
	LimbBody_MatrixQuat(m, b->quat);
	LimbBody_Turn(m, b->centre, turned);
	VectorAdd(origin, turned, centre);
	// The points are led to their places from a spot that is free: the entity's origin. If that sits in the world
	// itself (someone cut inside a gate that then closed; a part born in a wall): the nearest free spot on the way from
	// its body, from the one who cut it or from the player, if one of them is near.
	VectorCopy(origin, anchor);
	{
		const int pass = ent->owner ? ent->owner->s.number : ENTITYNUM_NONE;
		trace_t tr;
		gi.trace(&tr, origin, vec3_origin, vec3_origin, origin, pass, ent->clipmask, static_cast<EG2_Collision>(0), 0);
		if (tr.startsolid || tr.allsolid)
		{
			const gentity_t* from[3] = { ent->owner, ent->enemy, &g_entities[0] };
			for (const gentity_t* who : from)
			{
				if (!who || !who->inuse || Distance(who->currentOrigin, origin) > 400.0f)
				{
					continue;
				}
				gi.trace(&tr, who->currentOrigin, vec3_origin, vec3_origin, origin, who->s.number, ent->clipmask, static_cast<EG2_Collision>(0), 0);
				if (!tr.startsolid && !tr.allsolid && tr.fraction < 1.0f)
				{
					VectorMA(tr.endpos, 4.0f, tr.plane.normal, anchor);
					break;
				}
			}
		}
	}
	for (int i = 0; i < b->count; i++)
	{
		vec3_t arm = {}, around = {}, v = {};
		LimbBody_Turn(m, b->rest[i], arm);
		VectorAdd(centre, arm, b->pos[i]);
		{
			// every point starts in free space: from the entity's origin (which is) towards its place, as far as it gets.
			// (Someone cut at a wall: the piece's shape reaches into the wall - its points sat in it and the part hung.)
			const float r = b->radius[i];
			const vec3_t mins = { -r, -r, -r }, maxs = { r, r, r };
			const int pass = ent->owner ? ent->owner->s.number : ENTITYNUM_NONE;
			trace_t tr;
			gi.trace(&tr, anchor, mins, maxs, b->pos[i], pass, ent->clipmask, static_cast<EG2_Collision>(0), 0);
			if (tr.startsolid || tr.allsolid)
			{
				// (too thick for where the origin is - it lies at a wall: as a point, and where that is stopped, its own
				// thickness off the surface)
				gi.trace(&tr, anchor, vec3_origin, vec3_origin, b->pos[i], pass, ent->clipmask, static_cast<EG2_Collision>(0), 0);
				if (!tr.startsolid && !tr.allsolid)
				{
					VectorCopy(tr.endpos, b->pos[i]);
					if (tr.fraction < 1.0f)
					{
						VectorMA(b->pos[i], r + 0.5f, tr.plane.normal, b->pos[i]);
					}
				}
				else
				{
					VectorCopy(anchor, b->pos[i]);
				}
				LimbBody_Unstick(ent, b->pos[i], r);
			}
			else
			{
				VectorCopy(tr.endpos, b->pos[i]);
			}
		}
		CrossProduct(spin, arm, around);
		VectorAdd(velocity, around, v);
		VectorMA(b->pos[i], -LIMB_BODY_STEP, v, b->old[i]);
	}
	VectorCopy(origin, b->drawOrg);
	VectorCopy(angles, b->drawAng);
	b->awake = qtrue;
	b->touching = qfalse;
	b->restSince = 0;
	b->wakeTime = level.time;
	b->airTime = level.time;
	// drawn where it is until its first think
	VectorCopy(origin, ent->currentOrigin);
	VectorCopy(angles, ent->currentAngles);
	VectorCopy(origin, ent->s.pos.trBase);
	VectorClear(ent->s.pos.trDelta);
	ent->s.pos.trTime = level.time;
	ent->s.pos.trDuration = 0;
	ent->s.pos.trType = TR_LINEAR_STOP;
	VectorCopy(angles, ent->s.apos.trBase);
	VectorClear(ent->s.apos.trDelta);
	ent->s.apos.trTime = level.time;
	ent->s.apos.trDuration = 0;
	ent->s.apos.trType = TR_LINEAR_STOP;
	ent->bounceCount = 0;
	ent->splashDamage = 0;
	ent->e_ThinkFunc = thinkF_LimbThink;
	ent->nextthink = level.time + LIMB_BODY_THINK;
	gi.linkentity(ent);
}

// A part that moves by a trajectory of the old code (just cut off; pushed, pulled or let go; kicked while it lay; after a
// load) becomes a body in motion: from where that trajectory has it at this moment, with its speed and its turn.
// qfalse: no body for this part.
static qboolean LimbBody_Launch(gentity_t* ent)
{
	if (!ent || !G_LimbBodyCvar()->integer || !G_LimbPhysicsCvar()->integer)
	{
		return qfalse;
	}
	limbBody_t* b = LimbBody_Of(ent);
	if (!b)
	{
		limbBuild_t build = {};
		if (!LimbBody_Build(ent, &build) || !(b = LimbBody_Alloc(ent)))
		{
			return qfalse;
		}
		b->count = build.count;
		float total = 0.0f;
		for (int i = 0; i < build.count; i++)
		{
			VectorMA(b->centre, build.mass[i], build.pos[i], b->centre);
			total += build.mass[i];
		}
		VectorScale(b->centre, 1.0f / total, b->centre);
		for (int i = 0; i < build.count; i++)
		{
			VectorSubtract(build.pos[i], b->centre, b->rest[i]);
			b->radius[i] = build.radius[i];
			b->mass[i] = build.mass[i];
		}
	}
	// where it is and how it goes at this moment
	vec3_t origin = {}, angles = {}, velocity = {}, spin = {};
	VectorCopy(ent->currentOrigin, origin);
	if (ent->s.pos.trType == TR_GRAVITY || ent->s.pos.trType == TR_LINEAR)
	{
		trace_t tr;
		EvaluateTrajectoryDelta(&ent->s.pos, level.time, velocity);
		EvaluateTrajectory(&ent->s.pos, level.time, origin);
		gi.trace(&tr, ent->currentOrigin, vec3_origin, vec3_origin, origin, ent->owner ? ent->owner->s.number : ENTITYNUM_NONE, ent->clipmask,
			static_cast<EG2_Collision>(0), 0);
		VectorCopy(tr.endpos, origin);
	}
	EvaluateTrajectory(&ent->s.apos, level.time, angles);
	if (ent->s.apos.trType == TR_LINEAR)
	{
		// the turn the old code gave it (rates of roll, pitch, yaw: about its forward, left and up)
		float m[3][3] = {};
		const vec3_t own = { DEG2RAD(ent->s.apos.trDelta[ROLL]), DEG2RAD(ent->s.apos.trDelta[PITCH]), DEG2RAD(ent->s.apos.trDelta[YAW]) };
		LimbBody_AnglesMatrix(angles, m);
		LimbBody_Turn(m, own, spin);
	}
	LimbBody_Place(ent, b, origin, angles, velocity, spin);
	return qtrue;
}

// a speed from outside for a part that is a body. qfalse: it is none (the caller does it the old way).
static qboolean LimbBody_Kick(gentity_t* ent, const vec3_t add)
{
	limbBody_t* b = ent && G_LimbBodyCvar()->integer ? LimbBody_Of(ent) : nullptr;
	if (!b || !b->awake || ent->s.pos.trType != TR_LINEAR_STOP)
	{
		return qfalse; // asleep or unknown: G_LimbKick gives it a trajectory, its next think makes a body of that
	}
	for (int i = 0; i < b->count; i++)
	{
		VectorMA(b->old[i], -LIMB_BODY_STEP, add, b->old[i]);
	}
	b->restSince = 0;
	b->wakeTime = level.time;
	return qtrue;
}

// A part's think as a body. qtrue: done (it is a body in motion). qfalse: the caller goes on (a part that lies - its
// removal - or a part that is no body).
static qboolean LimbBody_Think(gentity_t* ent)
{
	limbBody_t* b = LimbBody_Of(ent);
	if (!G_LimbBodyCvar()->integer || !G_LimbPhysicsCvar()->integer)
	{
		if (ent->s.pos.trType == TR_LINEAR_STOP)
		{
			// switched off while it flew: it falls on as a point
			VectorCopy(ent->currentOrigin, ent->s.pos.trBase);
			ent->s.pos.trTime = level.time;
			ent->s.pos.trType = TR_GRAVITY;
			EvaluateTrajectory(&ent->s.apos, level.time, ent->currentAngles);
			VectorCopy(ent->currentAngles, ent->s.apos.trBase);
			VectorClear(ent->s.apos.trDelta);
			ent->s.apos.trTime = level.time;
			ent->s.apos.trType = TR_LINEAR;
		}
		return qfalse;
	}
	if (ent->s.pos.trType == TR_LINEAR && !ent->bounceCount)
	{
		return qfalse; // held in the grip
	}
	if (ent->s.pos.trType == TR_STATIONARY)
	{
		if (!b)
		{
			return qfalse;
		}
		// it lies: is anything under it still, and does that stand still?
		float m[3][3] = {};
		vec3_t centre = {}, turned = {};
		qboolean held = qfalse, rides = qfalse;
		LimbBody_AnglesMatrix(ent->currentAngles, m);
		LimbBody_Turn(m, b->centre, turned);
		VectorAdd(ent->currentOrigin, turned, centre);
		for (int i = 0; i < b->count && !rides; i++)
		{
			const float r = b->radius[i];
			const vec3_t mins = { -r, -r, -r }, maxs = { r, r, r };
			vec3_t at = {}, below = {};
			trace_t tr;
			LimbBody_Turn(m, b->rest[i], turned);
			VectorAdd(centre, turned, at);
			VectorCopy(at, below);
			below[2] -= 4.0f;
			gi.trace(&tr, at, mins, maxs, below, ent->owner ? ent->owner->s.number : ENTITYNUM_NONE, ent->clipmask, static_cast<EG2_Collision>(0), 0);
			if (tr.startsolid || tr.fraction < 1.0f)
			{
				held = qtrue;
				if (tr.entityNum < ENTITYNUM_WORLD && g_entities[tr.entityNum].inuse && g_entities[tr.entityNum].s.pos.trType != TR_STATIONARY)
				{
					rides = qtrue;
				}
			}
		}
		if (held && !rides)
		{
			return qfalse;
		}
		const vec3_t still = { 0.0f, 0.0f, 0.0f };
		if (VectorCompare(ent->currentOrigin, b->drawOrg))
		{
			// where it came to rest: its points are still right - they only stand still
			for (int i = 0; i < b->count; i++)
			{
				VectorCopy(b->pos[i], b->old[i]);
			}
			b->awake = qtrue;
			b->restSince = 0;
			b->wakeTime = level.time;
			b->airTime = level.time;
			ent->s.pos.trType = TR_LINEAR_STOP; // (LimbBody_Out sets the rest)
		}
		else
		{
			LimbBody_Place(ent, b, ent->currentOrigin, ent->currentAngles, still, still);
		}
	}
	else if (!b || !b->awake || ent->s.pos.trType != TR_LINEAR_STOP)
	{
		// it moves, and not as a body yet (just cut off; pushed; after a load)
		if (!LimbBody_Launch(ent))
		{
			return qfalse;
		}
		return qtrue; // its first step at its next think
	}

	// water: by its centre, once per think
	{
		vec3_t centre = {};
		for (int i = 0; i < b->count; i++)
		{
			VectorMA(centre, 1.0f / static_cast<float>(b->count), b->pos[i], centre);
		}
		const qboolean wet = gi.pointcontents(centre, ent->s.number) & MASK_WATER ? qtrue : qfalse;
		if (wet && !b->wet)
		{
			vec3_t v = {};
			VectorSubtract(b->pos[0], b->old[0], v);
			if (VectorLength(v) > 100.0f * LIMB_BODY_STEP)
			{
				vec3_t axis[3] = { { 0.0f, 0.0f, 1.0f }, { 0.0f, 1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f } };
				G_PlayEffect("env/water_impact", centre, axis);
			}
		}
		b->wet = wet;
	}

	vec3_t hit_at = {}, hit_normal = {}, at = {}, normal = {};
	float hardest = 0.0f;
	qboolean touched = qfalse;
	for (int step = 0; step < 2; step++)
	{
		const float into = LimbBody_Substep(ent, b, LIMB_BODY_STEP, at, normal);
		touched = b->touching ? qtrue : touched;
		if (into > hardest)
		{
			hardest = into;
			VectorCopy(at, hit_at);
			VectorCopy(normal, hit_normal);
		}
	}
	b->touching = touched;
	LimbBody_Out(ent, b, LIMB_BODY_THINK);
	if (hardest >= 150.0f)
	{
		trace_t thud = {};
		VectorCopy(hit_at, thud.endpos);
		VectorCopy(hit_normal, thud.plane.normal);
		LimbThud(ent, &thud, hardest);
	}

	// does it lie?
	float fastest = 0.0f;
	for (int i = 0; i < b->count; i++)
	{
		const float way = Distance(b->pos[i], b->old[i]) / LIMB_BODY_STEP;
		fastest = way > fastest ? way : fastest;
	}
	if (touched)
	{
		b->airTime = level.time;
	}
	if (touched && fastest < 16.0f)
	{
		if (!b->restSince)
		{
			b->restSince = level.time;
		}
	}
	else
	{
		b->restSince = 0;
	}
	if (b->restSince && level.time - b->restSince >= 250 || level.time - b->wakeTime > 15000)
	{
		LimbBody_Sleep(ent, b);
		ent->nextthink = level.time + 500;
		return qtrue;
	}
	if (!b->wet && level.time - b->airTime > 10000)
	{
		ent->e_ThinkFunc = thinkF_G_FreeEntity; // ten seconds of fall: out of the world
	}
	ent->nextthink = level.time + LIMB_BODY_THINK;
	return qtrue;
}
