/*
Holstered guns that give way (2026-12-22, r_holsterPhysics; included by tr_meshcloth.cpp)

A gun in its holster was fixed to the hip bone: in a run the leg went into it, in a turn it stood still in the air, and
the cloth between the leg and the gun (a kama) had no room at all, so it came through one of the two.

Here the gun hangs on its upper end, as a holster on its belt: a rod from there to the muzzle, kept near the place the
animation gives it by a damped spring, with its own inertia (it lags when he starts, stops, turns or lands), and pushed
outwards by the legs and the hips, with room for the cloth that lies between them. The place and the turn of the drawn
model follow the rod; the shapes the cloth feels are taken from the moved model.
*/
struct mcToolK_t {
	float	freq = 25.0f;		// 1/s: how firmly the holster holds the muzzle end
	float	damp = 0.35f;		// damping ratio of it
	float	freqTop = 45.0f;	// the same for the upper end, at the belt
	float	dampTop = 0.8f;
	float	room = 1.3f;		// units kept between a leg's shape and the middle line of a gun on the hip where a kama lies between
	float	bare = 0.3f;		// the same without one
	float	give = 1.5f;		// how much farther from a leg than in a calm stand a kama may push it
	float	hip = 8.0f;			// a gun whose middle is lower than this above the hips hangs on the hip, else on the back
	float	topMove = 2.0f;		// how far the belt gives
	float	topWeight = 0.6f;	// how easily the upper end moves against the muzzle end
	float	maxTurn = 0.3f;		// sine of the largest turn from the animated place
	float	along = 0.3f;		// how much of the push goes to the front or the back (a leg swings that way: aside is the shorter way)
	float	direct = 1.0f;		// how much of it goes straight away from the leg
};
static mcToolK_t TK;

struct mcTool_t {
	int		time = 0;
	int		capTop = 0, capEnd = 0;	// which ends of the gun's shapes are the rod's
	bool	topB = false, endB = false;
	int		num = 0;
	std::vector<float> dist, rest;	// how far the body's shapes are from its middle line: last picture, in a calm stand
	vec3_t	hips;
	vec3_t	pose[2], x[2], v[2];	// the upper end, the muzzle end: animated, moved, velocity
};
static std::map<std::tuple<const void*, const void*, int>, mcTool_t> g_tools;	// by wearer, gun, and which of them if he has two

// the wearer's fitted body and whether a kama hangs on him, as his cloth was last prepared
struct mcToolBody_t { const void* skeleton; const void* fit; bool worn; int time; std::vector<float> rows; };	// (rows: mcInstance_t::toolRows)
static std::map<const void*, mcToolBody_t> g_toolBodies;

void MC_ToolBody(const void* wearer, const void* skeleton, const void* fit, const mcRun_t* run, const int timeMs) {
	bool worn = false;
	const mcGroup_t* g = static_cast<const mcGroup_t*>(run->group);
	if (g) for (const mcDef_t* d : g->defs) if (d && d->wornC) worn = true;
	const mcInstance_t* in = static_cast<const mcInstance_t*>(run->instance);
	g_toolBodies[wearer] = { skeleton, fit, worn, timeMs, worn && in ? in->toolRows : std::vector<float>() };
}

const void* MC_ToolBodyFit(const void* wearer, const void* skeleton, const int timeMs, bool* worn) {
	*worn = false;
	const auto b = g_toolBodies.find(wearer);
	if (b == g_toolBodies.end() || b->second.skeleton != skeleton || timeMs < b->second.time || timeMs - b->second.time > 1000) return nullptr;
	*worn = b->second.worn;
	return b->second.fit;
}

// wearer, gun, slot: whose gun, which one; body: his shapes, the spine first; tool: the gun's shapes as animated; up: along his spine; side: across his hips;
// worn: a kama hangs between his legs and the gun. Out: x' = pivot + move + rot * (x - pivot). false: as animated. Main thread.
bool MC_ToolStep(const void* wearer, const void* gun, const int slot, const int timeMs, const mcCapsule_t* body, const int numBody,
	const mcCapsule_t* tool, const int numTool, const vec3_t up, const vec3_t side, const bool wornCloth, const float scale,
	vec3_t pivot, vec3_t move, vec3_t rot[3]) {
	if (numTool < 1 || numBody < 1) return false;
	if (g_tools.size() > 128) for (auto it = g_tools.begin(); it != g_tools.end();) it = abs(timeMs - it->second.time) > 5000 ? g_tools.erase(it) : std::next(it);
	if (g_toolBodies.size() > 256) for (auto it = g_toolBodies.begin(); it != g_toolBodies.end();) it = abs(timeMs - it->second.time) > 5000 ? g_toolBodies.erase(it) : std::next(it);
	mcTool_t& T = g_tools[std::make_tuple(wearer, gun, slot)];
	const bool fresh = T.num != numTool || timeMs < T.time || timeMs - T.time > 200;
	if (fresh) {
		// the rod: from the shapes' highest end to the end farthest from it
		float best = -1e9f;
		for (int c = 0; c < numTool; c++) for (int e = 0; e < 2; e++) {
			if (tool[c].carried == 2) continue;	// (its grip is not an end of the rod)
			const float h = mcDot(e ? tool[c].b : tool[c].a, up);
			if (h > best) { best = h; T.capTop = c; T.topB = e != 0; }
		}
		const float* top = T.topB ? tool[T.capTop].b : tool[T.capTop].a;
		best = -1.0f;
		for (int c = 0; c < numTool; c++) for (int e = 0; e < 2; e++) {
			if (tool[c].carried == 2) continue;
			vec3_t d;
			mcSub(e ? tool[c].b : tool[c].a, top, d);
			if (mcDot(d, d) > best) { best = mcDot(d, d); T.capEnd = c; T.endB = e != 0; }
		}
		T.num = numTool;
	}
	vec3_t now[2];
	mcCopy(T.topB ? tool[T.capTop].b : tool[T.capTop].a, now[0]);
	mcCopy(T.endB ? tool[T.capEnd].b : tool[T.capEnd].a, now[1]);
	vec3_t rod;
	mcSub(now[1], now[0], rod);
	const float len = mcNorm(rod);
	if (len < 2.0f * scale) { T.num = 0; return false; }
	// put into another holster, or he was moved (a teleport): it hangs still in the new place
	vec3_t jump, trip;
	mcSub(body[0].a, T.hips, trip);
	for (int k = 0; k < 3; k++) jump[k] = now[0][k] - T.pose[0][k] - trip[k];
	const float gap = (timeMs - T.time) * 0.001f, far1 = (10.0f + 300.0f * gap) * scale, far2 = 60.0f + 3000.0f * gap;
	if (fresh || mcDot(jump, jump) > far1 * far1 || mcDot(trip, trip) > far2 * far2) {
		T.rest.clear();
		for (int e = 0; e < 2; e++) { mcCopy(now[e], T.pose[e]); mcCopy(now[e], T.x[e]); T.v[e][0] = T.v[e][1] = T.v[e][2] = 0.0f; }
		T.time = timeMs - 8;
	}
	const float dt = (timeMs - T.time) * 0.001f;
	if (dt > 0.0f) {
		// outwards: from the spine's line to the middle of the gun
		vec3_t mid, out;
		for (int k = 0; k < 3; k++) mid[k] = (now[0][k] + now[1][k]) * 0.5f - body[0].a[k];
		const float along = mcDot(mid, up);
		for (int k = 0; k < 3; k++) out[k] = mid[k] - up[k] * along;
		mcNorm(out);
		const float across = mcDot(out, side);
		for (int k = 0; k < 3; k++) out[k] = side[k] * across + (out[k] - side[k] * across) * TK.along;
		mcNorm(out);
		// room for the cloth only where it lies between the leg and the gun: a poncho hangs over it, pushed out the gun would go through
		bool worn = wornCloth;
		if (worn) {
			const auto w = g_toolBodies.find(wearer);
			float best = 100.0f * scale * scale;
			if (w != g_toolBodies.end()) for (size_t k = 0; k + 3 < w->second.rows.size(); k += 4) {
				float d2 = 0.0f;
				for (int j = 0; j < 3; j++) { const float d = w->second.rows[k + j] - (T.x[0][j] + T.x[1][j]) * 0.5f; d2 += d * d; }
				if (d2 < best) { best = d2; worn = w->second.rows[k + 3] < 0.0f; }
			}
		}
		// how far each shape of the body is from it, now and as he last stood calm: many models carry it partly inside the
		// body, so only a leg that comes closer than that pushes it. A gun on the back goes no deeper than the animation has it.
		const bool hip = along < TK.hip * scale;
		static std::vector<float> need, now2;
		need.assign(numBody, 0.0f);
		now2.assign(numBody, -1.0f);
		float quick = 0.0f;
		for (int b = 0, h0 = 0; b < numBody; b++) {
			if (body[b].hard != 3 && (body[b].hard != 0 || h0++ >= 7)) continue;	// (hard 0: his own bones come first, then others)
			float s, t, d2 = 0.0f;
			ClosestSegSeg(now[0], now[1], body[b].a, body[b].b, s, t);
			for (int k = 0; k < 3; k++) {
				const float d = now[0][k] + rod[k] * len * s - body[b].a[k] - (body[b].b[k] - body[b].a[k]) * t;
				d2 += d * d;
			}
			now2[b] = sqrtf(d2);
			if (b < static_cast<int>(T.dist.size()) && now2[b] < body[b].r + 6.0f * scale) quick = (std::max)(quick, fabsf(now2[b] - T.dist[b]) / dt);
		}
		if (T.rest.size() != need.size()) { T.rest = now2; T.dist = now2; }
		const float calm = quick < 3.0f * scale ? (std::min)(1.0f, dt / 0.4f) : 0.0f;
		for (int b = 0; b < numBody; b++) {
			if (now2[b] < 0.0f) continue;
			T.rest[b] += (now2[b] - T.rest[b]) * calm;
			need[b] = !hip ? (std::min)(body[b].r + TK.bare * scale, now2[b])
				: worn ? (std::min)(body[b].r + TK.room * scale, T.rest[b] + TK.give * scale) : (std::min)(body[b].r + TK.bare * scale, T.rest[b]);
		}
		T.dist = now2;
		const int steps = (std::max)(1, (std::min)(50, static_cast<int>(ceilf(dt / 0.004f))));
		const float h = dt / steps;
		vec3_t from[2], pv[2];
		for (int e = 0; e < 2; e++) {
			mcCopy(T.pose[e], from[e]);
			for (int k = 0; k < 3; k++) pv[e][k] = (now[e][k] - from[e][k]) / dt;
		}
		const float w[2] = { TK.freqTop, TK.freq }, z[2] = { TK.dampTop, TK.damp };
		for (int st = 1; st <= steps; st++) {
			const float f = static_cast<float>(st) / steps;
			vec3_t p0[2], old[2];
			for (int e = 0; e < 2; e++) {
				const float a = w[e] * w[e] * h, b = 2.0f * z[e] * w[e] * h, inv = 1.0f / (1.0f + b + a * h);
				for (int k = 0; k < 3; k++) {
					p0[e][k] = from[e][k] + (now[e][k] - from[e][k]) * f;
					old[e][k] = T.x[e][k];
					T.v[e][k] = (T.v[e][k] + a * (p0[e][k] - T.x[e][k]) + b * pv[e][k]) * inv;
					T.x[e][k] += T.v[e][k] * h;
				}
			}
			for (int it = 0; it < 2; it++) {
				// (the shapes of the body are those of this picture; the gun is carried there over the substeps)
				for (int b = 0; b < numBody; b++) {
					if (need[b] <= 0.0f) continue;
					vec3_t A, B;
					for (int k = 0; k < 3; k++) { A[k] = T.x[0][k] + now[0][k] - p0[0][k]; B[k] = T.x[1][k] + now[1][k] - p0[1][k]; }
					float s, t;
					ClosestSegSeg(A, B, body[b].a, body[b].b, s, t);
					vec3_t n;
					for (int k = 0; k < 3; k++) n[k] = A[k] + (B[k] - A[k]) * s - body[b].a[k] - (body[b].b[k] - body[b].a[k]) * t;
					vec3_t dir;
					mcCopy(out, dir);
					if (TK.direct > 0.0f) {
						vec3_t q;
						mcCopy(n, q); mcNorm(q);
						const float g = (std::max)(0.0f, mcDot(q, out)) * TK.direct;
						for (int k = 0; k < 3; k++) dir[k] += q[k] * g;
						mcNorm(dir);
					}
					const float c = mcDot(n, dir), e2 = mcDot(n, n) - c * c, n2 = need[b] * need[b];
					if (e2 >= n2) continue;
					const float depth = sqrtf(n2 - e2) - c;
					if (depth <= 0.0f) continue;
					const float wa = (1.0f - s) * TK.topWeight, wb = s, l = depth / (wa * (1.0f - s) + wb * s);
					for (int k = 0; k < 3; k++) { T.x[0][k] += dir[k] * l * wa; T.x[1][k] += dir[k] * l * wb; }
				}
				// the belt gives only so far, the rod keeps its length and turns only so far
				vec3_t d;
				mcSub(T.x[0], p0[0], d);
				const float m = mcLen(d), lim = TK.topMove * scale;
				if (m > lim) for (int k = 0; k < 3; k++) T.x[0][k] = p0[0][k] + d[k] * lim / m;
				vec3_t r0, r1;
				mcSub(p0[1], p0[0], r0); mcNorm(r0);
				mcSub(T.x[1], T.x[0], r1); mcNorm(r1);
				const float c = mcDot(r0, r1);
				vec3_t off;
				for (int k = 0; k < 3; k++) off[k] = r1[k] - r0[k] * c;
				const float sn = mcNorm(off);
				if (sn > TK.maxTurn || c < 0.0f) for (int k = 0; k < 3; k++) r1[k] = r0[k] * sqrtf(1.0f - TK.maxTurn * TK.maxTurn) + off[k] * TK.maxTurn;
				for (int k = 0; k < 3; k++) T.x[1][k] = T.x[0][k] + r1[k] * len;
			}
			for (int e = 0; e < 2; e++) for (int k = 0; k < 3; k++) T.v[e][k] = (T.x[e][k] - old[e][k]) / h;
		}
		for (int e = 0; e < 2; e++) mcCopy(now[e], T.pose[e]);
		mcCopy(body[0].a, T.hips);
		T.time = timeMs;
	}
	// the turn from the animated rod to the moved one, the shortest way
	vec3_t r1, ax;
	mcSub(T.x[1], T.x[0], r1); mcNorm(r1);
	mcCross(rod, r1, ax);
	const float c = mcDot(rod, r1), g = 1.0f / (1.0f + (std::max)(c, -0.9f));
	const float R[3][3] = {
		{ c + g * ax[0] * ax[0], g * ax[0] * ax[1] - ax[2], g * ax[0] * ax[2] + ax[1] },
		{ g * ax[1] * ax[0] + ax[2], c + g * ax[1] * ax[1], g * ax[1] * ax[2] - ax[0] },
		{ g * ax[2] * ax[0] - ax[1], g * ax[2] * ax[1] + ax[0], c + g * ax[2] * ax[2] } };
	memcpy(rot, R, sizeof(R));
	mcCopy(now[0], pivot);
	mcSub(T.x[0], now[0], move);
	return true;
}

void MC_ToolPoint(const vec3_t pivot, const vec3_t move, const vec3_t rot[3], vec3_t p) {
	vec3_t d;
	mcSub(p, pivot, d);
	for (int k = 0; k < 3; k++) p[k] = pivot[k] + move[k] + mcDot(rot[k], d);
}
