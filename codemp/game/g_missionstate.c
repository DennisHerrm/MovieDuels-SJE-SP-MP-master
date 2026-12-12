/*
===========================================================================
Missions: the map's state at a checkpoint (DH 2026-12-12, g_missionCheckpointState 1)

SP's checkpoint is an autosave of the whole game. MP's (g_target.c, Phase 3) saved the map, the spot, the loadouts and
the objectives only: a checkpoint load (mission failed, team down with g_missionTeamDownRestart 1, a continue) started
its map fresh at the checkpoint - t1_surprise, mission failed after checkpoint 2: the players at the checkpoint, the
door before it shut again, the Tuskens and R5D2 not there (their trigger armed again, far behind the players).

So a checkpoint also writes the state of the map's own entities (missions/<campaign>.state; the save names it with
"state <id>"), and a map start that goes back to that save puts them back as they were (G_MissionStateRestore):

- every entity of the map (the entity string's blocks, by their order: missionSpawnIndex) that went away since the
  map's start (used triggers, picked up items, destroyed breakables, ...) goes away again; what was there at the map's
  start (MS_SETTLE_TIME after it) counts, so what removes itself at every start is left alone;
- the others get back what can change on them: active or not (target_activate), spawnflags (a door unlocked), count,
  health, shown or hidden (solid or not, linked), the frame of a mover, a use / touch / targetname / target that was
  taken away (a door open for good, a used checkpoint, a spent spawner), where a script moved a brush to, the doors
  open or shut (their area portals with them), an item's respawn and a target_delay's pending fire;
- the script variables (g_ICARUScb.c DeclaredVariables) as they were.

Once at the map's load (before any of it runs) and once more MS_SETTLE_TIME later (the map's start scripts run in
between and set their things up as at a fresh start: the state goes over them again). Running scripts start from their
beginning (where a script was is not saved, MP's ICARUS has no save), NPCs are not part of it yet (stage 2).

Whatever does not fit - another map version (the count or the classes of its entities differ), a save without a state,
a state of another checkpoint - leaves the map as before (fresh at the checkpoint), with a line on the console.
g_missionCheckpointState 0: none of this.
===========================================================================
*/

#include "g_local.h"

#define MS_VERSION			1
#define MS_MAX_SPAWN		8192		// a map's entity blocks that are kept track of
#define MS_SETTLE_TIME		1000		// ms after a map start: its own start is over (start scripts, entities that go)
#define MS_WRITE_DELAY		200			// a checkpoint's state is taken this much later (SP: "wait 2;save auto")
#define MS_FILE_MAXSIZE		(1024 * 1024)

// Use_* / think functions compared against
extern void Think_Target_Delay(gentity_t* ent);
extern void trigger_push_net(gentity_t* self);
extern void G_MissionDoorRestore(gentity_t* ent, int state);
extern const char* G_MissionCampaign(const char* map);
extern void G_MissionCheckpointWrite(const vec3_t spot, float yaw, int stateId);
extern int G_MissionVarCount(void);
extern qboolean G_MissionVarGet(int i, const char** name, const char** data);
extern void G_MissionVarSet(const char* name, const char* data);

// what can change on an entity of the map, as it was at the checkpoint
typedef struct
{
	qboolean present;
	qboolean gone;	// gone since the map's start: it goes again
	int fl;			// FL_INACTIVE
	int sf;			// spawnflags
	int cnt;		// count
	int hp;			// health
	int td;			// takedamage
	int ms;			// moverState
	int sv;			// SVF_NOCLIENT
	int ef;			// s.eFlags
	int ct;			// r.contents
	int so;			// s.solid
	int lk;			// r.linked
	int fr;			// s.frame
	int nul;		// MS_NUL_*: what was taken away
	int pk;			// MS_PEND_*: what was pending
	int pr;			// ... in that many ms
	int posOk;		// o / a is where it rests
	vec3_t o, a;
} msRec_t;

#define MS_NUL_USE			1
#define MS_NUL_TOUCH		2
#define MS_NUL_TARGETNAME	4
#define MS_NUL_TARGET		8

#define MS_PEND_RESPAWN		1	// an item comes back (RespawnItem)
#define MS_PEND_DELAY		2	// a target_delay fires (Think_Target_Delay)

// this map start
static int ms_level = -1;					// level.startTime these belong to
static int ms_spawnCount;					// entity blocks spawned (missionSpawnIndex 1..ms_spawnCount)
static unsigned int ms_spawnHash;			// their classes in order
static byte ms_startSet[MS_MAX_SPAWN + 1];	// there at the map's start (MS_SETTLE_TIME), or taken away by a restore
static qboolean ms_settled;					// ms_startSet is done

// a checkpoint waiting to be written
static qboolean ms_pending;
static int ms_pendingTime;
static vec3_t ms_pendingSpot;
static float ms_pendingYaw;

// the state being restored (G_MissionStateRestore), for the second time over it
static msRec_t ms_rec[MS_MAX_SPAWN + 1];
static qboolean ms_restoring;	// this map start goes back to a state; its second pass is due at MS_SETTLE_TIME
static char ms_file[MS_FILE_MAXSIZE + 1];

typedef struct
{
	char name[MAX_QPATH];
	char data[MAX_STRING_CHARS];
} msVar_t;

#define MS_MAX_VARS		64
static msVar_t ms_vars[MS_MAX_VARS];
static int ms_numVars;

static void MS_LevelCheck(void)
{
	if (ms_level != level.startTime)
	{
		ms_level = level.startTime;
		ms_spawnCount = 0;
		ms_spawnHash = 2166136261u;
		memset(ms_startSet, 0, sizeof ms_startSet);
		ms_settled = qfalse;
		ms_pending = qfalse;
		ms_restoring = qfalse;
		ms_numVars = 0;
	}
}

/*
-------------------------
the map's entities by their place in the entity string
-------------------------
*/

// g_spawn.c G_SpawnGEntityFromSpawnVars: an entity block of the map was read (also one left out right after)
void G_MissionStateSpawned(gentity_t* ent)
{
	MS_LevelCheck();
	ms_spawnCount++;
	const char* s = ent->classname ? ent->classname : "";
	for (; *s; s++)
	{
		const unsigned char c = (unsigned char)*s;
		ms_spawnHash = (ms_spawnHash ^ (c >= 'A' && c <= 'Z' ? c + 32 : c)) * 16777619u;
	}
	ms_spawnHash = (ms_spawnHash ^ '\n') * 16777619u;
	ent->missionSpawnIndex = ms_spawnCount <= MS_MAX_SPAWN ? ms_spawnCount : 0;
}

// the entities of the map by their index now (NULL: gone)
static void MS_Entities(gentity_t** byIndex)
{
	memset(byIndex, 0, sizeof(gentity_t*) * (MS_MAX_SPAWN + 1));
	for (int i = MAX_CLIENTS; i < level.num_entities; i++)
	{
		gentity_t* ent = &g_entities[i];
		if (ent->inuse && ent->missionSpawnIndex > 0 && ent->missionSpawnIndex <= ms_spawnCount)
		{
			byIndex[ent->missionSpawnIndex] = ent;
		}
	}
}

// NPC spawners (and their NPCs) are not part of it yet (stage 2): they stay as a fresh map has them
static qboolean MS_Skipped(const gentity_t* ent)
{
	return ent->classname && !Q_stricmpn(ent->classname, "NPC_", 4) ? qtrue : qfalse;
}

static qboolean MS_ClassIs(const gentity_t* ent, const char* name)
{
	return ent->classname && !Q_stricmp(ent->classname, name) ? qtrue : qfalse;
}

// a brush a script may have moved (doors, plats, buttons go by their state; these move on by themselves)
static qboolean MS_ScriptMover(const gentity_t* ent)
{
	static const char* own[] = { "func_door", "func_plat", "func_button", "func_train", "func_rotating", "func_bobbing",
		"func_pendulum", "func_breakable", "func_glass", "path_corner", NULL };

	if (!ent->r.bmodel || !ent->classname || !Q_stricmpn(ent->classname, "trigger_", 8))
	{
		return qfalse;
	}
	for (int i = 0; own[i]; i++)
	{
		if (!Q_stricmp(ent->classname, own[i]))
		{
			return qfalse;
		}
	}
	return qtrue;
}

// where a trajectory comes to rest: qfalse if it does not (it goes on moving)
static qboolean MS_Rest(const trajectory_t* tr, const vec3_t current, vec3_t out)
{
	switch (tr->trType)
	{
	case TR_STATIONARY:
	case TR_INTERPOLATE:
		VectorCopy(current, out);
		return qtrue;
	case TR_LINEAR_STOP:
	case TR_NONLINEAR_STOP:
		BG_EvaluateTrajectory(tr, tr->trTime + tr->trDuration, out);
		return qtrue;
	default:
		return qfalse;
	}
}

static void MS_Record(const gentity_t* ent, msRec_t* r)
{
	memset(r, 0, sizeof * r);
	r->present = qtrue;
	r->fl = ent->flags & FL_INACTIVE ? 1 : 0;
	r->sf = ent->spawnflags;
	r->cnt = ent->count;
	r->hp = ent->health;
	r->td = ent->takedamage ? 1 : 0;
	r->ms = ent->moverState;
	r->sv = ent->r.svFlags & SVF_NOCLIENT ? 1 : 0;
	r->ef = ent->s.eFlags & ~EF_TELEPORT_BIT;
	r->ct = ent->r.contents;
	r->so = ent->s.solid;
	r->lk = ent->r.linked ? 1 : 0;
	r->fr = ent->s.frame;
	r->nul = (ent->use ? 0 : MS_NUL_USE) | (ent->touch ? 0 : MS_NUL_TOUCH)
		| (ent->targetname ? 0 : MS_NUL_TARGETNAME) | (ent->target ? 0 : MS_NUL_TARGET);
	if (ent->think == RespawnItem && ent->nextthink > level.time)
	{
		r->pk = MS_PEND_RESPAWN;
		r->pr = ent->nextthink - level.time;
	}
	else if (ent->think == Think_Target_Delay && ent->nextthink > level.time)
	{
		r->pk = MS_PEND_DELAY;
		r->pr = ent->nextthink - level.time;
	}
	vec3_t o = { 0 }, a = { 0 };
	if (MS_Rest(&ent->s.pos, ent->r.currentOrigin, o) && MS_Rest(&ent->s.apos, ent->r.currentAngles, a))
	{
		r->posOk = 1;
		VectorCopy(o, r->o);
		VectorCopy(a, r->a);
	}
}

/*
-------------------------
writing it (a checkpoint)
-------------------------
*/

static char ms_out[65536];
static int ms_outLen;

static void MS_Out(const fileHandle_t f, const char* text)
{
	const int len = strlen(text);
	if (ms_outLen + len >= (int)sizeof ms_out)
	{
		trap->FS_Write(ms_out, ms_outLen, f);
		ms_outLen = 0;
	}
	memcpy(ms_out + ms_outLen, text, len);
	ms_outLen += len;
}

static void MS_OutQuoted(const fileHandle_t f, const char* text)
{
	char buf[MAX_STRING_CHARS] = { 0 };
	int n = 0;
	for (; *text && n < (int)sizeof buf - 1; text++)
	{
		buf[n++] = *text == '"' || *text == '\n' || *text == '\r' ? '\'' : *text;
	}
	buf[n] = 0;
	MS_Out(f, va(" \"%s\"", buf));
}

// the state file of this checkpoint; its id (0: not written)
static int MS_Write(const char* campaign)
{
	static gentity_t* byIndex[MS_MAX_SPAWN + 1];
	char mapname[MAX_QPATH] = { 0 };
	fileHandle_t f = 0;
	int id = ((rand() & 0x7fff) << 15 ^ (rand() & 0x7fff)) ^ level.time;
	int present = 0, gone = 0, n = 0;

	if (id <= 0)
	{
		id = 1;
	}
	trap->Cvar_VariableStringBuffer("mapname", mapname, sizeof mapname);
	trap->FS_Open(va("missions/%s.state", campaign), &f, FS_WRITE);
	if (!f)
	{
		Com_Printf(S_COLOR_YELLOW "Missions: could not write missions/%s.state\n", campaign);
		return 0;
	}
	ms_outLen = 0;
	MS_Out(f, va("state %i\nmap %s\nversion %i\nents %i %u\ntime %i\n", id, mapname, MS_VERSION, ms_spawnCount,
		ms_spawnHash, level.time - level.startTime));

	MS_Entities(byIndex);
	for (int i = 1; i <= ms_spawnCount && i <= MS_MAX_SPAWN; i++)
	{
		const gentity_t* ent = byIndex[i];
		msRec_t r;

		if (!ent)
		{
			if (ms_startSet[i])
			{
				// gone since the map's start
				MS_Out(f, n ? va(" %i", i) : va("g %i", i));
				if (++n == 32)
				{
					MS_Out(f, "\n");
					n = 0;
				}
				gone++;
			}
			continue;
		}
		if (MS_Skipped(ent))
		{
			continue;
		}
		if (n)
		{
			MS_Out(f, "\n");
			n = 0;
		}
		MS_Record(ent, &r);
		MS_Out(f, va("e %i %i %i %i %i %i %i %i %i %i %i %i %i %i %i %i %i %.2f %.2f %.2f %.2f %.2f %.2f\n", i, r.fl,
			r.sf, r.cnt, r.hp, r.td, r.ms, r.sv, r.ef, r.ct, r.so, r.lk, r.fr, r.nul, r.pk, r.pr, r.posOk, r.o[0], r.o[1],
			r.o[2], r.a[0], r.a[1], r.a[2]));
		present++;
	}
	if (n)
	{
		MS_Out(f, "\n");
	}

	const int numVars = G_MissionVarCount();
	int vars = 0;
	for (int i = 0; i < numVars; i++)
	{
		const char* name = NULL;
		const char* data = NULL;
		if (G_MissionVarGet(i, &name, &data) && name[0])
		{
			MS_Out(f, "v");
			MS_OutQuoted(f, name);
			MS_OutQuoted(f, data);
			MS_Out(f, "\n");
			vars++;
		}
	}
	MS_Out(f, "end\n");
	trap->FS_Write(ms_out, ms_outLen, f);
	trap->FS_Close(f);
	Com_Printf("Missions: checkpoint state written (missions/%s.state: %i entities, %i gone, %i variables)\n", campaign,
		present, gone, vars);
	return id;
}

// g_target.c G_MissionCheckpointReached: qtrue if the checkpoint is saved a little later, with the map's state
qboolean G_MissionStateDefer(const vec3_t spot, const float yaw)
{
	MS_LevelCheck();
	if (!g_missionCheckpointState.integer || level.gametype != GT_SINGLE_PLAYER)
	{
		return qfalse;
	}
	ms_pending = qtrue;
	VectorCopy(spot, ms_pendingSpot);
	ms_pendingYaw = yaw;
	ms_pendingTime = level.time + MS_WRITE_DELAY;
	if (ms_pendingTime < level.startTime + MS_SETTLE_TIME + FRAMETIME)
	{
		ms_pendingTime = level.startTime + MS_SETTLE_TIME + FRAMETIME; // (what the map's start was is known then)
	}
	return qtrue;
}

// g_target.c G_MissionLevelChange: the next map's save is newer than a checkpoint still waiting
void G_MissionStateCancel(void)
{
	ms_pending = qfalse;
}

/*
-------------------------
reading it (a map start that goes back to the checkpoint)
-------------------------
*/

static int MS_Int(const char** p)
{
	return atoi(COM_ParseExt(p, qfalse));
}

static float MS_Float(const char** p)
{
	return atof(COM_ParseExt(p, qfalse));
}

// read and check the state file; NULL if it fits, else why not
static const char* MS_Read(const char* campaign, const int id)
{
	char mapname[MAX_QPATH] = { 0 };
	fileHandle_t f = 0;
	int fileId = -1, version = 0, count = -1;
	unsigned int hash = 0;
	qboolean ended = qfalse;

	const int len = trap->FS_Open(va("missions/%s.state", campaign), &f, FS_READ);
	if (!f)
	{
		return "no state file";
	}
	if (len <= 0 || len > MS_FILE_MAXSIZE)
	{
		trap->FS_Close(f);
		return "state file empty or too big";
	}
	trap->FS_Read(ms_file, len, f);
	ms_file[len] = 0;
	trap->FS_Close(f);

	memset(ms_rec, 0, sizeof ms_rec);
	ms_numVars = 0;
	trap->Cvar_VariableStringBuffer("mapname", mapname, sizeof mapname);
	const char* p = ms_file;
	while (1)
	{
		const char* token = COM_ParseExt(&p, qtrue);
		if (!token[0])
		{
			break;
		}
		if (!Q_stricmp(token, "state"))
		{
			fileId = MS_Int(&p);
		}
		else if (!Q_stricmp(token, "map"))
		{
			if (Q_stricmp(COM_ParseExt(&p, qfalse), mapname))
			{
				return "state of another map";
			}
		}
		else if (!Q_stricmp(token, "version"))
		{
			version = MS_Int(&p);
		}
		else if (!Q_stricmp(token, "ents"))
		{
			count = MS_Int(&p);
			hash = strtoul(COM_ParseExt(&p, qfalse), NULL, 10);
		}
		else if (!Q_stricmp(token, "e"))
		{
			const int i = MS_Int(&p);
			if (i < 1 || i > ms_spawnCount || i > MS_MAX_SPAWN)
			{
				return "entity index out of range";
			}
			msRec_t* r = &ms_rec[i];
			r->present = qtrue;
			r->fl = MS_Int(&p);
			r->sf = MS_Int(&p);
			r->cnt = MS_Int(&p);
			r->hp = MS_Int(&p);
			r->td = MS_Int(&p);
			r->ms = MS_Int(&p);
			r->sv = MS_Int(&p);
			r->ef = MS_Int(&p);
			r->ct = MS_Int(&p);
			r->so = MS_Int(&p);
			r->lk = MS_Int(&p);
			r->fr = MS_Int(&p);
			r->nul = MS_Int(&p);
			r->pk = MS_Int(&p);
			r->pr = MS_Int(&p);
			r->posOk = MS_Int(&p);
			for (int k = 0; k < 3; k++)
			{
				r->o[k] = MS_Float(&p);
			}
			for (int k = 0; k < 3; k++)
			{
				r->a[k] = MS_Float(&p);
			}
		}
		else if (!Q_stricmp(token, "g"))
		{
			while ((token = COM_ParseExt(&p, qfalse))[0])
			{
				const int i = atoi(token);
				if (i < 1 || i > ms_spawnCount || i > MS_MAX_SPAWN)
				{
					return "entity index out of range";
				}
				ms_rec[i].present = qfalse;
				ms_rec[i].gone = qtrue;
			}
		}
		else if (!Q_stricmp(token, "v"))
		{
			if (ms_numVars < MS_MAX_VARS)
			{
				Q_strncpyz(ms_vars[ms_numVars].name, COM_ParseExt(&p, qfalse), sizeof ms_vars[ms_numVars].name);
				Q_strncpyz(ms_vars[ms_numVars].data, COM_ParseExt(&p, qfalse), sizeof ms_vars[ms_numVars].data);
				ms_numVars++;
			}
		}
		else if (!Q_stricmp(token, "end"))
		{
			ended = qtrue;
			break;
		}
		SkipRestOfLine(&p);
	}
	if (fileId != id)
	{
		return "state of another checkpoint";
	}
	if (version < 1 || version > MS_VERSION)
	{
		return va("state version %i", version);
	}
	if (count != ms_spawnCount || hash != ms_spawnHash)
	{
		return va("the map's entities differ (%i / %i)", count, ms_spawnCount);
	}
	if (!ended)
	{
		return "state file cut short";
	}
	return NULL;
}

/*
-------------------------
putting it back
-------------------------
*/

// func_usable / func_wall (not START_OFF) open their area portal when they go and shut it when they come back
static qboolean MS_PortalToggles(const gentity_t* ent)
{
	return (MS_ClassIs(ent, "func_usable") || MS_ClassIs(ent, "func_wall")) && !(ent->spawnflags & 1) ? qtrue : qfalse;
}

// put one entity back as it was; qtrue if anything changed. settle: the second time (MS_SETTLE_TIME)
static qboolean MS_ApplyEntity(gentity_t* ent, const msRec_t* r, const qboolean settle)
{
	qboolean changed = qfalse;

	if (ent->s.eType == ET_ITEM && !settle)
	{
		return qfalse; // (an item finishes its spawn a few frames in: it is set at the second time)
	}

	// taken away
	if (r->nul & MS_NUL_USE && ent->use)
	{
		ent->use = 0;
		changed = qtrue;
	}
	if (r->nul & MS_NUL_TOUCH && ent->touch)
	{
		ent->touch = 0;
		changed = qtrue;
	}
	if (r->nul & MS_NUL_TARGETNAME && ent->targetname)
	{
		ent->targetname = NULL;
		changed = qtrue;
	}
	if (r->nul & MS_NUL_TARGET && ent->target)
	{
		ent->target = NULL;
		changed = qtrue;
	}

	// active or not, flags, count, health
	if ((ent->flags & FL_INACTIVE ? 1 : 0) != r->fl)
	{
		ent->flags = r->fl ? ent->flags | FL_INACTIVE : ent->flags & ~FL_INACTIVE;
		if (ent->s.eType == ET_PUSH_TRIGGER)
		{
			trigger_push_net(ent);
		}
		changed = qtrue;
	}
	if (ent->spawnflags != r->sf)
	{
		ent->spawnflags = r->sf;
		changed = qtrue;
	}
	if (ent->count != r->cnt)
	{
		ent->count = r->cnt;
		changed = qtrue;
	}
	if (ent->health != r->hp || (ent->takedamage ? 1 : 0) != r->td)
	{
		ent->health = r->hp;
		ent->takedamage = r->td ? qtrue : qfalse;
		changed = qtrue;
	}
	if (ent->s.eType == ET_MOVER && ent->s.frame != r->fr)
	{
		ent->s.frame = r->fr;
		changed = qtrue;
	}

	// shown or hidden, solid or not
	const int sv = ent->r.svFlags & SVF_NOCLIENT ? 1 : 0;
	const qboolean portal = MS_PortalToggles(ent);
	if (sv != r->sv && portal && r->sv)
	{
		trap->AdjustAreaPortalState((sharedEntity_t*)ent, qtrue); // (going: before its contents go, as func_usable_use)
	}
	if (sv != r->sv)
	{
		ent->r.svFlags = r->sv ? ent->r.svFlags | SVF_NOCLIENT : ent->r.svFlags & ~SVF_NOCLIENT;
		changed = qtrue;
	}
	if ((ent->s.eFlags & ~EF_TELEPORT_BIT) != r->ef)
	{
		ent->s.eFlags = r->ef | (ent->s.eFlags & EF_TELEPORT_BIT);
		changed = qtrue;
	}
	if (ent->r.contents != r->ct || ent->s.solid != r->so)
	{
		ent->r.contents = r->ct;
		ent->s.solid = r->so;
		changed = qtrue;
	}
	if (r->lk && !ent->r.linked)
	{
		trap->LinkEntity((sharedEntity_t*)ent);
		changed = qtrue;
	}
	else if (!r->lk && ent->r.linked)
	{
		trap->UnlinkEntity((sharedEntity_t*)ent);
		changed = qtrue;
	}
	else if (changed && ent->r.linked)
	{
		trap->LinkEntity((sharedEntity_t*)ent); // (contents changed)
	}
	if (sv != r->sv && portal && !r->sv)
	{
		trap->AdjustAreaPortalState((sharedEntity_t*)ent, qfalse); // (back: as func_wait_return_solid)
	}

	// doors open or shut (g_mover.c: the team, its area portal)
	if (MS_ClassIs(ent, "func_door") && !(ent->flags & FL_TEAMSLAVE) && ent->moverState != r->ms)
	{
		const int before = ent->moverState;
		G_MissionDoorRestore(ent, r->ms);
		changed |= ent->moverState != before ? qtrue : qfalse;
	}

	// a brush a script moved
	if (r->posOk && MS_ScriptMover(ent))
	{
		vec3_t o = { 0 }, a = { 0 };
		if (MS_Rest(&ent->s.pos, ent->r.currentOrigin, o) && Distance(o, r->o) > 0.5f)
		{
			vec3_t to = { 0 };
			VectorCopy(r->o, to);
			G_SetOrigin(ent, to);
			if (r->ms == MOVER_POS1 || r->ms == MOVER_POS2)
			{
				ent->moverState = r->ms;
			}
			changed = qtrue;
		}
		if (MS_Rest(&ent->s.apos, ent->r.currentAngles, a) && Distance(a, r->a) > 0.5f)
		{
			vec3_t to = { 0 };
			VectorCopy(r->a, to);
			G_SetAngles(ent, to);
			ent->s.apos.trType = TR_STATIONARY;
			ent->s.apos.trTime = 0;
			ent->s.apos.trDuration = 0;
			VectorClear(ent->s.apos.trDelta);
			changed = qtrue;
		}
		if (changed && ent->r.linked)
		{
			trap->LinkEntity((sharedEntity_t*)ent);
		}
	}

	// pending: an item's respawn (the second time, the item's spawn is done), a target_delay's fire (the first)
	if (r->pk == MS_PEND_RESPAWN && settle && ent->think != RespawnItem)
	{
		ent->think = RespawnItem;
		ent->nextthink = level.time + (r->pr > FRAMETIME ? r->pr : FRAMETIME);
		changed = qtrue;
	}
	else if (r->pk == MS_PEND_DELAY && !settle && ent->think != Think_Target_Delay)
	{
		ent->think = Think_Target_Delay;
		ent->nextthink = level.time + (r->pr > FRAMETIME ? r->pr : FRAMETIME);
		ent->activator = ent;
		changed = qtrue;
	}
	return changed;
}

// what goes away again: breakables open their area portal as they do when they break
static void MS_Remove(gentity_t* ent)
{
	if (MS_ClassIs(ent, "func_breakable") || MS_ClassIs(ent, "func_glass"))
	{
		trap->AdjustAreaPortalState((sharedEntity_t*)ent, qtrue);
	}
	G_FreeEntity(ent);
}

static void MS_ApplyVars(void)
{
	for (int i = 0; i < ms_numVars; i++)
	{
		G_MissionVarSet(ms_vars[i].name, ms_vars[i].data);
	}
}

// what a pass put back, by class (for the console line)
#define MS_MAX_TALLY	16
static struct
{
	const char* cls;
	int n;
} ms_tally[MS_MAX_TALLY];
static int ms_numTally;

static void MS_Tally(const gentity_t* ent)
{
	const char* cls = ent->classname ? ent->classname : "?";
	int i;
	for (i = 0; i < ms_numTally; i++)
	{
		if (!Q_stricmp(ms_tally[i].cls, cls))
		{
			break;
		}
	}
	if (i == ms_numTally)
	{
		if (ms_numTally == MS_MAX_TALLY)
		{
			return;
		}
		ms_tally[ms_numTally].cls = cls;
		ms_tally[ms_numTally].n = 0;
		ms_numTally++;
	}
	ms_tally[i].n++;
}

static const char* MS_TallyText(void)
{
	static char text[512];
	text[0] = 0;
	for (int i = 0; i < ms_numTally; i++)
	{
		Q_strcat(text, sizeof text, va("%s%s %i", i ? ", " : "", ms_tally[i].cls, ms_tally[i].n));
	}
	return text;
}

// the whole state over the map; settle: the second time
static void MS_Apply(const qboolean settle, int* goneOut, int* changedOut)
{
	static gentity_t* byIndex[MS_MAX_SPAWN + 1];
	int gone = 0, changed = 0;

	ms_numTally = 0;
	MS_Entities(byIndex);
	for (int i = 1; i <= ms_spawnCount && i <= MS_MAX_SPAWN; i++)
	{
		gentity_t* ent = byIndex[i];
		const msRec_t* r = &ms_rec[i];

		if (!ent || MS_Skipped(ent))
		{
			continue;
		}
		if (!r->present)
		{
			if (r->gone)
			{
				ms_startSet[i] = 1; // (there at the start of the checkpoint's map: gone from then on)
				MS_Tally(ent);
				MS_Remove(ent);
				gone++;
			}
			continue;
		}
		if (MS_ApplyEntity(ent, r, settle))
		{
			MS_Tally(ent);
			changed++;
		}
	}
	MS_ApplyVars();
	*goneOut = gone;
	*changedOut = changed;
}

// g_target.c G_MissionCheckpointLevelStart: this map start goes back to the checkpoint whose state has that id
void G_MissionStateRestore(const char* campaign, const int id)
{
	int gone = 0, changed = 0;

	MS_LevelCheck();
	ms_restoring = qfalse;
	if (!g_missionCheckpointState.integer)
	{
		return;
	}
	if (!id)
	{
		Com_Printf(S_COLOR_YELLOW "Missions: the save has no checkpoint state, the map starts fresh at the checkpoint\n");
		return;
	}
	const char* why = MS_Read(campaign, id);
	if (why)
	{
		Com_Printf(S_COLOR_YELLOW "Missions: checkpoint state not used (%s), the map starts fresh at the checkpoint\n",
			why);
		return;
	}
	MS_Apply(qfalse, &gone, &changed);
	ms_restoring = qtrue;
	Com_Printf("Missions: checkpoint state restored (missions/%s.state): %i entities gone, %i set, %i variables (%s)\n",
		campaign, gone, changed, ms_numVars, MS_TallyText());
}

// every frame (G_RunFrame)
void G_MissionStateThink(void)
{
	static gentity_t* byIndex[MS_MAX_SPAWN + 1];

	if (level.gametype != GT_SINGLE_PLAYER)
	{
		return;
	}
	MS_LevelCheck();
	if (!ms_settled && level.time - level.startTime >= MS_SETTLE_TIME)
	{
		ms_settled = qtrue;
		if (ms_restoring)
		{
			// the map's start scripts have run: the state once more over what they set up
			int gone = 0, changed = 0;
			ms_restoring = qfalse;
			MS_Apply(qtrue, &gone, &changed);
			Com_Printf("Missions: checkpoint state settled: %i entities set again (%s)\n", changed, MS_TallyText());
		}
		MS_Entities(byIndex);
		for (int i = 1; i <= ms_spawnCount && i <= MS_MAX_SPAWN; i++)
		{
			if (byIndex[i])
			{
				ms_startSet[i] = 1;
			}
		}
	}
	if (ms_pending && level.time >= ms_pendingTime && ms_settled)
	{
		char mapname[MAX_QPATH] = { 0 };
		ms_pending = qfalse;
		trap->Cvar_VariableStringBuffer("mapname", mapname, sizeof mapname);
		const int id = g_missionCheckpointState.integer ? MS_Write(G_MissionCampaign(mapname)) : 0;
		G_MissionCheckpointWrite(ms_pendingSpot, ms_pendingYaw, id);
	}
}
