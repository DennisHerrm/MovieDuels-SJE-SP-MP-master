/*
===========================================================================
Rigid body physics of the things (DH 2026-12-10): Jolt Physics (lib/JoltPhysics, MIT licence) for the crates - they
tip over, roll, lie aslant, stack and fall as in a modern game. One world per game module (SP and MP each have their
own); the game code (g_things) decides what is a body and reads back where it is. This file knows nothing of the
game: what it needs from the engine comes through mdPhysImport_t.

Units are the game's (1 unit = 1 inch); inside it works in metres. Angles are the game's (pitch, yaw, roll in degrees).
An entity has at most one body, found by its entity number. A body's place is the entity's origin: for a box, the
box is given by mins/maxs around that origin (a crate's model stands on its origin, the box above it).
===========================================================================
*/
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mdPhysImport_s
{
	void (*Print)(const char* text);
	int (*ReadFile)(const char* path, void** buffer); // the whole file; its length, < 0: not there
	void (*FreeFile)(void* buffer);
} mdPhysImport_t;

#define MDP_WORLD (-2) // the map itself, in a contact

typedef struct mdPhysContact_s
{
	int entA, entB; // the entities that met (MDP_WORLD: the map)
	float speed; // how fast they came together (units / s, along the normal)
	float point[3];
	float normal[3]; // from A towards B
	int lead; // who came at whom: 0 A (it hit B), 1 B
} mdPhysContact_t;

// the world: once per module load / at its end
int MDP_Start(const mdPhysImport_t* imp);
void MDP_Stop(void);

// the map's solid brushes and curved surfaces (those with one of 'solid_contents') as the ground and walls; the bodies
// are kept.
// The number of brushes taken (< 0: the map could not be read).
int MDP_LoadMap(const char* bsp_path, int solid_contents);
void MDP_ClearAll(void); // the map and every body gone (a new level)
int MDP_MapLoaded(void);

// bodies. 'dynamic' 0: kinematic - it goes where it is put and pushes the others, nothing moves it (a player, a door,
// a thing that has not been touched yet); 1: dynamic - gravity, hits, friction move it. Angles are always those the
// entity is drawn with; a box is made as given (mins/maxs as it stands now, in the world's axes) and drawn turned as
// 'angles' then - a crate the map turned by its yaw keeps that look while its box starts upright.
int MDP_AddBox(int ent, const float origin[3], const float angles[3], const float mins[3], const float maxs[3], float mass,
	int dynamic);
int MDP_AddBrushModel(int ent, int model, const float origin[3], const float angles[3]); // an inline model *n, kinematic
int MDP_Has(int ent);
int MDP_IsDynamic(int ent);
void MDP_Remove(int ent);
void MDP_MakeDynamic(int ent, int dynamic);
void MDP_MoveTo(int ent, const float origin[3], const float angles[3], float dt); // kinematic: there in dt seconds
void MDP_Teleport(int ent, const float origin[3], const float angles[3]);
void MDP_Get(int ent, float origin[3], float angles[3], float vel[3]); // (any but origin may be 0)
void MDP_GetBounds(int ent, float mins[3], float maxs[3]); // the box round it as it lies, around its origin
void MDP_GetCentre(int ent, float centre[3]);
// a box's own size and turn: half its length, width, height (units) and its angles as it lies - without the look the map gave
// it (MDP_Get's angles are how it is drawn). 0: no box. Its middle is the middle of MDP_GetBounds' box.
int MDP_GetBox(int ent, float half[3], float angles[3]);
float MDP_Mass(int ent); // what a body the physics moves weighs (kg; 0: none)
int MDP_Awake(int ent);
void MDP_Wake(int ent);
void MDP_SetVelocity(int ent, const float vel[3]);
void MDP_AddVelocity(int ent, const float vel[3]);
void MDP_Kick(int ent, const float dv[3], const float point[3]); // a speed change (units / s) as of a blow at 'point'
// a steady force (kg units / s^2) at 'point' through the next MDP_Step - all its steps, as its own weight - such as a weight
// standing on it. Asleep, it is woken by it only with 'wake' (else it rests as it is).
void MDP_Press(int ent, const float force[3], const float point[3], int wake);
// the same, a shove rather than a blow: it turns faster by it as far as 'most_turn' (degrees / s), no further
void MDP_Shove(int ent, const float dv[3], const float point[3], float most_turn);
void MDP_ScaleSpin(int ent, float scale); // its turning slowed (held things)
void MDP_SetGravityFactor(int ent, float factor);
void MDP_SetFriction(int ent, float friction); // (a player's box: 0 - he does not drag the crate he walks on)

// one game frame: dt seconds, the game's gravity (units / s^2)
void MDP_Step(float dt, float gravity);

// the contacts that began in the last step (hits), at most 'most'
int MDP_Contacts(mdPhysContact_t* out, int most);

#ifdef __cplusplus
}
#endif
