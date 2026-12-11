/*
===========================================================================
Things (DH 2026-12-08): what lies or stands in a map can be lifted, carried, thrown and stacked - see g_things.c
===========================================================================
*/
#pragma once

typedef enum thingKind_e
{
	THING_NONE,
	THING_ITEM, // a pick-up item
	THING_OBJECT, // a model the map lets fall (misc_model_breakable with "gravity")
	THING_PROP // a small solid model that stands on something (it becomes an OBJECT when it is first taken)
} thingKind_t;

void G_ThingsReset(void);
thingKind_t G_ThingKind(const gentity_t* ent);
void G_ThingMiddle(const gentity_t* ent, vec3_t middle);
qboolean G_ThingClaim(gentity_t* ent);
qboolean G_ThingPushable(const gentity_t* ent, const gentity_t* pusher);
qboolean G_ThingPushed(gentity_t* ent, const gentity_t* pusher);
qboolean G_ThingHold(gentity_t* ent, const gentity_t* holder, const vec3_t to);
qboolean G_ThingTake(gentity_t* ent, const gentity_t* holder);
qboolean G_ThingHoldGrip(gentity_t* ent, const gentity_t* holder, const vec3_t eye, const vec3_t hand, const vec3_t dir, qboolean carry);
qboolean G_ThingHeldBy(const gentity_t* ent, const gentity_t* holder);
qboolean G_ThingInHand(const gentity_t* holder, const gentity_t* ent);
void G_ThingLetGo(gentity_t* ent);
qboolean G_ThingGripEnd(gentity_t* ent, const gentity_t* holder);
qboolean G_ThingRun(gentity_t* ent);
qboolean G_ThingVelocity(const gentity_t* ent, vec3_t vel); // a thing held or in motion: its speed (qfalse: none, or at rest)
qboolean G_ThingsShoveFrom(const gentity_t* who, const vec3_t mins, const vec3_t maxs); // one getting up shoves a thing off his place (qtrue: none there)
void G_ThingBlast(gentity_t* ent, const vec3_t origin, float points); // an explosion's push (g_thingPhysics 2)
gentity_t* G_ThingFindAim(const gentity_t* self, const vec3_t eye, const vec3_t forward, float range);
