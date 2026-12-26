/*
===========================================================================
Copyright (C) 2013 - 2015, MovieDuels contributors

This file is part of the MovieDuels source code.

MovieDuels is free software; you can redistribute it and/or modify it
under the terms of the GNU General Public License version 2 as
published by the Free Software Foundation.
===========================================================================
*/

// md_fourarmspin.h -- General Grievous' held spin attack with four sabers (2026-12-26)
#pragma once

// With his four sabers lit both attack buttons are not the dual kata but a spin he holds: his two upper sabers whirl in front
// of him (BOTH_GRIEV4_SPIN_START once, BOTH_GRIEV4_SPIN as long as both buttons are down and he has Force,
// BOTH_GRIEV4_SPIN_END once), and he can turn and run in every direction with it: the torso plays the spin through, only the
// legs change (bg_pmove.c PM_FourArmSpin). It is the dual kata's saber move, LS_DUAL_SPIN_PROTECT(_GRIEVOUS), for everything
// that asks what he is doing. What comes from in front of him, blades and bolts, does not get through; his back is open.
#define MD_SPIN_FORCE_START	25		// the Force points he needs to begin
#define MD_SPIN_FORCE_RATE	50		// ... and the ms one of them lasts: 5 s with 100 (g_grievous.c G_FourArmSpinForce)
#define MD_SPIN_NPC_TIME	2500	// an NPC or a bot does not pay: he spins for so long (ms)
#define MD_SPIN_GUARD_DOT	0.7071f	// in front: 45 degrees to each side

static inline qboolean MD_FourArmSpinAnim(const int anim)
{
	return anim == BOTH_GRIEV4_SPIN_START || anim == BOTH_GRIEV4_SPIN || anim == BOTH_GRIEV4_SPIN_END ? qtrue : qfalse;
}

// His jump attack with four sabers (2026-12-26): the leap with the overhead slash, BOTH_FORCELEAP2_T__B_ as his own clip
// (_GRIEV4), in the dual jump attack's place (bg_pmove.c PM_FourArmJumpAttack). The sabers come down as he lands, with frame
// 23 of 51 (everybody else's: 28 of 45), so it does its damage earlier in the clip.
#define MD_LEAP_LAND_TIME	0.67f	// s from the start of the clip to that frame: he is in the air for so long
#define MD_LEAP_FORWARD		250.0f
#define MD_LEAP_HIT_FROM	0.30f	// the damage part of the clip
#define MD_LEAP_HIT_TO		0.60f
#define MD_LEAP_HIT_START	300		// ... and its first ms

static inline qboolean MD_FourArmStyle(const playerState_t* ps)
{
#ifdef SP_GAME
	return ps->clientNum >= 0 && ps->clientNum < MAX_GENTITIES && g_entities[ps->clientNum].client
		&& g_entities[ps->clientNum].client->animationstyle == CS_GRIEVOUS4 ? qtrue : qfalse;
#else
	return ps->animStyle == ANIMSTYLE_GRIEVOUS4 ? qtrue : qfalse;
#endif
}
