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
// of him (BOTH_GRIEV4_SPIN_START once, BOTH_GRIEV4_SPIN as long as both buttons are down and he has stamina,
// BOTH_GRIEV4_SPIN_END once), and he can turn and run in every direction with it: the torso plays the spin through, only the
// legs change (bg_pmove.c PM_FourArmSpin). It is the dual kata's saber move, LS_DUAL_SPIN_PROTECT(_GRIEVOUS), for everything
// that asks what he is doing. What comes from in front of him, blades and bolts, does not get through; his back is open.
#define MD_SPIN_FUEL_START	25		// stamina (playerState sprintFuel, 0 .. 100) he needs to begin
#define MD_SPIN_FUEL_RATE	50		// ... and the ms one point of it lasts: 5 s with all of it (g_main.c)
#define MD_SPIN_NPC_TIME	2500	// an NPC or a bot has no stamina: he spins for so long (ms)
#define MD_SPIN_GUARD_DOT	0.7071f	// in front: 45 degrees to each side

static inline qboolean MD_FourArmSpinAnim(const int anim)
{
	return anim == BOTH_GRIEV4_SPIN_START || anim == BOTH_GRIEV4_SPIN || anim == BOTH_GRIEV4_SPIN_END ? qtrue : qfalse;
}
