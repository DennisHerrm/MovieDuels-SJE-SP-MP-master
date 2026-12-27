/*
===========================================================================
Copyright (C) 2013 - 2015, MovieDuels contributors

This file is part of the MovieDuels source code.

MovieDuels is free software; you can redistribute it and/or modify it
under the terms of the GNU General Public License version 2 as
published by the Free Software Foundation.
===========================================================================
*/

// md_force.h -- a figure's own Force clips for each of its saber stances (2026-12-27)
#pragma once

// The figures with stances of their own use the Force out of each of them: a clip begins and ends on the stance it is for
// (md_force_clips.h). The code asks for the power's clip as before (BOTH_FORCEPUSH, or a figure's BOTH_FORCEPUSH_VADER) and takes
// what BG_ForceClip makes of it. Who has no clip of his own for the stance he is in gets what he asked for.
// Whoever wants to know which power's pose an anim is compares MD_ForceBaseAnim with the standard clip.
static inline qboolean MD_ForceClipAnim(const int anim)
{
	return anim >= BOTH_FORCEGRIP_HOLD_0_ANI && anim <= BOTH_MINDTRICK_7_YODA ? qtrue : qfalse;
}

// bg_panimate.c. The standard clip of the Force power this one is a figure's version of (BOTH_FORCEPUSH_3_ANI,
// BOTH_FORCEPUSH_VADER -> BOTH_FORCEPUSH), any other anim itself
int MD_ForceBaseAnim(int anim);

// He holds somebody or something in a grip (BOTH_FORCEGRIP_OLD: MP's pose for it with a lit saber)
static inline qboolean MD_GripAnim(const int anim)
{
	const int base = MD_ForceBaseAnim(anim);
	return base == BOTH_FORCEGRIP_HOLD || base == BOTH_FORCEGRIP_OLD ? qtrue : qfalse;
}

// Lightning out of both hands: it costs more and hurts more, and it comes out of both hands
static inline qboolean MD_TwoHandedLightningAnim(const int anim)
{
	switch (MD_ForceBaseAnim(anim))
	{
	case BOTH_FORCE_2HANDEDLIGHTNING:
	case BOTH_FORCE_2HANDEDLIGHTNING_OLD:
	case BOTH_FORCE_2HANDEDLIGHTNING_NEW:
	case BOTH_FORCE_2HANDEDLIGHTNING_START:
	case BOTH_FORCE_2HANDEDLIGHTNING_HOLD:
	case BOTH_FORCE_2HANDEDLIGHTNING_RELEASE:
		return qtrue;
	default:
		return qfalse;
	}
}

// bg_pmove.c. BG_HasForceClip: the figure has a clip of its own for this power, for the stance it is in (or for the pose it holds)
#ifdef SP_GAME
qboolean BG_HasForceClip(const gentity_t* ent, int anim);
int BG_ForceClip(const gentity_t* ent, int anim);
#else
qboolean BG_HasForceClip(const playerState_t* ps, const animation_t* animations, int anim);
int BG_ForceClip(const playerState_t* ps, const animation_t* animations, int anim);
#endif
