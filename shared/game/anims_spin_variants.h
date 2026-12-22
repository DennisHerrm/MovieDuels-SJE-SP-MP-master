// MovieDuels 2026-12-22 - The transitions between two swings in which a figure of its own style turns once around.
//
// The Master set's spins are listed by their base anim (PM_SpinningSaberAnim: most of BOTH_T1_*, T5, T6 and T7, few of
// T2, T3 and T4). These are a style's own versions (game/anims_variants.h) of anims that turn nobody in the Master set,
// so the base anim must not be listed for everybody: only this style's figures play it with the whole body, the legs too
// while they run. The ones whose base anim is a spin already are here as well, so that the list is complete.
//
//   #define SPIN_VARIANT(x) x,
//   #include "game/anims_spin_variants.h"
//   #undef SPIN_VARIANT
//
// Read by BG_SpinningSaberAnimOfStyle (MP, bg_panimate.c) and G_SpinningSaberAnim (SP, NPC_stats.cpp).
// Anakin
SPIN_VARIANT(BOTH_T1__R__L_ANI)
SPIN_VARIANT(BOTH_T1_BR_TL_ANI)
SPIN_VARIANT(BOTH_T1_TL_BR_ANI)
SPIN_VARIANT(BOTH_T2__R__L_ANI)
SPIN_VARIANT(BOTH_T2_BR_TL_ANI)
SPIN_VARIANT(BOTH_T3__R__L_ANI)
SPIN_VARIANT(BOTH_T3_BR_TL_ANI)
SPIN_VARIANT(BOTH_T3_BL_TR_ANI)
SPIN_VARIANT(BOTH_T4__R__L_ANI)
SPIN_VARIANT(BOTH_T4_BR_TL_ANI)
// Dooku
SPIN_VARIANT(BOTH_T4__R__L_DOOKU)
SPIN_VARIANT(BOTH_T4_BR_TL_DOOKU)
SPIN_VARIANT(BOTH_T4__L__R_DOOKU)
SPIN_VARIANT(BOTH_T5__R__L_DOOKU)
SPIN_VARIANT(BOTH_T5_BR_TL_DOOKU)
SPIN_VARIANT(BOTH_T5_BL_TR_DOOKU)
SPIN_VARIANT(BOTH_T5__L__R_DOOKU)
// Kylo Ren
SPIN_VARIANT(BOTH_T1__R__L_REN)
SPIN_VARIANT(BOTH_T2__L__R_REN)
SPIN_VARIANT(BOTH_T3__R__L_REN)
// Luke
SPIN_VARIANT(BOTH_T1__R__L_LUKE)
SPIN_VARIANT(BOTH_T2_BR_TL_LUKE)
SPIN_VARIANT(BOTH_T3__R__L_LUKE)
// Obi-Wan (Episode III)
SPIN_VARIANT(BOTH_T2_BR_TL_OBI3)
SPIN_VARIANT(BOTH_T2_BL_TR_OBI3)
SPIN_VARIANT(BOTH_T3__R__L_OBI3)
SPIN_VARIANT(BOTH_T3_BR_TL_OBI3)
SPIN_VARIANT(BOTH_T5_BL_TR_OBI3)
// Rey
SPIN_VARIANT(BOTH_T2_BR_TL_REY)
SPIN_VARIANT(BOTH_T3__R__L_REY)
// Maul
SPIN_VARIANT(BOTH_T7__L__R_MAUL)
SPIN_VARIANT(BOTH_T7_TL_BR_MAUL)
// Darth Vader
SPIN_VARIANT(BOTH_T2__L__R_VADER)
SPIN_VARIANT(BOTH_T3_TL_BR_VADER)
SPIN_VARIANT(BOTH_T4_BL_TR_VADER)
