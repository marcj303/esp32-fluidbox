#pragma once

#include "sim.h"

// Draws one frame of the fluid, band by band, straight to the panel.
//
// The renderer is a plain software rasteriser: it projects each particle
// through a pinhole camera, picks a colour from a precomputed ramp, and fills
// a disc. There is no framebuffer for the whole screen; see display.h.

void render_init(void);

// Makes the next frame send every band, for a panel whose contents were lost.
void render_invalidate(void);

// Selects the next colour band count, 1 to 3, then 1 again, and returns it.
// Pass it to sim_dye_split(). Before the first render_random_hues() call,
// each count has fixed hues. After it, the base hue does not change. The next
// frame applies it. Call from one task only.
int render_next_band_count(void);

// Steps the hues to new ones, using seed for a small random offset. The band
// count does not change. The next frame applies it. Call from the same task
// as render_next_band_count().
void render_random_hues(uint32_t seed);

// Takes a snapshot of the simulation and paints it. Blocks until the last
// band has been handed to the DMA engine.
void render_frame(void);
