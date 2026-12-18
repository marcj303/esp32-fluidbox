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

// Selects the next colour mode and returns its name. The next frame applies
// it. Call from one task only.
const char *render_next_color_mode(void);

// The number of dyes of the mode render_next_color_mode() last selected. Pass
// it to sim_dye_split(). Call from the same task as render_next_color_mode().
int render_dye_count(void);

// Builds the ramps of the current mode from random hues derived from seed. The
// next frame applies it. render_next_color_mode() returns to the fixed ramps.
// Call from the same task as render_next_color_mode().
void render_random_hues(uint32_t seed);

// Takes a snapshot of the simulation and paints it. Blocks until the last
// band has been handed to the DMA engine.
void render_frame(void);
