// Renders one FluidBox frame on the host and writes it to stdout as a PPM.
//
// This compiles the real render.c, so what you see is exactly what the panel
// would show. It exists so box geometry — corner radius, perspective, the
// wireframe, the back wall — can be checked and tuned without a flash cycle.
//
// Usage: preview [particles] [bands] [seed] > frame.ppm
//
// With 0 particles you get the empty box, which is the clearest way to look at
// the frame itself. Bands is the colour band count, 1 to 3. A non-zero seed
// steps the hues once, as a hard shake does.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "render.h"
#include "sim.h"

#define BAND_PIXELS (LCD_H_RES * BAND_ROWS)

static uint16_t s_bands[2][BAND_PIXELS];
static uint16_t s_frame[LCD_V_RES * LCD_H_RES];

static int s_particle_count;
static int s_color_bands = 1;

uint16_t *display_acquire_band(void)
{
    static unsigned next;
    return s_bands[next++ & 1];
}

int display_flush_band(int band_index, const uint16_t *buffer)
{
    const int y0 = band_index * BAND_ROWS;
    int rows = BAND_ROWS;
    if (y0 + rows > LCD_V_RES) {
        rows = LCD_V_RES - y0;
    }
    memcpy(&s_frame[y0 * LCD_H_RES], buffer, (size_t)rows * LCD_H_RES * sizeof(uint16_t));
    return 0;
}

// Stands in for the solver: a lattice at the rest spacing filling the lower part
// of the box, which is enough to judge whether neighbouring particles read as
// one body of liquid or as separate dots.
int sim_snapshot(sim_particle_view_t *out, int max)
{
    const int n = s_particle_count < max ? s_particle_count : max;
    const float step = REST_SPACING;
    const int per_row = (int)((BOX_W - 40.0f) / step);
    const int layers_z = (int)((BOX_D - 20.0f) / step);
    const int per_layer = per_row * (layers_z > 0 ? layers_z : 1);

    for (int i = 0; i < n; i++) {
        const int layer = i / per_layer;
        const int rem = i % per_layer;
        out[i].x = 20.0f + (float)(rem % per_row) * step;
        out[i].y = BOX_H - 20.0f - (float)layer * step;
        out[i].z = 10.0f + (float)(rem / per_row) * step;
        out[i].speed = 60;
        out[i].dye = (uint8_t)(out[i].x * (float)s_color_bands / BOX_W);
    }
    return n;
}

int main(int argc, char **argv)
{
    s_particle_count = (argc > 1) ? atoi(argv[1]) : 0;
    const int bands = (argc > 2) ? atoi(argv[2]) : 1;

    render_init();
    while (s_color_bands < bands && s_color_bands < 3) {
        s_color_bands = render_next_band_count();
    }
    fprintf(stderr, "colour bands %d\n", s_color_bands);
    const unsigned long seed = (argc > 3) ? strtoul(argv[3], NULL, 0) : 0;
    if (seed != 0) {
        render_random_hues((uint32_t)seed);
    }
    render_frame();

    printf("P6\n%d %d\n255\n", LCD_H_RES, LCD_V_RES);
    for (int i = 0; i < LCD_V_RES * LCD_H_RES; i++) {
        // The renderer stores RGB565 byte-swapped for the panel, so undo that
        // before unpacking.
        const uint16_t v = (uint16_t)((s_frame[i] >> 8) | (s_frame[i] << 8));
        const unsigned char rgb[3] = {
            (unsigned char)(((v >> 11) & 0x1F) * 255 / 31),
            (unsigned char)(((v >> 5) & 0x3F) * 255 / 63),
            (unsigned char)((v & 0x1F) * 255 / 31),
        };
        fwrite(rgb, 1, 3, stdout);
    }
    return 0;
}
