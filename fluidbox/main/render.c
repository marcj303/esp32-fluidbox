#include "render.h"

#include <math.h>
#include <string.h>

#include "config.h"
#include "display.h"

// The panel takes RGB565 with the bytes the other way round from how the CPU
// stores a uint16, so every colour is byte swapped once, up front.
#define SWAP16(v) ((uint16_t)((((v) >> 8) & 0xFF) | (((v) & 0xFF) << 8)))

#define BAND_PIXELS (LCD_H_RES * BAND_ROWS)

// sim_dye_split() tags each particle 0 to DYE_COUNT - 1.
#define DYE_COUNT 3
#define LUT_SIZE (DEPTH_LEVELS * SPEED_LEVELS)

static uint16_t s_color_lut[DYE_COUNT][LUT_SIZE];
static uint16_t s_highlight_lut[DYE_COUNT][LUT_SIZE];

// Half-width of a filled disc, indexed by radius then by row offset.
static uint8_t s_disc_span[DISC_MAX_R + 1][2 * DISC_MAX_R + 1];

// Which bands any particle falls in, this frame and last. A band that is empty
// now and was empty last frame is already black on the panel, so it needs
// neither clearing nor transmitting. With the fluid pooled in the bottom third
// of the screen that removes most of the frame, and since the panel transfer is
// what paces the loop, the frame rate goes up by roughly the same proportion.
static bool s_band_used[BAND_COUNT];
static bool s_band_used_prev[BAND_COUNT];

// Projected particles for the current frame.
static sim_particle_view_t s_snapshot[PARTICLE_MAX];
static int16_t s_sx[PARTICLE_MAX];
static int16_t s_sy[PARTICLE_MAX];
static uint8_t s_sr[PARTICLE_MAX];
static uint16_t s_sc[PARTICLE_MAX];
static uint16_t s_sh[PARTICLE_MAX];

static inline uint16_t rgb565(int r, int g, int b)
{
    if (r < 0) r = 0; else if (r > 255) r = 255;
    if (g < 0) g = 0; else if (g > 255) g = 255;
    if (b < 0) b = 0; else if (b > 255) b = 255;
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// Speed ramps: still fluid takes the first stop and brightens through the
// middle stops as it moves. White is the top of every ramp only, so it reads
// as spray thrown off by a genuinely hard shake rather than as ordinary motion.
#define RAMP_STOPS 4

enum {
    RAMP_WATER,
    RAMP_LAVA,
    RAMP_SLIME,
    RAMP_CYAN,
    RAMP_MAGENTA,
    RAMP_YELLOW,
    RAMP_COUNT
};

static const float s_ramp_t[RAMP_STOPS] = {0.00f, 0.45f, 0.78f, 1.00f};

static const uint8_t s_ramps[RAMP_COUNT][RAMP_STOPS][3] = {
    [RAMP_WATER] = {{10, 45, 165}, {40, 125, 235}, {150, 205, 250}, {255, 255, 255}},
    [RAMP_LAVA] = {{120, 15, 0}, {220, 60, 0}, {255, 170, 30}, {255, 255, 255}},
    [RAMP_SLIME] = {{20, 110, 20}, {70, 200, 40}, {180, 245, 110}, {255, 255, 255}},
    [RAMP_CYAN] = {{0, 85, 105}, {0, 200, 225}, {150, 240, 250}, {255, 255, 255}},
    [RAMP_MAGENTA] = {{105, 0, 90}, {220, 20, 190}, {250, 150, 235}, {255, 255, 255}},
    [RAMP_YELLOW] = {{115, 95, 0}, {235, 210, 0}, {255, 240, 140}, {255, 255, 255}},
};

// A colour mode splits the fluid into dyes bands and picks one ramp per dye.
// A palette has one dye. Every mode fills all DYE_COUNT ramps, because particles
// keep the tags of the previous mode until the simulation splits them again.
typedef struct {
    const char *name;
    uint8_t dyes;
    uint8_t ramp[DYE_COUNT];
} color_mode_t;

static const color_mode_t s_modes[] = {
    {"water", 1, {RAMP_WATER, RAMP_WATER, RAMP_WATER}},
    {"lava", 1, {RAMP_LAVA, RAMP_LAVA, RAMP_LAVA}},
    {"slime", 1, {RAMP_SLIME, RAMP_SLIME, RAMP_SLIME}},
    {"dye", 2, {RAMP_WATER, RAMP_LAVA, RAMP_LAVA}},
    {"cmy", 3, {RAMP_CYAN, RAMP_MAGENTA, RAMP_YELLOW}},
};

#define MODE_COUNT ((int)(sizeof(s_modes) / sizeof(s_modes[0])))

// OKLCH lightness and largest chroma of the first three stops of a random-hue
// ramp. Every hue gets the same lightness, so no hue looks darker than another.
// The lightness matches the fixed ramps. Yellows come out mustard at the lower
// stops, because yellow needs a high lightness. The last stop is white.
static const float s_hue_lc[RAMP_STOPS - 1][2] = {{0.40f, 0.20f}, {0.62f, 0.20f}, {0.85f, 0.12f}};

// Chroma drops in these steps until a colour fits in sRGB.
#define CHROMA_STEP 0.005f
#define DEG_TO_RAD 0.0174532925f

// Each random hue steps this far round from the last. Steps by the golden
// angle never come back close to an earlier hue, and many of them cover the
// circle evenly. The seed adds up to HUE_JITTER either way.
#define GOLDEN_ANGLE 137.508f
#define HUE_JITTER 25.0f

// Written only by render_next_color_mode() and render_random_hues(), from one
// task. Read only by the render task.
static volatile int s_mode_request;
// Zero selects the fixed ramps of the mode. Any other value seeds random hues.
static volatile uint32_t s_hue_seed_request;
// The mode and seed the LUTs hold. Render task only.
static int s_mode;
static uint32_t s_hue_seed;
// OKLCH hue in degrees of the first dye on screen. Render task only.
static float s_hue_base;

// OKLab to linear sRGB. The matrices are from Bjorn Ottosson, "A perceptual
// color space for image processing" (2020).
static void oklab_to_linear(float lum, float a, float b, float out[3])
{
    const float l = lum + 0.3963377774f * a + 0.2158037573f * b;
    const float m = lum - 0.1055613458f * a - 0.0638541728f * b;
    const float s = lum - 0.0894841775f * a - 1.2914855480f * b;
    const float l3 = l * l * l, m3 = m * m * m, s3 = s * s * s;
    out[0] = 4.0767416621f * l3 - 3.3077115913f * m3 + 0.2309699292f * s3;
    out[1] = -1.2684380046f * l3 + 2.6097574011f * m3 - 0.3413193965f * s3;
    out[2] = -0.0041960863f * l3 - 0.7034186147f * m3 + 1.7076147010f * s3;
}

// The sRGB transfer curve, linear light to encoded.
static float srgb_encode(float x)
{
    return (x <= 0.0031308f) ? 12.92f * x : 1.055f * powf(x, 1.0f / 2.4f) - 0.055f;
}

// lum and chroma in OKLCH units, h in degrees. The chroma drops until the
// colour fits in sRGB, so the hue and lightness hold.
static void oklch_to_rgb(float lum, float chroma, float h, uint8_t out[3])
{
    const float ca = cosf(h * DEG_TO_RAD);
    const float sa = sinf(h * DEG_TO_RAD);
    float rgb[3];
    for (;;) {
        oklab_to_linear(lum, chroma * ca, chroma * sa, rgb);
        const bool fits = rgb[0] >= 0.0f && rgb[0] <= 1.0f && rgb[1] >= 0.0f &&
                          rgb[1] <= 1.0f && rgb[2] >= 0.0f && rgb[2] <= 1.0f;
        if (fits || chroma <= 0.0f) {
            break;
        }
        chroma = fmaxf(chroma - CHROMA_STEP, 0.0f);
    }
    for (int k = 0; k < 3; k++) {
        const float x = fminf(fmaxf(rgb[k], 0.0f), 1.0f);
        out[k] = (uint8_t)(srgb_encode(x) * 255.0f + 0.5f);
    }
}

// The sRGB transfer curve, encoded to linear light.
static float srgb_decode(float x)
{
    return (x <= 0.04045f) ? x / 12.92f : powf((x + 0.055f) / 1.055f, 2.4f);
}

// The OKLCH hue in degrees of an sRGB colour. Inverse of oklch_to_rgb(), with
// the matrices from the same source.
static float rgb_to_oklch_hue(const uint8_t rgb[3])
{
    const float r = srgb_decode(rgb[0] / 255.0f);
    const float g = srgb_decode(rgb[1] / 255.0f);
    const float b = srgb_decode(rgb[2] / 255.0f);
    const float l = cbrtf(0.4122214708f * r + 0.5363325363f * g + 0.0514459929f * b);
    const float m = cbrtf(0.2119034982f * r + 0.6806995451f * g + 0.1073969566f * b);
    const float s = cbrtf(0.0883024619f * r + 0.2817188376f * g + 0.6299787005f * b);
    const float lab_a = 1.9779984951f * l - 2.4285922050f * m + 0.4505937099f * s;
    const float lab_b = 0.0259040371f * l + 0.7827717662f * m - 0.8086757660f * s;
    const float h = atan2f(lab_b, lab_a) / DEG_TO_RAD;
    return (h < 0.0f) ? h + 360.0f : h;
}

// The hue of a fixed mode: its first dye at the second ramp stop.
static float mode_hue(int mode)
{
    return rgb_to_oklch_hue(s_ramps[s_modes[mode].ramp[0]][1]);
}

static void hue_ramp(float hue, uint8_t out[RAMP_STOPS][3])
{
    for (int s = 0; s < RAMP_STOPS - 1; s++) {
        oklch_to_rgb(s_hue_lc[s][0], s_hue_lc[s][1], hue, out[s]);
    }
    memset(out[RAMP_STOPS - 1], 255, 3);
}

// Fills the ramp of each dye for the current mode and seed.
static void mode_ramps(uint8_t out[DYE_COUNT][RAMP_STOPS][3])
{
    const color_mode_t *mode = &s_modes[s_mode];
    if (s_hue_seed == 0) {
        for (int dye = 0; dye < DYE_COUNT; dye++) {
            memcpy(out[dye], s_ramps[mode->ramp[dye]], sizeof(out[dye]));
        }
        return;
    }

    // The dyes of a mode take hues spaced evenly round the circle, so they
    // contrast. Ramps past the mode's dye count repeat the first.
    for (int dye = 0; dye < DYE_COUNT; dye++) {
        const int k = (dye < mode->dyes) ? dye : 0;
        const float hue = s_hue_base + 360.0f * (float)k / (float)mode->dyes;
        hue_ramp(fmodf(hue, 360.0f), out[dye]);
    }
}

static void speed_color(const uint8_t stops[RAMP_STOPS][3], float t, int *r, int *g, int *b)
{
    if (t <= 0.0f) {
        *r = stops[0][0]; *g = stops[0][1]; *b = stops[0][2];
        return;
    }

    for (int s = 0; s < RAMP_STOPS - 1; s++) {
        if (t <= s_ramp_t[s + 1]) {
            const float f = (t - s_ramp_t[s]) / (s_ramp_t[s + 1] - s_ramp_t[s]);
            *r = (int)(stops[s][0] + f * (stops[s + 1][0] - stops[s][0]));
            *g = (int)(stops[s][1] + f * (stops[s + 1][1] - stops[s][1]));
            *b = (int)(stops[s][2] + f * (stops[s + 1][2] - stops[s][2]));
            return;
        }
    }

    *r = stops[RAMP_STOPS - 1][0];
    *g = stops[RAMP_STOPS - 1][1];
    *b = stops[RAMP_STOPS - 1][2];
}

// One table per dye covering every combination of depth and speed, so
// per-particle colouring is a single array read with no float maths.
static void build_color_lut(void)
{
    uint8_t ramps[DYE_COUNT][RAMP_STOPS][3];
    mode_ramps(ramps);

    for (int d = 0; d < DEPTH_LEVELS; d++) {
        // Particles further into the case are darker, which is most of what
        // sells the depth on a flat screen.
        const float depth_t = (DEPTH_LEVELS > 1) ? (float)d / (float)(DEPTH_LEVELS - 1) : 0.0f;
        const float dim = DEPTH_DIM_MIN + (1.0f - DEPTH_DIM_MIN) * (1.0f - depth_t);

        for (int s = 0; s < SPEED_LEVELS; s++) {
            const float linear =
                (SPEED_LEVELS > 1) ? (float)s / (float)(SPEED_LEVELS - 1) : 0.0f;
            // The curve lives in the table, so the per-particle lookup stays a
            // plain multiply.
            const float speed_t = powf(linear, SPEED_COLOR_GAMMA);

            for (int dye = 0; dye < DYE_COUNT; dye++) {
                int r, g, b;
                speed_color(ramps[dye], speed_t, &r, &g, &b);
                s_color_lut[dye][d * SPEED_LEVELS + s] =
                    SWAP16(rgb565((int)(r * dim), (int)(g * dim), (int)(b * dim)));

                // The specular dot: the same colour lifted towards white, then
                // dimmed by depth like everything else.
                const float lift = HIGHLIGHT_LIFT;
                const int hr = (int)((r + (255 - r) * lift) * dim);
                const int hg = (int)((g + (255 - g) * lift) * dim);
                const int hb = (int)((b + (255 - b) * lift) * dim);
                s_highlight_lut[dye][d * SPEED_LEVELS + s] = SWAP16(rgb565(hr, hg, hb));
            }
        }
    }
}

const char *render_next_color_mode(void)
{
    const int next = (s_mode_request + 1) % MODE_COUNT;
    s_hue_seed_request = 0;
    s_mode_request = next;
    return s_modes[next].name;
}

int render_dye_count(void)
{
    return s_modes[s_mode_request].dyes;
}

void render_random_hues(uint32_t seed)
{
    s_hue_seed_request = (seed != 0) ? seed : 1;
}

static void build_disc_spans(void)
{
    for (int r = 0; r <= DISC_MAX_R; r++) {
        for (int dy = -r; dy <= r; dy++) {
            const float w = sqrtf((float)(r * r - dy * dy));
            s_disc_span[r][dy + r] = (uint8_t)(w + 0.5f);
        }
    }
}

static inline void project(float x, float y, float z, int *out_x, int *out_y, float *out_scale)
{
    const float s = PROJ_FOCAL / (PROJ_FOCAL + z);
    *out_x = (int)((BOX_W * 0.5f) + (x - BOX_W * 0.5f) * s + 0.5f);
    *out_y = (int)((BOX_H * 0.5f) + (y - BOX_H * 0.5f) * s + 0.5f);
    *out_scale = s;
}

void render_init(void)
{
    s_hue_base = mode_hue(s_mode);
    build_color_lut();
    build_disc_spans();

    // The panel's contents are undefined until we have written every band once,
    // so the first frame must not skip any.
    render_invalidate();
}

void render_invalidate(void)
{
    for (int b = 0; b < BAND_COUNT; b++) {
        s_band_used_prev[b] = true;
    }
}

static inline void draw_disc(uint16_t *buf, int band_y0, int cx, int cy, int r, uint16_t color)
{
    if (r < 1) r = 1;
    if (r > DISC_MAX_R) r = DISC_MAX_R;

    const uint8_t *spans = s_disc_span[r];

    int dy0 = -r;
    int dy1 = r;
    // Clip vertically to the band before touching any pixels.
    if (cy + dy0 < band_y0) dy0 = band_y0 - cy;
    if (cy + dy1 >= band_y0 + BAND_ROWS) dy1 = band_y0 + BAND_ROWS - 1 - cy;

    for (int dy = dy0; dy <= dy1; dy++) {
        const int hw = spans[dy + r];
        int x0 = cx - hw;
        int x1 = cx + hw;
        if (x0 < 0) x0 = 0;
        if (x1 >= LCD_H_RES) x1 = LCD_H_RES - 1;
        if (x0 > x1) {
            continue;
        }

        uint16_t *row = buf + (cy + dy - band_y0) * LCD_H_RES;
        for (int x = x0; x <= x1; x++) {
            row[x] = color;
        }
    }
}

static void project_all(int n)
{
    const float speed_scale = (float)(SPEED_LEVELS - 1) / SPEED_COLOR_MAX;
    const float depth_scale = (float)(DEPTH_LEVELS - 1) / BOX_D;

    memset(s_band_used, 0, sizeof(s_band_used));

    for (int i = 0; i < n; i++) {
        int sx, sy;
        float scale;
        project(s_snapshot[i].x, s_snapshot[i].y, s_snapshot[i].z, &sx, &sy, &scale);

        s_sx[i] = (int16_t)sx;
        s_sy[i] = (int16_t)sy;

        int r = (int)(PARTICLE_RADIUS_PX * scale + 0.5f);
        if (r < 1) r = 1;
        if (r > DISC_MAX_R) r = DISC_MAX_R;
        s_sr[i] = (uint8_t)r;

        int sl = (int)(s_snapshot[i].speed * speed_scale);
        if (sl < 0) sl = 0;
        if (sl > SPEED_LEVELS - 1) sl = SPEED_LEVELS - 1;

        int dl = (int)(s_snapshot[i].z * depth_scale + 0.5f);
        if (dl < 0) dl = 0;
        if (dl > DEPTH_LEVELS - 1) dl = DEPTH_LEVELS - 1;

        const int dye = (s_snapshot[i].dye < DYE_COUNT) ? s_snapshot[i].dye : 0;
        const int lut = dl * SPEED_LEVELS + sl;
        s_sc[i] = s_color_lut[dye][lut];
        s_sh[i] = s_highlight_lut[dye][lut];

        // The highlight sits up and left of the disc by r/3 with radius r/2, so
        // it never reaches beyond the disc's own rows and this extent covers
        // both.
        const int top = sy - r;
        const int bot = sy + r;
        if (bot < 0 || top >= LCD_V_RES) {
            continue;
        }
        const int b0 = (top < 0) ? 0 : top / BAND_ROWS;
        const int b1 = (bot >= LCD_V_RES) ? (BAND_COUNT - 1) : bot / BAND_ROWS;
        for (int b = b0; b <= b1; b++) {
            s_band_used[b] = true;
        }
    }
}

void render_frame(void)
{
    // A read between the writer's two stores builds a mixed state for one
    // frame. The next frame sees the difference and builds again.
    const int mode = s_mode_request;
    const uint32_t hue_seed = s_hue_seed_request;
    if (mode != s_mode || hue_seed != s_hue_seed) {
        if (hue_seed == 0) {
            s_hue_base = mode_hue(mode);
        } else if (hue_seed != s_hue_seed) {
            const float jitter = (float)(hue_seed % 1001u) * (HUE_JITTER / 500.0f) - HUE_JITTER;
            s_hue_base = fmodf(s_hue_base + GOLDEN_ANGLE + jitter + 360.0f, 360.0f);
        }
        s_mode = mode;
        s_hue_seed = hue_seed;
        build_color_lut();
    }

    const int n = sim_snapshot(s_snapshot, PARTICLE_MAX);
    project_all(n);

    for (int band = 0; band < BAND_COUNT; band++) {
        // Empty now and empty last time means the panel is already showing black
        // here, so there is nothing to send.
        if (!s_band_used[band] && !s_band_used_prev[band]) {
            continue;
        }

        const int band_y0 = band * BAND_ROWS;
        const int band_y1 = band_y0 + BAND_ROWS;

        uint16_t *buf = display_acquire_band();

        // Nothing is drawn but the fluid: no box, no wall, no frame. The
        // enclosure exists only in the physics, and reads purely from how the
        // particles pile up against it.
        memset(buf, 0, BAND_PIXELS * sizeof(uint16_t));

        // Reaching here with nothing to draw means the band held fluid last
        // frame and does not now: the clear above is the whole job.
        if (!s_band_used[band]) {
            display_flush_band(band, buf);
            continue;
        }

        // The simulation publishes particles sorted by depth ascending, so
        // walking backwards paints far particles first and near ones over the
        // top of them.
        for (int i = n - 1; i >= 0; i--) {
            const int r = s_sr[i];
            const int cy = s_sy[i];
            if (cy + r < band_y0 || cy - r >= band_y1) {
                continue;
            }
            draw_disc(buf, band_y0, s_sx[i], cy, r, s_sc[i]);

#if HIGHLIGHT_ENABLE
            // Offset up and left, so every particle is lit from the same
            // direction and the whole body of fluid looks rounded.
            if (r >= 3) {
                draw_disc(buf, band_y0, s_sx[i] - r / 3, cy - r / 3, r / 2, s_sh[i]);
            }
#endif
        }

        display_flush_band(band, buf);
    }

    memcpy(s_band_used_prev, s_band_used, sizeof(s_band_used));
}
