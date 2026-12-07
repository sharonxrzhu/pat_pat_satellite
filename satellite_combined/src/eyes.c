// The satellite's eyes. AI-written, see README.md.
#include "eyes.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#define W 128
#define H 64
#define EYE_W 36.0f
#define EYE_H 40.0f
#define EYE_R 10.0f
#define EYE_GAP 14.0f
#define GAZE_PIXELS 10.0f // v2 portrait: a full glance (and the startled eye, 44 wide) stays inside the 64-px screen
#define EASE_MS 100.0f // shapes close about 63 % of the way to their target in this time
#define BLINK_MS 150u

const char *const eyes_mood_names[MOOD_COUNT] = {"idle",    "search",   "turn",  "happy",
                                                 "worried", "startled", "tired", "fault"};

// One eye's shape. Every field eases toward its target.
typedef struct {
    float x, y;    // centre offset from the eye's home, pixels
    float w, h, r; // size and corner radius
    float lid;     // 0 open .. 1 the top half cut off flat (tired)
    float slant;   // 0 .. 1 lid sloping down to the outer corner (worried)
    float smile;   // 0 .. 1 the bottom cut away in an arch (happy)
} shape_t;

static struct {
    bool started;
    uint32_t last_ms;
    shape_t now[2]; // [0] left eye, [1] right eye, as seen on the screen
    uint32_t next_blink, blink_start;
    bool double_blink;
    uint32_t next_glance;
    float glance_x, glance_y;
    uint32_t seed;
} e;

// --- drawing ----------------------------------------------------------------------------------------

static void pixel(uint8_t *f, int x, int y, bool on) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    uint8_t mask = (uint8_t)(1u << (y & 7));
    if (on) f[x + (y / 8) * W] |= mask;
    else f[x + (y / 8) * W] &= (uint8_t)~mask;
}

static void rounded_box(uint8_t *f, int x0, int y0, int w, int h, int r, bool on) {
    if (w <= 0 || h <= 0) return;
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;
    for (int y = 0; y < h; y++) {
        int inset = 0;
        int from_edge = y < r ? r - y : (y >= h - r ? y - (h - r) + 1 : 0);
        if (from_edge > 0) inset = r - (int)sqrtf((float)(r * r - from_edge * from_edge));
        for (int x = inset; x < w - inset; x++) pixel(f, x0 + x, y0 + y, on);
    }
}

static void disc(uint8_t *f, int cx, int cy, int r, bool on) {
    for (int dy = -r; dy <= r; dy++)
        for (int dx = -r; dx <= r; dx++)
            if (dx * dx + dy * dy <= r * r + r) pixel(f, cx + dx, cy + dy, on); // + r: no lone pixel at the top
}

static void line(uint8_t *f, int x0, int y0, int x1, int y1, int thick, bool on) {
    int steps = abs(x1 - x0) > abs(y1 - y0) ? abs(x1 - x0) : abs(y1 - y0);
    if (steps == 0) steps = 1;
    for (int i = 0; i <= steps; i++) {
        int x = x0 + (x1 - x0) * i / steps, y = y0 + (y1 - y0) * i / steps;
        for (int dy = -thick / 2; dy <= thick / 2; dy++)
            for (int dx = -thick / 2; dx <= thick / 2; dx++) pixel(f, x + dx, y + dy, on);
    }
}

static void cross(uint8_t *f, int cx, int cy) {
    line(f, cx - 13, cy - 13, cx + 13, cy + 13, 5, true);
    line(f, cx + 13, cy - 13, cx - 13, cy + 13, 5, true);
}

static float eye_home(int side) {
    return W / 2.0f + (side ? 1.0f : -1.0f) * (EYE_W + EYE_GAP) / 2.0f;
}

// side: 0 left eye, 1 right eye. `squeeze` 0..1 is how shut the blink is.
static void draw_eye(uint8_t *f, int side, const shape_t *s, float squeeze) {
    float cx = eye_home(side) + s->x, cy = H / 2.0f + s->y;
    float h = s->h * (1.0f - squeeze) + 3.0f * squeeze; // a blink flattens to a 3 px line
    int x0 = (int)lroundf(cx - s->w / 2), y0 = (int)lroundf(cy - h / 2);
    int w = (int)lroundf(s->w), hh = (int)lroundf(h);
    rounded_box(f, x0, y0, w, hh, (int)lroundf(fminf(s->r, h / 2)), true);

    // Tired: a flat lid over the top
    int cut = (int)lroundf(s->lid * (float)hh * 0.5f);
    if (cut > 0) rounded_box(f, x0 - 1, y0 - 1, w + 2, cut + 1, 0, false);

    // Worried: the lid slopes down toward the outer corner (left for the left eye)
    if (s->slant > 0.02f) {
        for (int i = 0; i < w; i++) {
            float t = side ? (float)i / (float)w : 1.0f - (float)i / (float)w; // 1 at the outer edge
            int depth = (int)lroundf(s->slant * (float)hh * 0.6f * t);
            for (int y = 0; y < depth; y++) pixel(f, x0 + i, y0 + y, false);
        }
    }

    // Happy: a big dark disc pushed up from below leaves the arch of a smiling eye
    if (s->smile > 0.02f) {
        int r = (int)lroundf(s->w * 0.9f);
        int disc_y = (int)lroundf(cy + h / 2 + (float)r - s->smile * h * 0.62f);
        disc(f, (int)lroundf(cx), disc_y, r, false);
    }
}

// --- what each mood looks like ----------------------------------------------------------------------

static uint32_t next_random(void) {
    e.seed = e.seed * 1664525u + 1013904223u;
    return e.seed >> 8;
}

static float random_between(float lo, float hi) {
    return lo + (hi - lo) * (float)(next_random() & 0xFFFF) / 65535.0f;
}

static void target_shapes(shape_t t[2], mood_t mood, float gaze, uint32_t ms) {
    float gy = 0.0f;
    if (mood == MOOD_SEARCH) {
        gaze = sinf((float)ms * 0.0022f);
    } else if (mood == MOOD_IDLE || mood == MOOD_TIRED) {
        // Look somewhere new every 1.5 to 4 s, often back to the middle
        if ((int32_t)(ms - e.next_glance) >= 0) {
            bool centre = (next_random() % 3) == 0;
            e.glance_x = centre ? 0.0f : random_between(-1.0f, 1.0f);
            e.glance_y = centre ? 0.0f : random_between(-6.0f, 6.0f);
            e.next_glance = ms + (uint32_t)random_between(1500.0f, 4000.0f);
        }
        gaze = e.glance_x;
        gy = e.glance_y;
    }
    gaze = fmaxf(-1.0f, fminf(1.0f, gaze));

    for (int side = 0; side < 2; side++) {
        shape_t *s = &t[side];
        *s = (shape_t){.x = gaze * GAZE_PIXELS, .y = gy, .w = EYE_W, .h = EYE_H, .r = EYE_R};
        // Curious: the eye on the side being looked at grows, the other shrinks a little
        float toward = side ? gaze : -gaze; // +1 when looking this eye's way
        if (mood != MOOD_HAPPY && mood != MOOD_STARTLED) {
            s->h += 6.0f * fmaxf(toward, 0.0f) - 4.0f * fmaxf(-toward, 0.0f);
            s->w += 3.0f * fmaxf(toward, 0.0f);
        }
        switch (mood) {
        case MOOD_TURN:
            s->h += 2.0f;
            break;
        case MOOD_HAPPY:
            s->smile = 1.0f;
            break;
        case MOOD_WORRIED:
            s->slant = 0.8f;
            s->h -= 4.0f;
            break;
        case MOOD_STARTLED:
            s->w = 44.0f, s->h = 50.0f, s->r = 18.0f;
            break;
        case MOOD_TIRED:
            s->lid = 1.0f;
            s->y += 4.0f;
            break;
        default:
            break;
        }
    }
}

static float ease(float now, float target, float k) {
    return now + (target - now) * k;
}

// 0 open .. 1 shut. Blinks every 2.5 to 5.5 s, one in four a double blink.
static float blink(uint32_t ms, mood_t mood) {
    if (mood == MOOD_STARTLED) return 0.0f; // too surprised to blink
    if ((int32_t)(ms - e.next_blink) >= 0) {
        e.blink_start = ms;
        e.double_blink = (next_random() & 3u) == 0;
        e.next_blink = ms + (uint32_t)random_between(2500.0f, 5500.0f);
    }
    uint32_t t = ms - e.blink_start;
    if (e.double_blink && t >= BLINK_MS + 90u && t < 2u * BLINK_MS + 90u) t -= BLINK_MS + 90u;
    if (t >= BLINK_MS) return 0.0f;
    float half = BLINK_MS / 2.0f;
    return 1.0f - fabsf((float)t - half) / half;
}

void eyes_reset(void) {
    e.started = false;
}

void eyes_draw(uint8_t *frame, mood_t mood, float gaze, uint32_t ms) {
    memset(frame, 0, EYES_FRAME_BYTES);
    if ((unsigned)mood >= MOOD_COUNT) mood = MOOD_IDLE;

    if (!e.started) {
        e.seed = 2026u;
        e.next_blink = ms + 2000u;
        e.blink_start = ms - 10000u;
        e.next_glance = ms + 1500u;
        e.glance_x = e.glance_y = 0.0f;
    }
    shape_t target[2];
    target_shapes(target, mood, gaze, ms);
    if (!e.started) {
        e.now[0] = target[0], e.now[1] = target[1];
        e.started = true;
    } else {
        float dt = (float)(uint32_t)(ms - e.last_ms);
        if (dt > 500.0f) dt = 500.0f;
        float k = 1.0f - expf(-dt / EASE_MS);
        for (int side = 0; side < 2; side++) {
            shape_t *n = &e.now[side], *t = &target[side];
            n->x = ease(n->x, t->x, k), n->y = ease(n->y, t->y, k);
            n->w = ease(n->w, t->w, k), n->h = ease(n->h, t->h, k), n->r = ease(n->r, t->r, k);
            n->lid = ease(n->lid, t->lid, k), n->slant = ease(n->slant, t->slant, k);
            n->smile = ease(n->smile, t->smile, k);
        }
    }
    e.last_ms = ms;

    if (mood == MOOD_FAULT) { // no easing into crosses: a fault should look sudden
        cross(frame, (int)eye_home(0), H / 2);
        cross(frame, (int)eye_home(1), H / 2);
        return;
    }
    float squeeze = blink(ms, mood);
    draw_eye(frame, 0, &e.now[0], squeeze);
    draw_eye(frame, 1, &e.now[1], squeeze);
}
