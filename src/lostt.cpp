#include <lv2/core/lv2.h>

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LOS_TT_URI "urn:ttlab:lv2:lostt"
#define TWO_PI 6.28318530717958647692f
// Durations in seconds. Event sequences use a shared 48 kHz reference clock.
constexpr float kBrakeMin = .012f, kBrakeRange = 1.6f, kReturn = .012f;
constexpr float kSnag = 2480.f/48000.f, kSide = .00008f;

enum PortIndex {
    PORT_IN_L = 0,
    PORT_IN_R = 1,
    PORT_OUT_L = 2,
    PORT_OUT_R = 3,
    PORT_MODEL = 4,
    PORT_WOW = 5,
    PORT_FLUTTER = 6,
    PORT_SATURATE = 7,
    PORT_FAILURE = 8,
    PORT_VOLUME = 9,
    PORT_DRY = 10,
    PORT_NOISE = 11,
    PORT_AUX_MODE = 12,
    PORT_AUX_ACTIVE = 13,
    PORT_AUX_ONSET = 14,
    PORT_SPREAD = 15,
    PORT_DRY_TYPE = 16,
    PORT_DROP_BYPASS = 17,
    PORT_SNAG_BYPASS = 18,
    PORT_HUM_BYPASS = 19,
    PORT_HISS_LEVEL = 20,
    PORT_MECH_LEVEL = 21,
    PORT_MECH_TYPE = 22,
    PORT_CRINKLE_POP_LEVEL = 23,
    PORT_INPUT_GAIN_MODE = 24,
    PORT_COUNT = 25
};

enum ControlIndex {
    CTRL_MODEL = 0,
    CTRL_WOW,
    CTRL_FLUTTER,
    CTRL_SATURATE,
    CTRL_FAILURE,
    CTRL_VOLUME,
    CTRL_DRY,
    CTRL_NOISE,
    CTRL_AUX_MODE,
    CTRL_AUX_ACTIVE,
    CTRL_AUX_ONSET,
    CTRL_SPREAD,
    CTRL_DRY_TYPE,
    CTRL_DROP_BYPASS,
    CTRL_SNAG_BYPASS,
    CTRL_HUM_BYPASS,
    CTRL_HISS_LEVEL,
    CTRL_MECH_LEVEL,
    CTRL_MECH_TYPE,
    CTRL_CRINKLE_POP_LEVEL,
    CTRL_INPUT_GAIN_MODE,
    CTRL_COUNT
};

typedef struct {
    float drive;
    float comp;
    float lp_hz;
    float hp_hz;
    float wow_ms;
    float wow_rate;
    float flutter_ms;
    float flutter_rate;
    float hiss;
    float mech;
    float dropout;
    float snag;
    float crackle;
    float width;
    float crush;
} TapeProfile;

static const TapeProfile kProfiles[12] = {
    {1.16f, 0.58f, 13200.0f, 55.0f, 2.6f, 0.34f, 0.34f, 6.8f, 0.16f, 0.18f, 0.16f, 0.14f, 0.07f, 1.05f, 0.00f},
    {1.30f, 0.50f, 9600.0f, 42.0f, 1.6f, 0.24f, 0.22f, 4.6f, 0.13f, 0.10f, 0.09f, 0.08f, 0.05f, 1.00f, 0.00f},
    {1.10f, 0.64f, 7100.0f, 130.0f, 2.1f, 0.42f, 0.42f, 8.5f, 0.20f, 0.09f, 0.18f, 0.14f, 0.06f, 0.90f, 0.00f},
    {1.40f, 0.80f, 5200.0f, 240.0f, 2.3f, 0.50f, 0.35f, 7.0f, 0.21f, 0.07f, 0.23f, 0.11f, 0.09f, 0.86f, 0.00f},
    {1.56f, 0.86f, 4200.0f, 190.0f, 4.2f, 0.74f, 0.86f, 9.2f, 0.28f, 0.10f, 0.45f, 0.30f, 0.17f, 0.80f, 0.03f},
    {1.20f, 0.38f, 9000.0f, 68.0f, 1.8f, 0.30f, 0.28f, 5.8f, 0.15f, 0.11f, 0.10f, 0.10f, 0.05f, 0.96f, 0.00f},
    {1.65f, 0.70f, 6400.0f, 120.0f, 5.8f, 0.96f, 1.20f, 10.5f, 0.32f, 0.12f, 0.85f, 0.75f, 0.28f, 0.76f, 0.10f},
    {1.08f, 0.30f, 15000.0f, 30.0f, 0.9f, 0.16f, 0.10f, 3.6f, 0.09f, 0.09f, 0.03f, 0.03f, 0.03f, 1.12f, 0.00f},
    {1.22f, 0.62f, 9800.0f, 58.0f, 2.7f, 0.40f, 0.31f, 6.0f, 0.17f, 0.16f, 0.22f, 0.18f, 0.08f, 1.02f, 0.00f},
    {1.44f, 0.54f, 7800.0f, 82.0f, 1.8f, 0.35f, 0.28f, 5.2f, 0.19f, 0.11f, 0.16f, 0.14f, 0.12f, 0.93f, 0.02f},
    {1.34f, 0.52f, 7200.0f, 88.0f, 3.7f, 0.60f, 0.74f, 9.0f, 0.24f, 0.11f, 0.30f, 0.24f, 0.15f, 0.88f, 0.03f},
    {1.38f, 0.24f, 17800.0f, 24.0f, 0.0f, 0.05f, 0.0f, 0.08f, 0.06f, 0.02f, 0.01f, 0.01f, 0.02f, 1.00f, 0.88f}
};

typedef struct {
    float* in_l;
    float* in_r;
    float* out_l;
    float* out_r;
    const float* control[PORT_COUNT];

    double sample_rate;
    float inv_sample_rate;

    float target[CTRL_COUNT];
    float smooth[CTRL_COUNT];

    float *delay_l, *delay_r;
    uint32_t size, center, limited, events, event_rng;
    double clock, lag;
    float brake_step, returning, snag_target, dry_hp_l, dry_hp_r, dry_lp_l, dry_lp_r;
    float wow_c, flutter_c, snag_c, drop_c, recover_c, crack_c;
    TapeProfile profile;
    // Log ratios depend only on adjacent profiles. Prepare them off the audio path.
    TapeProfile log_ratios[sizeof(kProfiles)/sizeof(kProfiles[0])];
    float last_model;
    uint32_t write_idx;

    float wow_value;
    float wow_target;
    uint32_t wow_count;

    float flutter_value;
    float flutter_target;
    uint32_t flutter_count;

    float aux_env;
    float transport;

    float lp_l;
    float lp_r;
    float hp_l;
    float hp_r;

    float comp_env;

    uint32_t drop_count_l;
    uint32_t drop_count_r;
    float drop_gain_l;
    float drop_gain_r;
    float drop_target_l;
    float drop_target_r;

    uint32_t snag_count;
    float snag_offset;

    uint32_t crackle_count;
    float crackle_env;

    float hiss_lp_l;
    float hiss_lp_r;
    float mech_lp;

    float hum_phase1;
    float hum_phase2;

    uint32_t crush_count;
    float crush_hold_l;
    float crush_hold_r;

    uint32_t noise_state;
} LosTT;

static inline float clampf(const float x, const float lo, const float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static inline float sanitize(const float x) {
    return isfinite(x) ? x : 0.0f;
}

static inline float soft_sat(const float x) {
    const float v = sanitize(x);
    return v / (1.0f + fabsf(v));
}

static inline float port_value(const float* p, const float fallback) {
    return p && isfinite(*p) ? *p : fallback;
}

static inline float quantize01(float x) {
    x = clampf(x, 0.0f, 1.0f);
    return floorf((x * 100.0f) + 0.5f) * 0.01f;
}

static inline float bool01(float x) {
    x = clampf(x, 0.0f, 1.0f);
    return (x >= 0.5f) ? 1.0f : 0.0f;
}

static inline int select3(const float x) {
    int v = (int)floorf(x + 0.5f);
    if (v < 0) {
        v = 0;
    }
    if (v > 2) {
        v = 2;
    }
    return v;
}

static inline float lerpf(const float a, const float b, const float t) {
    return a + (b - a) * t;
}

static inline float random01(LosTT* s) {
    s->event_rng = s->event_rng * 1664525u + 1013904223u;
    return (s->event_rng >> 8) * (1.f / 16777216.f);
}

static inline float lcg_noise(LosTT* self) {
    self->noise_state = self->noise_state * 1664525u + 1013904223u;
    const uint32_t v = (self->noise_state >> 8u) & 0x00FFFFFFu;
    return ((float)v * (1.0f / 8388608.0f)) - 1.0f;
}

static inline float one_pole_coeff(const float hz, const float sr) {
    const float c = clampf(hz, 10.0f, 20000.0f);
    return expf(-TWO_PI * c / sr);
}

static inline float hp_process(float* state, const float x, const float coeff) {
    const float blend = 1.0f - coeff;
    *state += (x - *state) * blend;
    return x - *state;
}

static inline float lp_process(float* state, const float x, const float coeff) {
    const float blend = 1.0f - coeff;
    *state += (x - *state) * blend;
    return *state;
}

static inline float read_delay(LosTT* s, const float* buf, double delay) {
    if (!(delay >= 0 && delay <= s->size-2)) {
        ++s->limited;
        delay = delay > 0 ? s->size-2 : 0;
    }
    const uint32_t n = (uint32_t)delay;
    const uint32_t j = s->write_idx >= n ? s->write_idx-n : s->size-(n-s->write_idx);
    const uint32_t prev = j ? j-1 : s->size-1;
    return sanitize(lerpf(buf[j],buf[prev],(float)(delay-n)));
}

// Event lengths are in reference ticks, independent of host block size and rate.
static void failures(LosTT* s, const TapeProfile& p, float f, bool drop, bool snag, float pop) {
    if (!drop) s->drop_count_l = s->drop_count_r = 0;
    if (!snag) s->snag_count = 0;
    s->clock += 48000. / s->sample_rate;
    while (s->clock >= 1.) {
        s->clock -= 1.;
        auto dropout = [&](uint32_t& ticks, float& gain) {
            if (ticks) --ticks;
            else if (drop && random01(s) < p.dropout*f*.0043f) {
                ticks = 8u + (uint32_t)(random01(s)*(3000.f+f*6000.f));
                gain = .02f + random01(s)*.30f;
                ++s->events;
            }
        };
        dropout(s->drop_count_l,s->drop_target_l);
        dropout(s->drop_count_r,s->drop_target_r);
        if (s->snag_count) --s->snag_count;
        else if (snag && random01(s) < p.snag*f*.00205f) {
            s->snag_count = 8u + (uint32_t)(random01(s)*(300.f+f*2600.f));
            s->snag_target = random01(s)*kSnag*f;
            ++s->events;
        }
        if (s->crackle_count) --s->crackle_count;
        else if (random01(s) < p.crackle*pop*f*.0026f) {
            s->crackle_count = 3u + (uint32_t)(random01(s)*150.f);
            s->crackle_env = .7f + random01(s)*.3f;
            ++s->events;
        }
    }
    s->snag_offset += ((s->snag_count ? s->snag_target : 0.f)-s->snag_offset)*s->snag_c;
}

static float geometric(float a,float log_ratio,float t) {
    return t == 0.f ? a : a*expf(t*log_ratio);
}

static inline float bits_quant(const float x, const int bits) {
    int b = bits;
    if (b < 3) {
        b = 3;
    }
    if (b > 16) {
        b = 16;
    }
    const int levels = 1 << (b - 1);
    const float c = clampf(x, -1.0f, 1.0f);
    return roundf(c * levels) / levels;
}

static inline float volume_gain(const float x) {
    const float v = clampf(x, 0.0f, 1.0f);
    return v * 2.0f;
}

static inline float dry_gain_mode(const int dry_mode) {
    switch (dry_mode) {
        case 0:
            return 0.0f;
        case 1:
            return 0.25f;
        default:
            return 1.0f;
    }
}

static inline float noise_gain_mode(const int noise_mode) {
    switch (noise_mode) {
        case 0:
            return 0.0f;
        case 1:
            return 0.5f;
        default:
            return 1.0f;
    }
}

static inline float input_gain_mode(const int mode) {
    switch (mode) {
        case 0:
            return 1.0f;
        case 1:
            return 1.35f;
        default:
            return 2.15f;
    }
}

static inline float comp_gain(LosTT* self, const float in_abs, const float amount) {
    const float atk = 0.0010f + amount * 0.015f;
    const float rel = 0.0002f + amount * 0.0032f;
    if (in_abs > self->comp_env) {
        self->comp_env += (in_abs - self->comp_env) * (atk * 48000.f * self->inv_sample_rate);
    } else {
        self->comp_env += (in_abs - self->comp_env) * (rel * 48000.f * self->inv_sample_rate);
    }

    const float threshold = 0.52f - amount * 0.30f;
    const float over = clampf(self->comp_env - threshold, 0.0f, 4.0f);
    return 1.0f / (1.0f + over * (1.2f + amount * 4.5f));
}

static void morph_profile(const float model, TapeProfile* out, const TapeProfile* ratios) {
    const float x = clampf(model, 0.0f, 11.0f);
    int i = (int)floorf(x);
    if (i < 0) {
        i = 0;
    }
    if (i > 11) {
        i = 11;
    }
    const int j = (i < 11) ? (i + 1) : i;
    const float t = x - (float)i;
    const TapeProfile* a = &kProfiles[i];
    const TapeProfile* b = &kProfiles[j];

    out->drive = geometric(a->drive, ratios[i].drive, t);
    out->comp = lerpf(a->comp, b->comp, t);
    out->lp_hz = geometric(a->lp_hz, ratios[i].lp_hz, t);
    out->hp_hz = geometric(a->hp_hz, ratios[i].hp_hz, t);
    out->wow_ms = lerpf(a->wow_ms, b->wow_ms, t);
    out->wow_rate = geometric(a->wow_rate, ratios[i].wow_rate, t);
    out->flutter_ms = lerpf(a->flutter_ms, b->flutter_ms, t);
    out->flutter_rate = geometric(a->flutter_rate, ratios[i].flutter_rate, t);
    out->hiss = geometric(a->hiss, ratios[i].hiss, t);
    out->mech = geometric(a->mech, ratios[i].mech, t);
    out->dropout = lerpf(a->dropout, b->dropout, t);
    out->snag = lerpf(a->snag, b->snag, t);
    out->crackle = lerpf(a->crackle, b->crackle, t);
    out->width = geometric(a->width, ratios[i].width, t);
    out->crush = lerpf(a->crush, b->crush, t);
}

static void update_targets(LosTT* self) {
    self->target[CTRL_MODEL] = clampf(port_value(self->control[PORT_MODEL], 0.0f), 0.0f, 11.0f);
    self->target[CTRL_WOW] = quantize01(port_value(self->control[PORT_WOW], 0.35f));
    self->target[CTRL_FLUTTER] = quantize01(port_value(self->control[PORT_FLUTTER], 0.30f));
    self->target[CTRL_SATURATE] = quantize01(port_value(self->control[PORT_SATURATE], 0.40f));
    self->target[CTRL_FAILURE] = quantize01(port_value(self->control[PORT_FAILURE], 0.30f));
    self->target[CTRL_VOLUME] = quantize01(port_value(self->control[PORT_VOLUME], 0.50f));

    self->target[CTRL_DRY] = clampf(port_value(self->control[PORT_DRY], 0.0f), 0.0f, 2.0f);
    self->target[CTRL_NOISE] = clampf(port_value(self->control[PORT_NOISE], 1.0f), 0.0f, 2.0f);
    self->target[CTRL_AUX_MODE] = clampf(port_value(self->control[PORT_AUX_MODE], 0.0f), 0.0f, 2.0f);
    self->target[CTRL_AUX_ACTIVE] = bool01(port_value(self->control[PORT_AUX_ACTIVE], 0.0f));

    self->target[CTRL_AUX_ONSET] = quantize01(port_value(self->control[PORT_AUX_ONSET], 0.20f));
    self->target[CTRL_SPREAD] = quantize01(port_value(self->control[PORT_SPREAD], 0.45f));
    self->target[CTRL_DRY_TYPE] = quantize01(port_value(self->control[PORT_DRY_TYPE], 0.0f));
    self->target[CTRL_DROP_BYPASS] = bool01(port_value(self->control[PORT_DROP_BYPASS], 0.0f));
    self->target[CTRL_SNAG_BYPASS] = bool01(port_value(self->control[PORT_SNAG_BYPASS], 0.0f));
    self->target[CTRL_HUM_BYPASS] = bool01(port_value(self->control[PORT_HUM_BYPASS], 0.0f));

    self->target[CTRL_HISS_LEVEL] = quantize01(port_value(self->control[PORT_HISS_LEVEL], 0.50f));
    self->target[CTRL_MECH_LEVEL] = quantize01(port_value(self->control[PORT_MECH_LEVEL], 0.50f));
    self->target[CTRL_MECH_TYPE] = clampf(port_value(self->control[PORT_MECH_TYPE], 0.0f), -1.0f, 1.0f);
    self->target[CTRL_CRINKLE_POP_LEVEL] = quantize01(port_value(self->control[PORT_CRINKLE_POP_LEVEL], 0.45f));
    self->target[CTRL_INPUT_GAIN_MODE] = clampf(port_value(self->control[PORT_INPUT_GAIN_MODE], 1.0f), 0.0f, 2.0f);
}

static inline int is_bool_control(const int c) {
    return (c == CTRL_AUX_ACTIVE || c == CTRL_DROP_BYPASS || c == CTRL_SNAG_BYPASS || c == CTRL_HUM_BYPASS) ? 1 : 0;
}

static void reset_state(LosTT* self) {
    memset(self->delay_l, 0, 2ull*self->size*sizeof(float));
    self->dry_hp_l = self->dry_hp_r = self->dry_lp_l = self->dry_lp_r = 0;
    self->lag = self->clock = self->returning = self->snag_target = 0;
    self->last_model = -1;
    self->limited = self->events = 0;
    self->event_rng = 0x7BADB002u;
    self->write_idx = 0;

    self->wow_value = 0.0f;
    self->wow_target = 0.0f;
    self->wow_count = 1u;

    self->flutter_value = 0.0f;
    self->flutter_target = 0.0f;
    self->flutter_count = 1u;

    self->aux_env = 0.0f;
    self->transport = 1.0f;

    self->lp_l = 0.0f;
    self->lp_r = 0.0f;
    self->hp_l = 0.0f;
    self->hp_r = 0.0f;

    self->comp_env = 0.0f;

    self->drop_count_l = 0u;
    self->drop_count_r = 0u;
    self->drop_gain_l = 1.0f;
    self->drop_gain_r = 1.0f;
    self->drop_target_l = 1.0f;
    self->drop_target_r = 1.0f;

    self->snag_count = 0u;
    self->snag_offset = 0.0f;

    self->crackle_count = 0u;
    self->crackle_env = 0.0f;

    self->hiss_lp_l = 0.0f;
    self->hiss_lp_r = 0.0f;
    self->mech_lp = 0.0f;

    self->hum_phase1 = 0.0f;
    self->hum_phase2 = 0.0f;

    self->crush_count = 0u;
    self->crush_hold_l = 0.0f;
    self->crush_hold_r = 0.0f;

    self->noise_state = 0x7BADB002u;
}

static LV2_Handle instantiate(const LV2_Descriptor* descriptor,
                              double rate,
                              const char* bundle_path,
                              const LV2_Feature* const* features) {
    (void)descriptor;
    (void)bundle_path;
    (void)features;

    LosTT* self = (LosTT*)calloc(1u, sizeof(LosTT));
    if (!self) {
        return NULL;
    }

    self->sample_rate = (rate > 1000.0) ? rate : 48000.0;
    self->inv_sample_rate = 1.0f / (float)self->sample_rate;
    float wow = 0, flutter = 0;
    for (unsigned i=0; i+1<sizeof(kProfiles)/sizeof(kProfiles[0]); ++i) {
        const auto& a = kProfiles[i];
        const auto& b = kProfiles[i+1];
        auto& r = self->log_ratios[i];
        r.drive = logf(b.drive/a.drive);
        r.lp_hz = logf(b.lp_hz/a.lp_hz);
        r.hp_hz = logf(b.hp_hz/a.hp_hz);
        r.wow_rate = logf(b.wow_rate/a.wow_rate);
        r.flutter_rate = logf(b.flutter_rate/a.flutter_rate);
        r.hiss = logf(b.hiss/a.hiss);
        r.mech = logf(b.mech/a.mech);
        r.width = logf(b.width/a.width);
    }
    for (const auto& p : kProfiles) {
        wow = fmaxf(wow,p.wow_ms);
        flutter = fmaxf(flutter,p.flutter_ms);
    }
    // Both signs of modulation, positive snag, one full brake plus return,
    // two interpolation neighbours. No allocation inside run().
    const double center = ceil(((wow+flutter)*.001 + kSide)*self->sample_rate)+1;
    const double length = center*2 + ceil((kSnag+kBrakeMin+kBrakeRange+kReturn)*self->sample_rate)+4;
    if (!(length <= UINT32_MAX && length <= SIZE_MAX/(2*sizeof(float)))) {
        free(self);
        return NULL;
    }
    self->size = (uint32_t)length;
    self->center = (uint32_t)center;
    self->delay_l = (float*)calloc(self->size,2*sizeof(float));
    if (!self->delay_l) { free(self); return NULL; }
    self->delay_r = self->delay_l+self->size;
    auto blend = [rate=self->sample_rate](double a){return (float)(1.-pow(1.-a,48000./rate));};
    self->wow_c = blend(.0007);
    self->flutter_c = blend(.015);
    self->snag_c = blend(.0008);
    self->drop_c = blend(.06);
    self->recover_c = blend(.003);
    self->crack_c = 1.f-blend(.16);
    reset_state(self);
    return (LV2_Handle)self;
}

static void connect_port(LV2_Handle instance, uint32_t port, void* data) {
    LosTT* self = (LosTT*)instance;
    if (!self || port >= PORT_COUNT) {
        return;
    }

    switch (port) {
        case PORT_IN_L:
            self->in_l = (float*)data;
            break;
        case PORT_IN_R:
            self->in_r = (float*)data;
            break;
        case PORT_OUT_L:
            self->out_l = (float*)data;
            break;
        case PORT_OUT_R:
            self->out_r = (float*)data;
            break;
        default:
            self->control[port] = (const float*)data;
            break;
    }
}

static void activate(LV2_Handle instance) {
    LosTT* self = (LosTT*)instance;
    if (!self) {
        return;
    }

    update_targets(self);
    for (int i = 0; i < CTRL_COUNT; ++i) {
        self->smooth[i] = self->target[i];
    }
    reset_state(self);
}

// Keep the intermediate rounding used by the R1 ARM64 binary.
static inline float rounded_product(float x) {
#if defined(__GNUC__) && __GNUC__ >= 12 && !defined(__clang__)
    return __builtin_assoc_barrier(x);
#else
    volatile float value = x;
    return value;
#endif
}

static void run(LV2_Handle instance, uint32_t n_samples) {
    LosTT* self = (LosTT*)instance;
    if (!self || !self->in_l || !self->in_r || !self->out_l || !self->out_r) {
        return;
    }

    update_targets(self);

    const float smooth_coeff = expf(-1.0f / (0.012f * (float)self->sample_rate));
    const float smooth_blend = 1.0f - smooth_coeff;

    // LV2 controls are constant within a block. Skip only exact fixed
    // points of the original recurrence, even if they differ from target.
    if (!n_samples) return;
    unsigned moving[CTRL_COUNT], count = 0;
    for (unsigned c = 0; c < CTRL_COUNT; ++c) {
        float& v = self->smooth[c];
        if (is_bool_control(c)) v = self->target[c];
        else if (v + (self->target[c] - v) * smooth_blend != v)
            moving[count++] = c;
    }
    const bool drop_byp = self->smooth[CTRL_DROP_BYPASS] > .5f;
    const bool snag_byp = self->smooth[CTRL_SNAG_BYPASS] > .5f;
    const bool hum_byp = self->smooth[CTRL_HUM_BYPASS] > .5f;
    const float aux_target = self->smooth[CTRL_AUX_ACTIVE] > .5f ? 1.f : 0.f;
    float last_onset = -1.f, aux_blend = 0.f;
    float last_hp = 0.f, last_lp = 0.f, hp_c = 0.f, lp_c = 0.f;
    for (uint32_t i = 0; i < n_samples; ++i) {
        for (unsigned j = 0; j < count; ++j) {
            unsigned c = moving[j];
            self->smooth[c] += (self->target[c] - self->smooth[c]) * smooth_blend;
        }

        if (self->last_model != self->smooth[CTRL_MODEL]) {
            self->last_model = self->smooth[CTRL_MODEL];
            morph_profile(self->last_model, &self->profile, self->log_ratios);
        }
        const TapeProfile& p = self->profile;

        const float wow = self->smooth[CTRL_WOW];
        const float flutter = self->smooth[CTRL_FLUTTER];
        const float saturate = self->smooth[CTRL_SATURATE];
        float failure = self->smooth[CTRL_FAILURE];
        const float spread = self->smooth[CTRL_SPREAD];

        const int dry_mode = select3(self->smooth[CTRL_DRY]);
        const int noise_mode = select3(self->smooth[CTRL_NOISE]);
        const int aux_mode = select3(self->smooth[CTRL_AUX_MODE]);
        const int gain_mode = select3(self->smooth[CTRL_INPUT_GAIN_MODE]);

        const int dry_type = (self->smooth[CTRL_DRY_TYPE] > 0.5f) ? 1 : 0;

        const float onset = self->smooth[CTRL_AUX_ONSET];
        if (onset != last_onset) {
            const float sec = 0.001f + rounded_product(onset * 1.6f);
            aux_blend = 1.f - expf(-1.f / (sec * (float)self->sample_rate));
            last_onset = onset;
        }
        self->aux_env += (aux_target - self->aux_env) * aux_blend;
        const float aux_env = clampf(self->aux_env, 0.0f, 1.0f);

        if (aux_mode == 2) {
            if (aux_env > failure) {
                failure = aux_env;
            }
        }

        // Integrate lost distance. Lock the duration on press. A short
        // crossfade finishes before another brake can start.
        const bool stop = aux_mode == 0 && aux_target > 0;
        if (stop && self->returning == 0) {
            if (self->transport == 1)
                self->brake_step = self->inv_sample_rate/(kBrakeMin+rounded_product(kBrakeRange*onset));
            if (self->transport > 0) {
                self->transport = fmaxf(0,self->transport-self->brake_step);
                self->lag += 1.-self->transport;
            }
        } else if (self->transport < 1) {
            self->returning += self->inv_sample_rate/kReturn;
            self->lag += 1.-self->transport;
            if (self->returning >= 1) {
                self->returning = 0;
                self->lag = 0;
                self->transport = 1;
            }
        }
        const float transport = self->transport;
        const float fade = self->returning;
        const float pre_gain = input_gain_mode(gain_mode);
        const float sat_drive = (0.75f + saturate * 3.4f) * p.drive;

        if (self->wow_count == 0u) {
            const float sec = 0.05f + (1.2f / (0.15f + p.wow_rate * (0.5f + wow * 2.0f)));
            self->wow_count = (uint32_t)(sec * (float)self->sample_rate);
            if (self->wow_count < 1u) {
                self->wow_count = 1u;
            }
            self->wow_target = lcg_noise(self);
        }
        self->wow_count--;
        self->wow_value += (self->wow_target - self->wow_value) * self->wow_c;

        if (self->flutter_count == 0u) {
            const float sec = 0.005f + (0.11f / (0.3f + p.flutter_rate * (0.5f + flutter * 2.2f)));
            self->flutter_count = (uint32_t)(sec * (float)self->sample_rate);
            if (self->flutter_count < 1u) {
                self->flutter_count = 1u;
            }
            self->flutter_target = lcg_noise(self);
        }
        self->flutter_count--;
        self->flutter_value += (self->flutter_target - self->flutter_value) * self->flutter_c;

        failures(self,p,failure,!drop_byp,!snag_byp,self->smooth[CTRL_CRINKLE_POP_LEVEL]);
        const float stereo = spread*failure;
        const float movement = (p.wow_ms*wow*self->wow_value + p.flutter_ms*flutter*self->flutter_value)*.001f;
        const float offset = stereo*kSide*self->flutter_value;
        self->delay_l[self->write_idx] = sanitize(self->in_l[i]);
        self->delay_r[self->write_idx] = sanitize(self->in_r[i]);
        auto head = [&](const float* buf,float side) {
            const double live = self->center + (movement+side+self->snag_offset)*self->sample_rate;
            float v = transport > 0 ? read_delay(self,buf,live+self->lag) : 0;
            if (fade > 0) v = lerpf(v,read_delay(self,buf,live),fade);
            return soft_sat(v*sat_drive*pre_gain);
        };
        float wet_l = head(self->delay_l,offset);
        float wet_r = head(self->delay_r,-offset);
        float dry_l = 0.f, dry_r = 0.f;
        // The coloured dry path has filter memory even when muted.
        if (dry_mode || dry_type) {
            dry_l = read_delay(self,self->delay_l,self->center);
            dry_r = read_delay(self,self->delay_r,self->center);
        }
        if (++self->write_idx == self->size) self->write_idx = 0;

        const float hp_hz = p.hp_hz + failure * 240.0f;
        const float lp_hz = p.lp_hz - failure * 1300.0f;
        if (!i || hp_hz != last_hp || lp_hz != last_lp) {
            hp_c = one_pole_coeff(hp_hz, (float)self->sample_rate);
            lp_c = one_pole_coeff(lp_hz, (float)self->sample_rate);
            last_hp = hp_hz;
            last_lp = lp_hz;
        }

        float model_l = hp_process(&self->hp_l, wet_l, hp_c);
        float model_r = hp_process(&self->hp_r, wet_r, hp_c);
        model_l = lp_process(&self->lp_l, model_l, lp_c);
        model_r = lp_process(&self->lp_r, model_r, lp_c);

        float filter_bypass_mix = 0.0f;
        if (aux_mode == 1) {
            filter_bypass_mix = aux_env;
        }
        wet_l = lerpf(model_l, wet_l, filter_bypass_mix);
        wet_r = lerpf(model_r, wet_r, filter_bypass_mix);

        const float level_abs = fmaxf(fabsf(wet_l), fabsf(wet_r));
        const float comp_amt = clampf(p.comp * (0.25f + saturate * 1.45f) + failure * 0.55f, 0.0f, 1.8f);
        const float cg = comp_gain(self, level_abs, comp_amt);
        wet_l *= cg;
        wet_r *= cg;

        const float noise_gain = noise_gain_mode(noise_mode);
        const float hiss_amt = p.hiss * noise_gain * self->smooth[CTRL_HISS_LEVEL] * (0.25f + failure * 1.2f);
        const float hiss_in_l = lcg_noise(self);
        const float hiss_in_r = lcg_noise(self);
        self->hiss_lp_l += (hiss_in_l - self->hiss_lp_l) * 0.18f;
        self->hiss_lp_r += (hiss_in_r - self->hiss_lp_r) * 0.18f;

        const float mech_amt = p.mech * noise_gain * self->smooth[CTRL_MECH_LEVEL] * (0.25f + failure * 1.2f);
        const float mech_type = self->smooth[CTRL_MECH_TYPE];

        self->hum_phase1 += 50.0f * self->inv_sample_rate * transport;
        self->hum_phase2 += 100.0f * self->inv_sample_rate * transport;
        if (self->hum_phase1 >= 1.0f) {
            self->hum_phase1 -= 1.0f;
        }
        if (self->hum_phase2 >= 1.0f) {
            self->hum_phase2 -= 1.0f;
        }

        float vcr_noise = lcg_noise(self);
        self->mech_lp += (vcr_noise - self->mech_lp) * 0.045f;
        vcr_noise = vcr_noise - self->mech_lp;

        const float hum_mix = clampf((mech_type + 1.0f) * 0.5f, 0.0f, 1.0f);
        // Keep both phase accumulators, noise state and RNG running.
        float mech = 0.f;
        if (!hum_byp && mech_amt != 0.f) {
            const float hum = rounded_product(sinf(TWO_PI * self->hum_phase1) * 0.75f)
                            + sinf(TWO_PI * self->hum_phase2) * 0.25f;
            mech = lerpf(vcr_noise, hum, hum_mix) * mech_amt;
        }

        float crack = 0.0f;
        if (self->crackle_count > 0u) {
            crack = lcg_noise(self) * self->crackle_env;
            self->crackle_env *= self->crack_c;
        }
        crack *= noise_gain * self->smooth[CTRL_CRINKLE_POP_LEVEL] * (0.3f + failure);

        wet_l += self->hiss_lp_l * hiss_amt + mech + crack;
        wet_r += self->hiss_lp_r * hiss_amt + mech + crack;

        auto recover = [&](float& g, uint32_t ticks, float target) {
            g += ticks ? (target-g)*self->drop_c : (1.f-g)*self->recover_c;
        };
        recover(self->drop_gain_l,self->drop_count_l,self->drop_target_l);
        recover(self->drop_gain_r,self->drop_count_r,self->drop_target_r);
        const float right_gain = lerpf(self->drop_gain_l,self->drop_gain_r,stereo);
        wet_l *= self->drop_gain_l;
        wet_r *= right_gain;

        const float crush_amt = clampf(p.crush, 0.0f, 1.0f);
        if (crush_amt > 0.0001f) {
            if (self->crush_count == 0u) {
                const int bits = 16 - (int)(crush_amt * 12.0f);
                const uint32_t hold_n = 1u + (uint32_t)(crush_amt * 62.0f);
                self->crush_hold_l = bits_quant(wet_l, bits);
                self->crush_hold_r = bits_quant(wet_r, bits);
                self->crush_count = hold_n;
            } else {
                self->crush_count--;
            }
            // Keep the unquantized component at low levels and ease into
            // the stepped converter as Model moves between profiles.
            wet_l = lerpf(wet_l,self->crush_hold_l,crush_amt);
            wet_r = lerpf(wet_r,self->crush_hold_r,crush_amt);
        } else {
            self->crush_count = 0u;
        }

        const float width = clampf(p.width * (1.f + stereo*.75f), 0.0f, 1.8f);
        const float mid = 0.5f * (wet_l + wet_r);
        const float side = 0.5f * (wet_l - wet_r) * width;
        wet_l = mid + side;
        wet_r = mid - side;

        if (dry_type) {
            float dsl = soft_sat(dry_l * sat_drive);
            float dsr = soft_sat(dry_r * sat_drive);

            float dml = hp_process(&self->dry_hp_l, dsl, hp_c);
            float dmr = hp_process(&self->dry_hp_r, dsr, hp_c);
            dml = lp_process(&self->dry_lp_l, dml, lp_c);
            dmr = lp_process(&self->dry_lp_r, dmr, lp_c);

            dml *= self->drop_gain_l;
            dmr *= right_gain;

            dml += self->hiss_lp_l * hiss_amt + mech + crack;
            dmr += self->hiss_lp_r * hiss_amt + mech + crack;

            dry_l = dml;
            dry_r = dmr;
        }

        const float wet_gain = volume_gain(self->smooth[CTRL_VOLUME]) * lerpf(sqrtf(transport),1.f,fade);
        wet_l = soft_sat(wet_l * wet_gain * 1.20f);
        wet_r = soft_sat(wet_r * wet_gain * 1.20f);

        const float dg = dry_gain_mode(dry_mode);
        float out_l = wet_l + dry_l * dg;
        float out_r = wet_r + dry_r * dg;

        if (!isfinite(out_l) || fabsf(out_l) < 1.0e-20f) {
            out_l = 0.0f;
        }
        if (!isfinite(out_r) || fabsf(out_r) < 1.0e-20f) {
            out_r = 0.0f;
        }

        self->out_l[i] = clampf(out_l, -1.0f, 1.0f);
        self->out_r[i] = clampf(out_r, -1.0f, 1.0f);
    }
}

static void cleanup(LV2_Handle instance) {
    if (instance) free(((LosTT*)instance)->delay_l);
    free(instance);
}

static const void* extension_data(const char* uri) {
    (void)uri;
    return NULL;
}

static const LV2_Descriptor DESCRIPTOR = {
    LOS_TT_URI,
    instantiate,
    connect_port,
    activate,
    run,
    NULL,
    cleanup,
    extension_data
};

extern "C" LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t index) {
    return (index == 0u) ? &DESCRIPTOR : NULL;
}
