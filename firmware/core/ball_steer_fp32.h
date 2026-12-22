/* SPDX-License-Identifier: MIT */
/* Tier 1 Sensor-Fused Ball Balancing & Steering FP32 Residual Policy + Selectable LoRA Hardware Adapters.
 * Zero-heap, .rodata only (0 B static internal DRAM), strict C99 fail-closed kernel.
 * Base M3 weights: 230 FP32 params (920 B .rodata).
 * 3 Rank-2 LoRA adapters (stock_axle, pom25_ball, small_250): 3 x 70 = 210 FP32 params (840 B .rodata).
 * Total flash .rodata: 1,760 B (1.72 KiB), 0 B static internal DRAM, +56 MACs inline when adapted.
 *
 * Simulation-only qualification; does not authorize physical motor actuation.
 */
#ifndef OPENMBOT_BALL_STEER_FP32_H
#define OPENMBOT_BALL_STEER_FP32_H

#include <math.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BALL_STEER_FP32_IN            16
#define BALL_STEER_FP32_HID           12
#define BALL_STEER_FP32_OUT           2
#define BALL_STEER_FP32_PARAMS        230
#define BALL_STEER_FP32_BYTES         920
#define BALL_STEER_FP32_LORA_RANK     2
#define BALL_STEER_FP32_LORA_PARAMS   70
#define BALL_STEER_FP32_LORA_BYTES    280
#define BALL_STEER_FP32_TOTAL_BYTES   1760
#define BALL_STEER_FP32_DUTY_CAP      0.23f
#define BALL_STEER_FP32_RES_CAP       0.14f

typedef enum {
    BALL_STEER_ADAPTER_BASE       = 0,
    BALL_STEER_ADAPTER_STOCK_AXLE = 1,
    BALL_STEER_ADAPTER_POM25      = 2,
    BALL_STEER_ADAPTER_SMALL_250  = 3,
    BALL_STEER_ADAPTER_COUNT      = 4
} ball_steer_adapter_t;

typedef struct {
    float a1[BALL_STEER_FP32_LORA_RANK * BALL_STEER_FP32_IN];   /* 2 x 16 = 32 */
    float b1[BALL_STEER_FP32_HID * BALL_STEER_FP32_LORA_RANK];  /* 12 x 2 = 24 */
    float db1[BALL_STEER_FP32_HID];                             /* 12 */
    float db2[BALL_STEER_FP32_OUT];                             /* 2 */
} ball_steer_lora_t;

static const float BALL_STEER_FP32_W1[192] = {
    0.001351f, 0.114210f, -0.036511f, -0.041643f, 0.084343f, 0.074023f, 0.005841f, 0.041631f,
    -0.021244f, 0.049390f, 0.064052f, -0.013012f, 0.047802f, -0.048863f, 0.016374f, -0.014335f,
    0.019892f, 0.018330f, 0.127548f, -0.073791f, 0.059077f, -0.059143f, 0.060773f, -0.010283f,
    -0.112048f, 0.049130f, 0.078899f, 0.012422f, -0.065304f, -0.006449f, -0.013881f, 0.137073f,
    0.200810f, 0.201086f, -0.070942f, -0.048357f, -0.105236f, -0.096646f, 0.204886f, -0.020591f,
    0.139893f, 0.131010f, 0.092443f, -0.130317f, 0.105046f, -0.014334f, 0.085312f, -0.017596f,
    0.178286f, 0.125398f, 0.158025f, 0.164303f, -0.106331f, -0.297872f, 0.123171f, 0.289748f,
    -0.220700f, -0.178183f, -0.077678f, -0.010736f, 0.095219f, -0.262630f, -0.008107f, 0.240901f,
    -0.027876f, 0.157378f, 0.145654f, 0.032928f, -0.277464f, 0.103141f, -0.027245f, 0.020629f,
    0.121081f, -0.212667f, -0.022378f, -0.216610f, -0.104350f, 0.070753f, -0.058248f, -0.114908f,
    0.311104f, -0.023841f, -0.155902f, 0.241949f, 0.065897f, 0.069084f, -0.041224f, 0.035129f,
    0.029293f, -0.134822f, 0.106026f, -0.105228f, 0.291603f, 0.076965f, -0.177170f, -0.015716f,
    -0.032942f, -0.169801f, -0.176039f, -0.074719f, -0.191996f, -0.031358f, 0.033068f, 0.218415f,
    -0.297011f, -0.059383f, 0.285220f, -0.049780f, 0.001461f, -0.014614f, -0.110225f, -0.233083f,
    -0.052332f, -0.014278f, -0.203954f, -0.209303f, 0.081948f, -0.002247f, -0.140304f, -0.109915f,
    -0.185288f, -0.325756f, -0.210385f, -0.138088f, -0.151523f, 0.132293f, -0.018309f, 0.023456f,
    0.032843f, 0.002555f, 0.098349f, -0.041704f, 0.127269f, -0.305837f, -0.039798f, -0.337185f,
    0.238597f, 0.118709f, 0.047988f, 0.213449f, 0.144557f, 0.186650f, 0.242665f, -0.125525f,
    -0.172495f, -0.099708f, -0.029735f, 0.164352f, 0.148881f, 0.071029f, 0.197607f, 0.015401f,
    -0.090551f, 0.292435f, 0.361580f, 0.069940f, -0.028415f, -0.299580f, -0.244749f, 0.099361f,
    0.226352f, -0.073177f, -0.195608f, -0.370785f, 0.034912f, -0.075173f, 0.095023f, -0.028188f,
    0.003311f, -0.168459f, -0.066030f, 0.184368f, -0.138783f, -0.152614f, -0.050627f, -0.153205f,
    -0.037025f, 0.087267f, 0.029607f, 0.037036f, -0.235060f, -0.076788f, 0.243079f, -0.114447f,
    -0.106248f, -0.072634f, 0.236187f, -0.188679f, -0.090696f, 0.064238f, -0.026455f, 0.271358f,
};

static const float BALL_STEER_FP32_B1[12] = {
    -0.129475f, -0.026968f, -0.067002f, -0.050668f, -0.062174f, 0.023994f, -0.108498f, -0.140209f,
    -0.036194f, -0.019621f, -0.038600f, -0.141303f,
};

static const float BALL_STEER_FP32_W2[24] = {
    4.521745f, 0.056029f, -0.002266f, -0.046012f, 0.032689f, 0.107101f, 0.063838f, -0.009865f,
    0.030931f, 0.033681f, -0.006045f, -0.064086f, 0.025829f, 4.551972f, -0.053279f, 0.022565f,
    -0.049901f, -0.042846f, -0.064691f, 0.027297f, -0.069648f, 0.080239f, -0.035059f, -0.015897f,
};

static const float BALL_STEER_FP32_B2[2] = {
    -0.082005f, -0.010751f,
};

static const ball_steer_lora_t BALL_STEER_LORA_ADAPTERS[3] = {
    /* stock_axle (70 FP32 params / 280 B .rodata) */
    {
        {
            0.068041f, 0.027248f, 0.627289f, 0.118697f, -0.476004f, 0.219722f, 0.286817f, -0.296569f,
            -0.253933f, 0.368642f, 0.102982f, -0.274550f, 0.098691f, -0.577089f, 0.000055f, -0.036775f,
            -0.720143f, 0.183710f, -0.187274f, -0.236084f, -0.273989f, -0.400218f, -0.251307f, 0.082192f,
            -0.257569f, -0.308029f, -0.667411f, 0.603614f, -0.133599f, -0.062807f, -0.095350f, -0.311506f,
        },
        {
            1.012019f, -0.020737f, -0.022107f, 1.048746f, -0.041360f, 0.197612f, -0.064148f, -0.071251f,
            -0.194147f, -0.064455f, 0.230073f, -0.003572f, -0.214499f, 0.007070f, -0.157859f, -0.060887f,
            0.182357f, 0.070905f, -0.000165f, 0.156672f, 0.174946f, 0.124023f, 0.065863f, -0.081356f,
        },
        {
            0.062636f, 0.119594f, -0.065116f, 0.123951f, 0.094791f, 0.107822f, 0.044345f, 0.033790f,
            0.144138f, 0.115875f, -0.052531f, -0.152376f,
        },
        { 0.019047f, 0.131968f }
    },
    /* pom25_ball (70 FP32 params / 280 B .rodata) */
    {
        {
            0.129513f, 0.721775f, -0.223424f, -0.065045f, 0.056798f, 0.191623f, -0.309707f, -0.165498f,
            -0.170418f, 0.305804f, -0.270867f, 0.044187f, -0.103389f, 0.084929f, 0.136945f, -0.078838f,
            0.708676f, 0.128417f, -0.565880f, 0.357427f, -0.498634f, -0.039073f, -0.122843f, 0.270441f,
            -0.069420f, -0.338325f, 0.317707f, 0.611285f, -0.007607f, 0.235284f, -0.327318f, 0.137073f,
        },
        {
            1.079083f, 0.020655f, -0.046202f, 0.937153f, -0.126867f, -0.033527f, 0.028304f, 0.145265f,
            -0.210655f, 0.378936f, 0.148347f, -0.051990f, -0.069283f, -0.110593f, 0.174548f, 0.207383f,
            -0.261204f, -0.134238f, -0.050836f, -0.205940f, -0.098825f, -0.101723f, -0.243377f, -0.009323f,
        },
        {
            0.070219f, -0.151514f, 0.167691f, -0.119739f, 0.090304f, 0.075529f, -0.063292f, 0.083402f,
            0.111968f, 0.178454f, -0.112644f, 0.097393f,
        },
        { 0.040570f, -0.028257f }
    },
    /* small_250 (70 FP32 params / 280 B .rodata) */
    {
        {
            0.280325f, 0.046632f, 0.196396f, 0.005428f, -0.184414f, -0.035752f, 0.322947f, -0.078816f,
            0.086590f, -0.057905f, 0.206450f, 0.177662f, 0.028970f, 0.280006f, -0.323128f, -0.026011f,
            0.079336f, -0.148384f, -0.076275f, -0.086486f, -0.042606f, 0.254140f, -0.082626f, -0.087528f,
            0.015666f, -0.030341f, 0.070761f, -0.176668f, 0.067365f, -0.185466f, -0.159391f, 0.095361f,
        },
        {
            0.978255f, -0.022223f, 0.055336f, 1.018082f, 0.007407f, -0.017367f, -0.146321f, 0.066187f,
            0.073418f, 0.140394f, -0.015344f, -0.051763f, 0.091935f, 0.057885f, 0.009434f, -0.079389f,
            -0.074431f, -0.223330f, -0.027460f, 0.011657f, -0.065435f, 0.166711f, -0.003405f, -0.043987f,
        },
        {
            0.025208f, -0.020476f, -0.062408f, 0.084050f, -0.013072f, -0.021045f, 0.055607f, 0.009920f,
            -0.066192f, -0.086206f, 0.060978f, 0.061499f,
        },
        { -0.000926f, 0.003593f }
    }
};

static inline float ball_steer_fp32_clamp(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Compute bounded residual ball-steering duty commands with an optional selectable hardware LoRA adapter.
 * Fail-closed: returns false and zeros outputs on any non-finite input, invalid cap, or unknown adapter.
 */
static inline bool ball_steer_fp32_residual_adapted(const float x[BALL_STEER_FP32_IN],
                                                    float common_base,
                                                    float diff_base,
                                                    float duty_cap,
                                                    ball_steer_adapter_t adapter,
                                                    float *left_out,
                                                    float *right_out) {
    if (!x || !left_out || !right_out) {
        return false;
    }
    if ((int)adapter < 0 || (int)adapter >= (int)BALL_STEER_ADAPTER_COUNT) {
        *left_out = 0.0f;
        *right_out = 0.0f;
        return false;
    }
    if (!isfinite(common_base) || !isfinite(diff_base) || !isfinite(duty_cap)) {
        *left_out = 0.0f;
        *right_out = 0.0f;
        return false;
    }
    for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {
        if (!isfinite(x[i])) {
            *left_out = 0.0f;
            *right_out = 0.0f;
            return false;
        }
    }

    const ball_steer_lora_t *ad = (adapter == BALL_STEER_ADAPTER_BASE)
        ? (const ball_steer_lora_t *)0
        : &BALL_STEER_LORA_ADAPTERS[(int)adapter - 1];

    float z0 = 0.0f;
    float z1 = 0.0f;
    if (ad) {
        for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {
            z0 += ad->a1[i] * x[i];
            z1 += ad->a1[BALL_STEER_FP32_IN + i] * x[i];
        }
    }

    float cap = ball_steer_fp32_clamp(duty_cap, 0.0f, BALL_STEER_FP32_DUTY_CAP);
    float hid[BALL_STEER_FP32_HID];
    for (int h = 0; h < BALL_STEER_FP32_HID; ++h) {
        float acc = BALL_STEER_FP32_B1[h];
        const int base = h * BALL_STEER_FP32_IN;
        for (int i = 0; i < BALL_STEER_FP32_IN; ++i) {
            acc += BALL_STEER_FP32_W1[base + i] * x[i];
        }
        if (ad) {
            acc += ad->db1[h] + ad->b1[2 * h] * z0 + ad->b1[2 * h + 1] * z1;
        }
        hid[h] = tanhf(ball_steer_fp32_clamp(acc, -12.0f, 12.0f));
    }

    float out0 = BALL_STEER_FP32_B2[0] + (ad ? ad->db2[0] : 0.0f);
    float out1 = BALL_STEER_FP32_B2[1] + (ad ? ad->db2[1] : 0.0f);
    for (int h = 0; h < BALL_STEER_FP32_HID; ++h) {
        out0 += BALL_STEER_FP32_W2[h] * hid[h];
        out1 += BALL_STEER_FP32_W2[BALL_STEER_FP32_HID + h] * hid[h];
    }

    const float dc = BALL_STEER_FP32_RES_CAP * tanhf(ball_steer_fp32_clamp(out0, -12.0f, 12.0f));
    const float dd = BALL_STEER_FP32_RES_CAP * tanhf(ball_steer_fp32_clamp(out1, -12.0f, 12.0f));
    const float common = ball_steer_fp32_clamp(common_base + dc, -cap, cap);
    const float diff = ball_steer_fp32_clamp(diff_base + dd, -cap, cap);
    *left_out = ball_steer_fp32_clamp(common - diff, -cap, cap);
    *right_out = ball_steer_fp32_clamp(common + diff, -cap, cap);
    return true;
}

/* Backward-compatible base residual entry point (uses BALL_STEER_ADAPTER_BASE). */
static inline bool ball_steer_fp32_residual(const float x[BALL_STEER_FP32_IN],
                                            float common_base,
                                            float diff_base,
                                            float duty_cap,
                                            float *left_out,
                                            float *right_out) {
    return ball_steer_fp32_residual_adapted(
        x, common_base, diff_base, duty_cap, BALL_STEER_ADAPTER_BASE, left_out, right_out
    );
}

#ifdef __cplusplus
}
#endif

#endif /* OPENMBOT_BALL_STEER_FP32_H */
