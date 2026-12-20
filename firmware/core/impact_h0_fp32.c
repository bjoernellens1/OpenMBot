#include "impact_h0_fp32.h"

#include <math.h>
#include <string.h>

/* Canonical stock mBot2 rigid-body constants from openmbot/model/mass_properties.py
 * (ASSEMBLED) and openmbot/model/mbot2_spec.py (IMU_XYZ, MIC_PORT_XYZ). */
const impact_h0_body_const_t IMPACT_H0_MBOT2_BODY = {
    0.50212303f,
    {0.020556685f, -1.7235548e-5f, 0.014440273f},
    {-0.026000000f, -0.002000000f, 0.050680000f},
    {-0.046556685f, -0.0019827645f, 0.036239727f},
    {-0.002000000f, 0.022000000f, 0.057680000f},
    {
        {6.7977530e-4f, 2.5386019e-5f, 2.7717502e-5f},
        {2.5386019e-5f, 9.6922398e-4f, -4.5183513e-7f},
        {2.7717502e-5f, -4.5183513e-7f, 1.2061504e-3f}
    },
    {
        {1473.8983f, -38.620298f, -33.884853f},
        {-38.620298f, 1032.7654f, 1.2743833f},
        {-33.884853f, 1.2743833f, 829.86317f}
    },
    0.03225f,
    0.08000f,
    9.80665f
};

/* Compile-time size check: H0.4 weights == 1,804 B learned + 8 B thresholds == 1,812 B <= 2 KiB. */
typedef char impact_h04_weights_size_check_[(sizeof(impact_h04_weights_t) == 1812u) ? 1 : -1];

/* Default ray-culled exterior CAD surface grid (step_m = 0.035, 121 nodes, 3,388 B)
 * generated from openmbot.impact_6d.build_cad_surface_grid(step_m=0.035). */
const impact_h0_surface_node_t IMPACT_H0_DEFAULT_SURFACE_NODES[IMPACT_H0_DEFAULT_SURFACE_COUNT] = {
    { 0.108000f, -0.030667f, -0.003517f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.108000f, -0.030667f,  0.015948f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.108000f,  0.000000f, -0.003517f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.108000f,  0.000000f,  0.015948f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.108000f,  0.030667f, -0.003517f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.108000f,  0.030667f,  0.015948f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    {-0.068000f, -0.030667f, -0.003517f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.068000f, -0.030667f,  0.015948f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.068000f,  0.000000f, -0.003517f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.068000f,  0.000000f,  0.015948f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.068000f,  0.030667f, -0.003517f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.068000f,  0.030667f,  0.015948f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.050400f,  0.046000f, -0.003517f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.050400f,  0.046000f,  0.015948f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    { 0.055200f,  0.046000f, -0.003517f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.055200f,  0.046000f,  0.015948f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.090400f,  0.046000f, -0.003517f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.090400f,  0.046000f,  0.015948f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    {-0.050400f, -0.046000f, -0.003517f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.050400f, -0.046000f,  0.015948f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    { 0.055200f, -0.046000f, -0.003517f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.055200f, -0.046000f,  0.015948f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.090400f, -0.046000f, -0.003517f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.090400f, -0.046000f,  0.015948f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    {-0.050400f, -0.030667f,  0.025680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.050400f,  0.000000f,  0.025680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.050400f,  0.030667f,  0.025680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.090400f, -0.030667f,  0.025680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.090400f,  0.030667f,  0.025680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.077000f, -0.020760f,  0.046930f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.077000f,  0.021720f,  0.046930f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    {-0.033000f, -0.020760f,  0.027430f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.033000f, -0.020760f,  0.046930f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.033000f,  0.021720f,  0.027430f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.033000f,  0.021720f,  0.046930f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.014667f,  0.042960f,  0.046930f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    { 0.022000f,  0.042960f,  0.046930f,  0.00f,  1.00f,  0.00f, 2u, {0u, 0u, 0u}},
    { 0.058667f,  0.042960f,  0.027430f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.058667f,  0.042960f,  0.046930f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    {-0.014667f, -0.042000f,  0.046930f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    { 0.022000f, -0.042000f,  0.046930f,  0.00f, -1.00f,  0.00f, 6u, {0u, 0u, 0u}},
    { 0.058667f, -0.042000f,  0.027430f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.058667f, -0.042000f,  0.046930f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.022000f, -0.020760f,  0.056680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.022000f,  0.021720f,  0.056680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.058667f, -0.020760f,  0.056680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.058667f,  0.021720f,  0.056680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.003500f, -0.021375f,  0.057930f,  1.00f,  0.00f,  0.00f, 5u, {0u, 0u, 0u}},
    { 0.003500f,  0.020875f,  0.057930f,  1.00f,  0.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.031500f, -0.021375f,  0.057930f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.031500f,  0.020875f,  0.057930f, -1.00f,  0.00f,  0.00f, 4u, {0u, 0u, 0u}},
    {-0.022750f,  0.042000f,  0.048430f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.022750f,  0.042000f,  0.057930f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.005250f,  0.042000f,  0.048430f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.005250f,  0.042000f,  0.057930f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.022750f, -0.042500f,  0.048430f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.022750f, -0.042500f,  0.057930f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.005250f, -0.042500f,  0.048430f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.005250f, -0.042500f,  0.057930f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.022750f, -0.021375f,  0.062680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.022750f,  0.020875f,  0.062680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.005250f, -0.021375f,  0.062680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.005250f,  0.020875f,  0.062680f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.104000f, -0.014500f,  0.030750f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.104000f,  0.014500f,  0.030750f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.087500f,  0.029000f,  0.030750f,  0.00f,  1.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.098500f,  0.029000f,  0.030750f,  0.00f,  1.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.087500f, -0.029000f,  0.030750f,  0.00f, -1.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.098500f, -0.029000f,  0.030750f,  0.00f, -1.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.087500f, -0.014500f,  0.039750f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.087500f,  0.014500f,  0.039750f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.098500f, -0.014500f,  0.039750f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.098500f,  0.014500f,  0.039750f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.089640f, -0.020000f, -0.019758f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.089640f, -0.020000f, -0.014632f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.089640f,  0.020000f, -0.019758f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.089640f,  0.020000f, -0.014632f,  1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.065640f, -0.020000f, -0.019758f, -1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.065640f, -0.020000f, -0.014632f, -1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.065640f,  0.020000f, -0.019758f, -1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.065640f,  0.020000f, -0.014632f, -1.00f,  0.00f,  0.00f, 0u, {0u, 0u, 0u}},
    { 0.071640f,  0.040000f, -0.019758f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.071640f,  0.040000f, -0.014632f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.083640f,  0.040000f, -0.019758f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.083640f,  0.040000f, -0.014632f,  0.00f,  1.00f,  0.00f, 1u, {0u, 0u, 0u}},
    { 0.071640f, -0.040000f, -0.019758f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.071640f, -0.040000f, -0.014632f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.083640f, -0.040000f, -0.019758f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.083640f, -0.040000f, -0.014632f,  0.00f, -1.00f,  0.00f, 7u, {0u, 0u, 0u}},
    { 0.032250f,  0.053000f, -0.016125f,  1.00f,  0.00f,  0.00f, 2u, {0u, 0u, 0u}},
    { 0.032250f,  0.053000f,  0.016125f,  1.00f,  0.00f,  0.00f, 2u, {0u, 0u, 0u}},
    { 0.032250f,  0.061000f, -0.016125f,  1.00f,  0.00f,  0.00f, 2u, {0u, 0u, 0u}},
    { 0.032250f,  0.061000f,  0.016125f,  1.00f,  0.00f,  0.00f, 2u, {0u, 0u, 0u}},
    {-0.032250f,  0.053000f, -0.016125f, -1.00f,  0.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.032250f,  0.053000f,  0.016125f, -1.00f,  0.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.032250f,  0.061000f, -0.016125f, -1.00f,  0.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.032250f,  0.061000f,  0.016125f, -1.00f,  0.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.016125f,  0.065000f, -0.016125f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    {-0.016125f,  0.065000f,  0.016125f,  0.00f,  1.00f,  0.00f, 3u, {0u, 0u, 0u}},
    { 0.016125f,  0.065000f, -0.016125f,  0.00f,  1.00f,  0.00f, 2u, {0u, 0u, 0u}},
    { 0.016125f,  0.065000f,  0.016125f,  0.00f,  1.00f,  0.00f, 2u, {0u, 0u, 0u}},
    {-0.016125f,  0.053000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.016125f,  0.061000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.016125f,  0.053000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.016125f,  0.061000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.032250f, -0.061000f, -0.016125f,  1.00f,  0.00f,  0.00f, 6u, {0u, 0u, 0u}},
    { 0.032250f, -0.061000f,  0.016125f,  1.00f,  0.00f,  0.00f, 6u, {0u, 0u, 0u}},
    { 0.032250f, -0.053000f, -0.016125f,  1.00f,  0.00f,  0.00f, 6u, {0u, 0u, 0u}},
    { 0.032250f, -0.053000f,  0.016125f,  1.00f,  0.00f,  0.00f, 6u, {0u, 0u, 0u}},
    {-0.032250f, -0.061000f, -0.016125f, -1.00f,  0.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.032250f, -0.061000f,  0.016125f, -1.00f,  0.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.032250f, -0.053000f, -0.016125f, -1.00f,  0.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.032250f, -0.053000f,  0.016125f, -1.00f,  0.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.016125f, -0.065000f, -0.016125f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    {-0.016125f, -0.065000f,  0.016125f,  0.00f, -1.00f,  0.00f, 5u, {0u, 0u, 0u}},
    { 0.016125f, -0.065000f, -0.016125f,  0.00f, -1.00f,  0.00f, 6u, {0u, 0u, 0u}},
    { 0.016125f, -0.065000f,  0.016125f,  0.00f, -1.00f,  0.00f, 6u, {0u, 0u, 0u}},
    {-0.016125f, -0.061000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    {-0.016125f, -0.053000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.016125f, -0.061000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}},
    { 0.016125f, -0.053000f,  0.032250f,  0.00f,  0.00f,  1.00f, 8u, {0u, 0u, 0u}}
};

/* Default modality-dropout-calibrated FP32 H0 weights (468 B params + 4 B temperature = 472 B). */
static const impact_h0_weights_t IMPACT_H0_DEFAULT_WEIGHTS = {
    {
        0.086483f, 0.280365f, 16.703264f, 1.796705f, 0.342048f, -0.152258f,
        0.257144f, 0.048339f, 0.047241f, 0.018799f, 0.722060f, 1.170429f, 0.053571f
    },
    {
        0.070341f, 0.295901f, 17.371626f, 2.170789f, 0.509415f, 2.172378f,
        0.182842f, 0.146989f, 0.241676f, 2.250149f, 1.169095f, 3.428875f, 0.225170f
    },
    {
        /* stationary_obstacle */
        {-0.190379f,  0.325771f,  0.407133f,  0.323401f, -1.569513f, -0.804362f,
          2.213834f, -0.556732f, -0.186169f, -0.326477f,  0.472351f,  0.102106f, -0.274181f},
        /* moving_external_object */
        { 0.756962f,  0.922652f,  0.737665f,  0.838229f, -0.632983f,  1.129349f,
         -0.998293f, -0.193056f, -0.096812f, -0.305206f,  0.386666f,  0.136232f,  0.228711f},
        /* sustained_external_push */
        { 0.500271f,  0.000331f, -0.227831f, -0.451620f,  0.941281f,  0.461357f,
         -1.996474f, -0.240855f, -0.075403f, -0.274425f,  0.024842f, -0.433757f, -0.105205f},
        /* ground_disturbance */
        { 0.133429f, -0.107044f, -0.012614f, -0.020418f, -0.158198f,  0.121295f,
          0.044290f, -0.088476f,  0.021163f,  1.495881f, -0.094989f,  0.173844f,  0.100678f},
        /* internal_disturbance */
        { 0.104858f, -0.604178f, -0.406606f, -0.499298f,  0.522524f, -1.068545f,
          0.777216f,  1.382022f,  0.350290f, -0.278886f, -0.414997f, -0.330890f, -0.031306f},
        /* unknown */
        {-1.305141f, -0.537530f, -0.497747f, -0.190293f,  0.896889f,  0.160906f,
         -0.040576f, -0.302902f, -0.013069f, -0.310887f, -0.373873f,  0.352464f,  0.081302f}
    },
    {0.954295f, 0.379535f, 0.055441f, -0.704515f, -0.009610f, -0.675146f},
    {0.850000f, 0.698387f, 1.648488f, 2.299262f, 1.198886f, 0.987606f, 1.000000f},
    1.550000f
};

static float clampf_h0(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static float sigmoidf_h0(float x) {
    if (x >= 0.0f) {
        float z = expf(-fminf(x, 40.0f));
        return 1.0f / (1.0f + z);
    }
    float z = expf(fmaxf(x, -40.0f));
    return z / (1.0f + z);
}

static float vec3_dot(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static float vec3_norm(const float a[3]) {
    return sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
}

static void vec3_cross(const float a[3], const float b[3], float out[3]) {
    float x = a[1] * b[2] - a[2] * b[1];
    float y = a[2] * b[0] - a[0] * b[2];
    float z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

static void mat3_mul_vec3(const float m[3][3], const float v[3], float out[3]) {
    float x = m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2];
    float y = m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2];
    float z = m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

static void unit_up_or_default(const float up[3], float out[3]) {
    float n = vec3_norm(up);
    if (n > 1e-6f) {
        out[0] = up[0] / n;
        out[1] = up[1] / n;
        out[2] = up[2] / n;
    } else {
        out[0] = 0.0f;
        out[1] = 0.0f;
        out[2] = 1.0f;
    }
}

static bool sample_is_finite(const impact_h0_sample_t *s) {
    if (s == NULL) {
        return false;
    }
    for (size_t i = 0; i < 3u; ++i) {
        if (!isfinite(s->accel_imu[i]) || !isfinite(s->gyro[i]) || !isfinite(s->up[i])) {
            return false;
        }
    }
    if (!isfinite(s->cmd_v_mps) || !isfinite(s->cmd_w_rads)
        || !isfinite(s->wheel_v_mps) || !isfinite(s->wheel_w_rads)) {
        return false;
    }
    for (size_t b = 0; b < IMPACT_H0_ACOUSTIC_BANDS; ++b) {
        if (!isfinite(s->acoustic_bands[b]) || s->acoustic_bands[b] < 0.0f) {
            return false;
        }
    }
    return true;
}

static bool weights_are_valid(const impact_h0_weights_t *w) {
    if (w == NULL || !isfinite(w->temperature) || w->temperature <= 0.0f) {
        return false;
    }
    for (size_t j = 0; j < IMPACT_H0_PHYS_FEAT_DIM; ++j) {
        if (!isfinite(w->p_mean[j]) || !isfinite(w->p_std[j]) || w->p_std[j] <= 0.0f) {
            return false;
        }
    }
    for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        if (!isfinite(w->b_hyp[c])) {
            return false;
        }
        for (size_t j = 0; j < IMPACT_H0_PHYS_FEAT_DIM; ++j) {
            if (!isfinite(w->w_hyp[c][j])) {
                return false;
            }
        }
    }
    for (size_t s = 0; s < IMPACT_H0_SURFACE_FEAT_DIM; ++s) {
        if (!isfinite(w->w_surface[s])) {
            return false;
        }
    }
    return true;
}

static bool surface_nodes_are_valid(const impact_h0_surface_node_t *nodes, uint16_t count) {
    if (nodes == NULL || count == 0u || count > IMPACT_H0_MAX_SURFACE_NODES) {
        return false;
    }
    for (uint16_t i = 0; i < count; ++i) {
        if (!isfinite(nodes[i].x) || !isfinite(nodes[i].y) || !isfinite(nodes[i].z)
            || !isfinite(nodes[i].nx) || !isfinite(nodes[i].ny) || !isfinite(nodes[i].nz)) {
            return false;
        }
    }
    return true;
}

static bool weights_h04_are_valid(const impact_h04_weights_t *w) {
    if (w == NULL || !weights_are_valid(&w->base)) {
        return false;
    }
    if (!isfinite(w->b_sust) || !isfinite(w->alpha_unc) || w->alpha_unc < 0.0f
        || !isfinite(w->contact_threshold) || w->contact_threshold <= 0.0f || w->contact_threshold >= 1.0f
        || !isfinite(w->sust_threshold) || w->sust_threshold <= 0.0f || w->sust_threshold >= 1.0f) {
        return false;
    }
    for (size_t i = 0; i < IMPACT_H04_SUST_DIM; ++i) {
        if (!isfinite(w->w_sust[i])) {
            return false;
        }
    }
    for (size_t i = 0; i < 4u; ++i) {
        if (!isfinite(w->w_rel[i]) || w->w_rel[i] < 0.0f) {
            return false;
        }
    }
    for (size_t j = 0; j < IMPACT_H04_TEMPORAL_DIM; ++j) {
        if (!isfinite(w->t_mean[j]) || !isfinite(w->t_std[j]) || w->t_std[j] <= 0.0f) {
            return false;
        }
        for (size_t h = 0; h < IMPACT_H04_HIDDEN_DIM; ++h) {
            if (!isfinite(w->t_w1[j][h])) {
                return false;
            }
        }
    }
    for (size_t h = 0; h < IMPACT_H04_HIDDEN_DIM; ++h) {
        if (!isfinite(w->t_b1[h])) {
            return false;
        }
        for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
            if (!isfinite(w->t_w2_hyp[h][c])) {
                return false;
            }
        }
        for (size_t s = 0; s < IMPACT_H0_SURFACE_FEAT_DIM; ++s) {
            if (!isfinite(w->t_w2_surf[h][s])) {
                return false;
            }
        }
    }
    for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        if (!isfinite(w->t_b2_hyp[c])) {
            return false;
        }
    }
    for (size_t s = 0; s < IMPACT_H0_SURFACE_FEAT_DIM; ++s) {
        if (!isfinite(w->t_b2_surf[s])) {
            return false;
        }
    }
    return true;
}

static float median_small(float *buf, uint16_t n) {
    if (n == 0u) {
        return 0.0f;
    }
    for (uint16_t i = 1u; i < n; ++i) {
        float key = buf[i];
        int j = (int)i - 1;
        while (j >= 0 && buf[j] > key) {
            buf[j + 1] = buf[j];
            j--;
        }
        buf[j + 1] = key;
    }
    if ((n & 1u) != 0u) {
        return buf[n / 2u];
    }
    return 0.5f * (buf[n / 2u - 1u] + buf[n / 2u]);
}

static void softmax_vec(const float *logits, float *probs, size_t n) {
    float max_v = logits[0];
    for (size_t i = 1u; i < n; ++i) {
        if (logits[i] > max_v) {
            max_v = logits[i];
        }
    }
    float sum = 0.0f;
    for (size_t i = 0u; i < n; ++i) {
        float e = expf(logits[i] - max_v);
        probs[i] = e;
        sum += e;
    }
    if (sum > 0.0f && isfinite(sum)) {
        float inv_s = 1.0f / sum;
        for (size_t i = 0u; i < n; ++i) {
            probs[i] *= inv_s;
        }
    } else {
        float u = 1.0f / (float)n;
        for (size_t i = 0u; i < n; ++i) {
            probs[i] = u;
        }
    }
}

static const impact_h0_sample_t *ring_at(const impact_h0_state_t *state, uint16_t chrono_idx) {
    uint16_t oldest = (uint16_t)((state->head + IMPACT_H0_RING_LEN + 1u - state->filled) % IMPACT_H0_RING_LEN);
    uint16_t idx = (uint16_t)((oldest + chrono_idx) % IMPACT_H0_RING_LEN);
    return &state->ring[idx];
}

void impact_h0_reset(impact_h0_state_t *state) {
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
}

const impact_h0_weights_t *impact_h0_default_weights(void) {
    return &IMPACT_H0_DEFAULT_WEIGHTS;
}

const impact_h0_surface_node_t *impact_h0_default_surface_nodes(uint16_t *out_count) {
    if (out_count != NULL) {
        *out_count = IMPACT_H0_DEFAULT_SURFACE_COUNT;
    }
    return IMPACT_H0_DEFAULT_SURFACE_NODES;
}

void impact_h0_default_model(impact_h0_model_t *out_model) {
    if (out_model == NULL) {
        return;
    }
    out_model->weights = &IMPACT_H0_DEFAULT_WEIGHTS;
    out_model->surface_nodes = IMPACT_H0_DEFAULT_SURFACE_NODES;
    out_model->num_surface_nodes = IMPACT_H0_DEFAULT_SURFACE_COUNT;
    out_model->pad = 0u;
}

void impact_h0_default_trigger_config(impact_h0_trigger_config_t *out_cfg) {
    if (out_cfg == NULL) {
        return;
    }
    out_cfg->accel_impulse_thresh_mps2 = 3.2f;
    out_cfg->gyro_impulse_thresh_rads = 1.5f;
    out_cfg->alpha_impulse_thresh_rads2 = 25.0f;
    out_cfg->momentum_int_thresh_ns = 0.038f;
    out_cfg->momentum_decay = 0.96f;
}

bool impact_h0_get_footprint(
    const impact_h0_model_t *model,
    impact_h0_footprint_t *out_fp
) {
    if (out_fp == NULL) {
        return false;
    }
    memset(out_fp, 0, sizeof(*out_fp));
    if (model == NULL || model->weights == NULL || model->surface_nodes == NULL
        || model->num_surface_nodes == 0u || model->num_surface_nodes > IMPACT_H0_MAX_SURFACE_NODES) {
        return false;
    }
    out_fp->learned_param_bytes = sizeof(impact_h0_weights_t);
    out_fp->cad_surface_table_bytes = (size_t)model->num_surface_nodes * sizeof(impact_h0_surface_node_t);
    out_fp->rigid_body_const_bytes = sizeof(impact_h0_body_const_t);
    out_fp->streaming_buffer_bytes = sizeof(((impact_h0_state_t *)0)->ring);
    out_fp->total_state_ram_bytes = sizeof(impact_h0_state_t);
    out_fp->working_scratch_bytes = out_fp->total_state_ram_bytes - out_fp->streaming_buffer_bytes;
    out_fp->total_const_rodata_bytes = out_fp->learned_param_bytes
                                     + out_fp->cad_surface_table_bytes
                                     + out_fp->rigid_body_const_bytes;
    return true;
}

bool impact_h04_get_footprint(
    const impact_h04_model_t *model,
    impact_h0_footprint_t *out_fp
) {
    if (out_fp == NULL) {
        return false;
    }
    memset(out_fp, 0, sizeof(*out_fp));
    if (model == NULL || model->weights == NULL || model->surface_nodes == NULL
        || model->num_surface_nodes == 0u || model->num_surface_nodes > IMPACT_H0_MAX_SURFACE_NODES) {
        return false;
    }
    out_fp->learned_param_bytes = sizeof(impact_h04_weights_t);
    out_fp->cad_surface_table_bytes = (size_t)model->num_surface_nodes * sizeof(impact_h0_surface_node_t);
    out_fp->rigid_body_const_bytes = sizeof(impact_h0_body_const_t);
    out_fp->streaming_buffer_bytes = sizeof(((impact_h0_state_t *)0)->ring);
    out_fp->total_state_ram_bytes = sizeof(impact_h0_state_t);
    out_fp->working_scratch_bytes = out_fp->total_state_ram_bytes - out_fp->streaming_buffer_bytes;
    out_fp->total_const_rodata_bytes = out_fp->learned_param_bytes
                                     + out_fp->cad_surface_table_bytes
                                     + out_fp->rigid_body_const_bytes;
    return true;
}

bool impact_h0_check_trigger(
    impact_h0_state_t *state,
    const impact_h0_sample_t *sample,
    const impact_h0_trigger_config_t *cfg,
    impact_h0_trigger_reason_t *out_reason
) {
    if (out_reason != NULL) {
        *out_reason = IMPACT_TRIGGER_NONE;
    }
    if (state == NULL || !sample_is_finite(sample)) {
        if (state != NULL) {
            state->fault = 1u;
        }
        if (out_reason != NULL) {
            *out_reason = IMPACT_TRIGGER_INVALID;
        }
        return false;
    }

    impact_h0_trigger_config_t local_cfg;
    if (cfg != NULL) {
        local_cfg = *cfg;
    } else {
        impact_h0_default_trigger_config(&local_cfg);
    }
    if (!isfinite(local_cfg.accel_impulse_thresh_mps2) || local_cfg.accel_impulse_thresh_mps2 <= 0.0f
        || !isfinite(local_cfg.gyro_impulse_thresh_rads) || local_cfg.gyro_impulse_thresh_rads <= 0.0f
        || !isfinite(local_cfg.alpha_impulse_thresh_rads2) || local_cfg.alpha_impulse_thresh_rads2 <= 0.0f
        || !isfinite(local_cfg.momentum_int_thresh_ns) || local_cfg.momentum_int_thresh_ns <= 0.0f
        || !isfinite(local_cfg.momentum_decay)
        || local_cfg.momentum_decay <= 0.0f || local_cfg.momentum_decay >= 1.0f) {
        state->fault = 1u;
        if (out_reason != NULL) {
            *out_reason = IMPACT_TRIGGER_INVALID;
        }
        return false;
    }

    /* Push into circular streaming ring buffer. */
    if (state->filled == 0u) {
        state->head = 0u;
        state->ring[0] = *sample;
        state->filled = 1u;
    } else {
        state->head = (uint16_t)((state->head + 1u) % IMPACT_H0_RING_LEN);
        state->ring[state->head] = *sample;
        if (state->filled < IMPACT_H0_RING_LEN) {
            state->filled++;
        }
    }

    if (sample->imu_valid == 0u) {
        /* Decay integrator safely when IMU stream is masked. */
        for (size_t k = 0; k < 3u; ++k) {
            state->momentum_res_int[k] *= local_cfg.momentum_decay;
        }
        state->last_impulse_res_mps2 = 0.0f;
        state->last_momentum_int_ns = vec3_norm(state->momentum_res_int);
        return false;
    }

    /* Fast O(1) motion-residual estimation (no audio veto). */
    float u_up[3];
    unit_up_or_default(sample->up, u_up);
    float a_dyn[3];
    for (size_t k = 0; k < 3u; ++k) {
        a_dyn[k] = sample->accel_imu[k] - IMPACT_H0_MBOT2_BODY.gravity_mps2 * u_up[k];
    }

    float a_pred[3] = {0.0f, 0.0f, 0.0f};
    if (sample->encoder_valid != 0u) {
        a_pred[0] = clampf_h0((sample->cmd_v_mps - sample->wheel_v_mps) / 0.085f, -5.5f, 5.5f);
        a_pred[1] = sample->wheel_v_mps * sample->wheel_w_rads;
    }

    float a_res[3];
    for (size_t k = 0; k < 3u; ++k) {
        a_res[k] = a_dyn[k] - a_pred[k];
    }
    float a_res_mag = vec3_norm(a_res);
    float gyro_mag = vec3_norm(sample->gyro);

    float alpha_mag = 0.0f;
    if (state->has_prev != 0u) {
        float da[3];
        for (size_t k = 0; k < 3u; ++k) {
            da[k] = (sample->gyro[k] - state->prev_gyro[k]) / IMPACT_H0_DT_S;
        }
        alpha_mag = vec3_norm(da);
    }
    state->prev_gyro[0] = sample->gyro[0];
    state->prev_gyro[1] = sample->gyro[1];
    state->prev_gyro[2] = sample->gyro[2];
    state->has_prev = 1u;

    /* Branch 2: Leaky momentum-residual integration for sustained external pushes. */
    float m_dt = IMPACT_H0_MBOT2_BODY.mass_kg * IMPACT_H0_DT_S;
    for (size_t k = 0; k < 3u; ++k) {
        state->momentum_res_int[k] = local_cfg.momentum_decay * state->momentum_res_int[k]
                                   + m_dt * a_res[k];
    }
    float p_int_mag = vec3_norm(state->momentum_res_int);

    state->last_impulse_res_mps2 = a_res_mag;
    state->last_momentum_int_ns = p_int_mag;

    bool impulsive_hit = (a_res_mag >= local_cfg.accel_impulse_thresh_mps2)
                      || (gyro_mag >= local_cfg.gyro_impulse_thresh_rads)
                      || (alpha_mag >= local_cfg.alpha_impulse_thresh_rads2);
    bool sustained_hit = (p_int_mag >= local_cfg.momentum_int_thresh_ns);

    impact_h0_trigger_reason_t reason = IMPACT_TRIGGER_NONE;
    if (impulsive_hit && sustained_hit) {
        reason = IMPACT_TRIGGER_BOTH;
    } else if (impulsive_hit) {
        reason = IMPACT_TRIGGER_IMPULSIVE;
    } else if (sustained_hit) {
        reason = IMPACT_TRIGGER_SUSTAINED_MOMENTUM;
    }
    if (out_reason != NULL) {
        *out_reason = reason;
    }
    return impulsive_hit || sustained_hit;
}

static void zero_fail_closed(impact_h0_estimate_out_t *out) {
    memset(out, 0, sizeof(*out));
    out->impact_sector = (uint8_t)IMPACT_SECTOR_NONE;
    out->bumper_zone = (uint8_t)IMPACT_SECTOR_NONE;
    out->height_band = (uint8_t)IMPACT_HEIGHT_NONE;
    out->top_hypothesis = (uint8_t)IMPACT_HYP_UNKNOWN;
    out->slam_action = (uint8_t)IMPACT_SLAM_NONE;
    out->is_contact = false;
    out->valid = false;
}

static void populate_virtual_bumper_fields(
    impact_h0_estimate_out_t *out,
    const impact_h0_surface_node_t *best_node,
    const float J[3]
) {
    if (!out->is_contact || best_node == NULL) {
        out->bumper_zone = (uint8_t)IMPACT_SECTOR_NONE;
        out->height_band = (uint8_t)IMPACT_HEIGHT_NONE;
        out->contact_normal_xy[0] = 0.0f;
        out->contact_normal_xy[1] = 0.0f;
        return;
    }

    out->bumper_zone = out->impact_sector;

    float z_ground = best_node->z + IMPACT_H0_MBOT2_BODY.wheel_radius_m;
    if (z_ground < 0.035f) {
        out->height_band = (uint8_t)IMPACT_HEIGHT_LOW;
    } else if (z_ground > 0.068f) {
        out->height_band = (uint8_t)IMPACT_HEIGHT_TOP;
    } else {
        out->height_band = (uint8_t)IMPACT_HEIGHT_MID;
    }

    float nxy = hypotf(best_node->nx, best_node->ny);
    if (nxy > 1e-4f) {
        out->contact_normal_xy[0] = best_node->nx / nxy;
        out->contact_normal_xy[1] = best_node->ny / nxy;
    } else {
        float jxy = hypotf(J[0], J[1]);
        if (jxy > 1e-5f) {
            out->contact_normal_xy[0] = -J[0] / jxy;
            out->contact_normal_xy[1] = -J[1] / jxy;
        } else {
            float bx = best_node->x - IMPACT_H0_MBOT2_BODY.com_m[0];
            float by = best_node->y - IMPACT_H0_MBOT2_BODY.com_m[1];
            float bxy = hypotf(bx, by);
            if (bxy > 1e-5f) {
                out->contact_normal_xy[0] = bx / bxy;
                out->contact_normal_xy[1] = by / bxy;
            } else {
                out->contact_normal_xy[0] = 0.0f;
                out->contact_normal_xy[1] = 0.0f;
            }
        }
    }
}

static void integrate_impulse_6d(
    const impact_h0_state_t *state,
    uint16_t i0,
    uint16_t i1,
    float has_imu,
    float J_out[3],
    float L_out[3]
) {
    const float dt = IMPACT_H0_DT_S;
    const float mass = IMPACT_H0_MBOT2_BODY.mass_kg;
    const float *d_lever = IMPACT_H0_MBOT2_BODY.imu_lever_arm_m;

    float dv_int[3] = {0.0f, 0.0f, 0.0f};
    float alpha_pred_int[3] = {0.0f, 0.0f, 0.0f};
    float gyro_cross_int[3] = {0.0f, 0.0f, 0.0f};

    for (uint16_t k = i0; k <= i1; ++k) {
        const impact_h0_sample_t *sk = ring_at(state, k);
        float w_trap = (k == i0 || k == i1) ? (0.5f * dt) : dt;

        float omega[3], a_imu[3], u_up[3], grav_spec[3];
        unit_up_or_default(sk->up, u_up);
        for (size_t ax = 0; ax < 3u; ++ax) {
            omega[ax] = sk->gyro[ax] * has_imu;
            a_imu[ax] = sk->accel_imu[ax] * has_imu;
            grav_spec[ax] = IMPACT_H0_MBOT2_BODY.gravity_mps2 * u_up[ax] * has_imu;
        }
        float w_cross_d[3], cent[3];
        vec3_cross(omega, d_lever, w_cross_d);
        vec3_cross(omega, w_cross_d, cent);

        float i_omega[3], w_cross_iw[3];
        mat3_mul_vec3(IMPACT_H0_MBOT2_BODY.inertia, omega, i_omega);
        vec3_cross(omega, i_omega, w_cross_iw);

        for (size_t ax = 0; ax < 3u; ++ax) {
            float a_int_term = a_imu[ax] - grav_spec[ax] - cent[ax] - state->scratch.a_pred[k][ax];
            dv_int[ax] += w_trap * a_int_term;
            alpha_pred_int[ax] += w_trap * state->scratch.alpha_pred[k][ax];
            gyro_cross_int[ax] += w_trap * w_cross_iw[ax];
        }
    }

    const impact_h0_sample_t *s_i0 = ring_at(state, i0);
    const impact_h0_sample_t *s_i1 = ring_at(state, i1);
    float delta_omega[3], dw_cross_d[3], delta_omega_res[3];
    for (size_t ax = 0; ax < 3u; ++ax) {
        delta_omega[ax] = (s_i1->gyro[ax] - s_i0->gyro[ax]) * has_imu;
        delta_omega_res[ax] = delta_omega[ax] - alpha_pred_int[ax];
    }
    vec3_cross(delta_omega, d_lever, dw_cross_d);

    float i_dw[3];
    mat3_mul_vec3(IMPACT_H0_MBOT2_BODY.inertia, delta_omega_res, i_dw);
    for (size_t ax = 0; ax < 3u; ++ax) {
        J_out[ax] = mass * (dv_int[ax] - dw_cross_d[ax]);
        L_out[ax] = i_dw[ax] + gyro_cross_int[ax];
    }
}

static void compute_residuals_and_onset(
    impact_h0_state_t *state,
    uint8_t imu_valid,
    uint8_t enc_valid,
    uint16_t *out_peak_idx,
    uint16_t *out_onset_idx,
    float *out_pulse_ms,
    float *out_peak_jerk
) {
    const uint16_t n = state->filled;
    const float has_imu = (imu_valid != 0u) ? 1.0f : 0.0f;
    const float dt = IMPACT_H0_DT_S;
    const float mass = IMPACT_H0_MBOT2_BODY.mass_kg;
    const float *d_lever = IMPACT_H0_MBOT2_BODY.imu_lever_arm_m;
    const float iyy = IMPACT_H0_MBOT2_BODY.inertia[1][1];
    const float pitch_lever = IMPACT_H0_MBOT2_BODY.com_m[2] + IMPACT_H0_MBOT2_BODY.wheel_radius_m;

    for (uint16_t k = 0; k < n; ++k) {
        const impact_h0_sample_t *sk = ring_at(state, k);
        const impact_h0_sample_t *s_prev = ring_at(state, (k > 0u) ? (uint16_t)(k - 1u) : 0u);
        const impact_h0_sample_t *s_next = ring_at(state, (k + 1u < n) ? (uint16_t)(k + 1u) : (uint16_t)(n - 1u));
        float span_dt = (k == 0u || k + 1u == n) ? dt : (2.0f * dt);

        float omega[3];
        float alpha_meas[3];
        float a_imu[3];
        for (size_t ax = 0; ax < 3u; ++ax) {
            omega[ax] = sk->gyro[ax] * has_imu;
            a_imu[ax] = sk->accel_imu[ax] * has_imu;
            alpha_meas[ax] = ((s_next->gyro[ax] - s_prev->gyro[ax]) * has_imu) / span_dt;
        }

        float u_up[3];
        unit_up_or_default(sk->up, u_up);
        float grav_spec[3];
        for (size_t ax = 0; ax < 3u; ++ax) {
            grav_spec[ax] = IMPACT_H0_MBOT2_BODY.gravity_mps2 * u_up[ax] * has_imu;
        }

        float tangential[3], w_cross_d[3], centripetal[3], a_com_dyn[3];
        vec3_cross(alpha_meas, d_lever, tangential);
        vec3_cross(omega, d_lever, w_cross_d);
        vec3_cross(omega, w_cross_d, centripetal);
        for (size_t ax = 0; ax < 3u; ++ax) {
            a_com_dyn[ax] = a_imu[ax] - grav_spec[ax] - tangential[ax] - centripetal[ax];
        }

        float a_pred[3] = {0.0f, 0.0f, 0.0f};
        float alpha_pred[3] = {0.0f, 0.0f, 0.0f};
        if (imu_valid != 0u && enc_valid != 0u) {
            float wheel_dv_dt = (s_next->wheel_v_mps - s_prev->wheel_v_mps) / span_dt;
            float wheel_dw_dt = (s_next->wheel_w_rads - s_prev->wheel_w_rads) / span_dt;
            float cmd_ax = clampf_h0((sk->cmd_v_mps - sk->wheel_v_mps) / 0.085f, -5.5f, 5.5f);
            float cmd_aw = clampf_h0((sk->cmd_w_rads - sk->wheel_w_rads) / 0.070f, -18.0f, 18.0f);

            float ax_p;
            if (cmd_ax * wheel_dv_dt > 0.0f) {
                float mag = fminf(fabsf(cmd_ax), fmaxf(fabsf(wheel_dv_dt), 0.75f * fabsf(cmd_ax)));
                ax_p = (cmd_ax >= 0.0f) ? mag : -mag;
            } else {
                ax_p = 0.55f * cmd_ax;
            }
            a_pred[0] = ax_p;
            a_pred[1] = sk->wheel_v_mps * sk->wheel_w_rads;
            a_pred[2] = 0.0f;

            alpha_pred[0] = 0.0f;
            alpha_pred[1] = clampf_h0(-0.22f * mass * ax_p * pitch_lever / iyy, -25.0f, 25.0f);
            if (cmd_aw * wheel_dw_dt > 0.0f) {
                float mag = fminf(fabsf(cmd_aw), fmaxf(fabsf(wheel_dw_dt), 0.75f * fabsf(cmd_aw)));
                alpha_pred[2] = (cmd_aw >= 0.0f) ? mag : -mag;
            } else {
                alpha_pred[2] = 0.55f * cmd_aw;
            }
        }

        for (size_t ax = 0; ax < 3u; ++ax) {
            state->scratch.a_pred[k][ax] = a_pred[ax];
            state->scratch.alpha_pred[k][ax] = alpha_pred[ax];
            state->scratch.a_res[k][ax] = a_com_dyn[ax] - a_pred[ax];
            state->scratch.alpha_res[k][ax] = alpha_meas[ax] - alpha_pred[ax];
        }
        float am = vec3_norm(state->scratch.a_res[k]);
        float alm = vec3_norm(state->scratch.alpha_res[k]);
        state->scratch.a_mag[k] = am;
        state->scratch.score[k] = fmaxf(am / 5.5f, alm / 35.0f);
    }

    uint16_t peak_idx = 0u;
    float peak_score = state->scratch.score[0];
    for (uint16_t k = 1u; k < n; ++k) {
        if (state->scratch.score[k] > peak_score) {
            peak_score = state->scratch.score[k];
            peak_idx = k;
        }
    }

    float onset_floor = fminf(fmaxf(0.25f * peak_score, 0.45f), 0.75f * peak_score);
    uint16_t onset_idx = peak_idx;
    while (onset_idx > 0u
           && (uint16_t)(peak_idx - (onset_idx - 1u)) <= IMPACT_H0_IMPACT_WINDOW_SAMPLES
           && state->scratch.score[onset_idx - 1u] >= onset_floor) {
        onset_idx--;
    }

    float half_peak = 0.5f * fmaxf(state->scratch.a_mag[peak_idx], 1e-6f);
    uint16_t left_idx = peak_idx;
    while (left_idx > 0u && state->scratch.a_mag[left_idx - 1u] >= half_peak) {
        left_idx--;
    }
    uint16_t right_idx = peak_idx;
    while (right_idx + 1u < n && state->scratch.a_mag[right_idx + 1u] >= half_peak) {
        right_idx++;
    }
    float pulse_ms = (right_idx > left_idx)
                   ? ((float)(right_idx - left_idx) * dt * 1000.0f)
                   : (dt * 1000.0f);

    uint16_t j_start = (onset_idx > 0u) ? (uint16_t)(onset_idx - 1u) : 0u;
    uint16_t j_end = (right_idx + 1u < n) ? (uint16_t)(right_idx + 1u) : (uint16_t)(n - 1u);
    float peak_jerk = 0.0f;
    for (uint16_t k = j_start; k <= j_end; ++k) {
        uint16_t kp = (k > 0u) ? (uint16_t)(k - 1u) : 0u;
        uint16_t kn = (k + 1u < n) ? (uint16_t)(k + 1u) : (uint16_t)(n - 1u);
        float span_dt = (k == 0u || k + 1u == n) ? dt : (2.0f * dt);
        float da[3];
        for (size_t ax = 0; ax < 3u; ++ax) {
            da[ax] = (state->scratch.a_res[kn][ax] - state->scratch.a_res[kp][ax]) / span_dt;
        }
        float jm = vec3_norm(da);
        if (jm > peak_jerk) {
            peak_jerk = jm;
        }
    }

    *out_peak_idx = peak_idx;
    *out_onset_idx = onset_idx;
    *out_pulse_ms = pulse_ms;
    *out_peak_jerk = peak_jerk;
}

bool impact_h0_estimate(
    impact_h0_state_t *state,
    const impact_h0_model_t *model,
    const impact_h0_modality_mask_t *modality_override,
    const impact_h0_slam_obstacle_t *slam_obstacles_xy,
    uint16_t num_slam_obstacles,
    impact_h0_estimate_out_t *out
) {
    if (out == NULL) {
        return false;
    }
    zero_fail_closed(out);

    if (state == NULL || model == NULL || state->fault != 0u || state->filled < 4u
        || state->filled > IMPACT_H0_RING_LEN) {
        return false;
    }
    if (!weights_are_valid(model->weights)
        || !surface_nodes_are_valid(model->surface_nodes, model->num_surface_nodes)) {
        return false;
    }
    if (num_slam_obstacles > 0u) {
        if (slam_obstacles_xy == NULL || num_slam_obstacles > IMPACT_H0_MAX_SLAM_OBSTACLES) {
            return false;
        }
        for (uint16_t i = 0; i < num_slam_obstacles; ++i) {
            if (!isfinite(slam_obstacles_xy[i].x) || !isfinite(slam_obstacles_xy[i].y)) {
                return false;
            }
        }
    }

    const uint16_t n = state->filled;
    for (uint16_t k = 0; k < n; ++k) {
        if (!sample_is_finite(ring_at(state, k))) {
            return false;
        }
    }

    /* Resolve active modality mask (override or latest frame). */
    const impact_h0_sample_t *latest = ring_at(state, (uint16_t)(n - 1u));
    uint8_t imu_valid = (modality_override != NULL) ? modality_override->imu_valid : latest->imu_valid;
    uint8_t enc_valid = (modality_override != NULL) ? modality_override->encoder_valid : latest->encoder_valid;
    uint8_t mic_valid = (modality_override != NULL) ? modality_override->mic_valid : latest->mic_valid;
    uint8_t map_valid = (modality_override != NULL) ? modality_override->map_valid : latest->map_valid;
    float has_imu = (imu_valid != 0u) ? 1.0f : 0.0f;
    float has_enc = (enc_valid != 0u) ? 1.0f : 0.0f;

    const float mass = IMPACT_H0_MBOT2_BODY.mass_kg;

    /* 1 & 2. Newton-Euler residuals, onset, pulse duration, and peak jerk extraction. */
    uint16_t peak_idx = 0u;
    uint16_t onset_idx = 0u;
    float pulse_ms = 0.0f;
    float peak_jerk = 0.0f;
    compute_residuals_and_onset(state, imu_valid, enc_valid,
                                &peak_idx, &onset_idx, &pulse_ms, &peak_jerk);

    /* 3. Differentiation-free 6D impulse integration over [i0, i1]. */
    uint16_t i0 = (onset_idx > 0u) ? (uint16_t)(onset_idx - 1u) : 0u;
    uint16_t i1 = (uint16_t)(onset_idx + IMPACT_H0_IMPACT_WINDOW_SAMPLES);
    if (i1 >= n) {
        i1 = (uint16_t)(n - 1u);
        if (i1 > IMPACT_H0_IMPACT_WINDOW_SAMPLES) {
            uint16_t min_i0 = (uint16_t)(i1 - IMPACT_H0_IMPACT_WINDOW_SAMPLES);
            if (i0 > min_i0) {
                i0 = min_i0;
            }
        } else {
            i0 = 0u;
        }
    }
    if (i1 <= i0 && i1 + 1u < n) {
        i1 = (uint16_t)(i0 + 1u);
    }

    float J[3], L[3];
    integrate_impulse_6d(state, i0, i1, has_imu, J, L);
    float j_mag = vec3_norm(J);
    float l_mag = vec3_norm(L);
    float j_horiz = hypotf(J[0], J[1]);

    /* 4. Pre-window velocities, command steps, work-energy invariant, and acoustic summary. */
    uint16_t pre_count = (uint16_t)(onset_idx + 1u);
    float v_pre = 0.0f;
    float w_pre = 0.0f;
    if (enc_valid != 0u) {
        for (uint16_t k = 0; k < pre_count; ++k) {
            state->scratch.sort_tmp[k] = ring_at(state, k)->wheel_v_mps;
        }
        v_pre = median_small(state->scratch.sort_tmp, pre_count);
        for (uint16_t k = 0; k < pre_count; ++k) {
            state->scratch.sort_tmp[k] = ring_at(state, k)->wheel_w_rads;
        }
        w_pre = median_small(state->scratch.sort_tmp, pre_count);
    }

    uint16_t c_lo = (onset_idx > 12u) ? (uint16_t)(onset_idx - 12u) : 0u;
    uint16_t c_hi = (onset_idx + 12u < n) ? (uint16_t)(onset_idx + 12u) : (uint16_t)(n - 1u);
    float cmd_step_v = 0.0f;
    float cmd_step_w = 0.0f;
    if (enc_valid != 0u) {
        float cv_min = ring_at(state, c_lo)->cmd_v_mps;
        float cv_max = cv_min;
        float cw_min = ring_at(state, c_lo)->cmd_w_rads;
        float cw_max = cw_min;
        for (uint16_t k = (uint16_t)(c_lo + 1u); k <= c_hi; ++k) {
            float cv = ring_at(state, k)->cmd_v_mps;
            float cw = ring_at(state, k)->cmd_w_rads;
            if (cv < cv_min) cv_min = cv;
            if (cv > cv_max) cv_max = cv;
            if (cw < cw_min) cw_min = cw;
            if (cw > cw_max) cw_max = cw;
        }
        cmd_step_v = cv_max - cv_min;
        cmd_step_w = cw_max - cw_min;
    }

    float v_pre_vec[3] = {v_pre, 0.0f, 0.0f};
    float w_pre_vec[3] = {0.0f, 0.0f, w_pre};
    float inv_i_l[3];
    mat3_mul_vec3(IMPACT_H0_MBOT2_BODY.inv_inertia, L, inv_i_l);
    float k_imp = 0.5f * vec3_dot(J, J) / mass + 0.5f * vec3_dot(L, inv_i_l);
    float delta_k = vec3_dot(v_pre_vec, J) + vec3_dot(w_pre_vec, L) + k_imp;
    float rho_k = clampf_h0(delta_k / fmaxf(k_imp, 1e-9f), -4.0f, 4.0f);

    float pre_speed = fabsf(v_pre) + IMPACT_H0_MBOT2_BODY.body_radius_m * fabsf(w_pre);
    bool is_top_like = (J[2] < -0.015f) && (fabsf(J[2]) > 0.9f * fmaxf(j_horiz, 1e-6f));
    float p_ext;
    if (is_top_like) {
        p_ext = 0.95f;
    } else if (enc_valid != 0u && pre_speed < 0.045f) {
        p_ext = 0.95f;
    } else if (enc_valid != 0u) {
        p_ext = sigmoidf_h0((rho_k - 0.18f) / 0.24f);
    } else {
        p_ext = 0.35f;
    }
    float w_self = 1.0f - p_ext;

    /* Streaming 4-band acoustic energy summary ([low, mid, high, total] at 200 Hz). */
    float ac_snr = 0.0f;
    float ac_h2l = 0.5f;
    if (mic_valid != 0u) {
        uint16_t ac_pre_end = (onset_idx > 0u) ? onset_idx : 1u;
        float e_pre_sum = 0.0f;
        for (uint16_t k = 0; k < ac_pre_end; ++k) {
            e_pre_sum += ring_at(state, k)->acoustic_bands[3];
        }
        float e_pre_mean = e_pre_sum / (float)ac_pre_end;

        float sum_low = 0.0f, sum_high = 0.0f, e_imp_sum = 0.0f;
        uint16_t imp_cnt = (uint16_t)(i1 - i0 + 1u);
        for (uint16_t k = i0; k <= i1; ++k) {
            const impact_h0_sample_t *sk = ring_at(state, k);
            sum_low += sk->acoustic_bands[0];
            sum_high += sk->acoustic_bands[2];
            e_imp_sum += sk->acoustic_bands[3];
        }
        float e_imp_mean = e_imp_sum / (float)imp_cnt;
        ac_snr = clampf_h0(10.0f * log10f(fmaxf(e_imp_mean, 1e-9f) / fmaxf(e_pre_mean, 1e-9f)),
                           -10.0f, 40.0f);
        ac_h2l = fminf((sum_high + 1e-9f) / (sum_low + 1e-9f), 3.0f);
    }

    /* 5. Exterior CAD surface localization (7-term H0 surface fusion). */
    const impact_h0_weights_t *w = model->weights;
    const impact_h0_surface_node_t *nodes = model->surface_nodes;
    const uint16_t m_nodes = model->num_surface_nodes;

    float j_hat[3] = {0.0f, 0.0f, 0.0f};
    if (j_mag > 1e-9f) {
        j_hat[0] = J[0] / j_mag;
        j_hat[1] = J[1] / j_mag;
        j_hat[2] = J[2] / j_mag;
    }
    float v_scale = fmaxf(0.08f, fabsf(v_pre) + IMPACT_H0_MBOT2_BODY.body_radius_m * fabsf(w_pre));
    float min_moment_err = 1e9f;

    for (uint16_t i = 0; i < m_nodes; ++i) {
        float pt[3] = {nodes[i].x, nodes[i].y, nodes[i].z};
        float nrm[3] = {nodes[i].nx, nodes[i].ny, nodes[i].nz};
        float r_rel[3] = {
            pt[0] - IMPACT_H0_MBOT2_BODY.com_m[0],
            pt[1] - IMPACT_H0_MBOT2_BODY.com_m[1],
            pt[2] - IMPACT_H0_MBOT2_BODY.com_m[2]
        };
        float l_pred[3], l_diff[3];
        vec3_cross(r_rel, J, l_pred);
        l_diff[0] = l_pred[0] - L[0];
        l_diff[1] = l_pred[1] - L[1];
        l_diff[2] = l_pred[2] - L[2];
        float moment_err_m = vec3_norm(l_diff) / fmaxf(j_mag, 1e-6f);
        if (moment_err_m < min_moment_err) {
            min_moment_err = moment_err_m;
        }

        float compression = -vec3_dot(nrm, j_hat);
        float w_cross_p[3], v_point[3];
        vec3_cross(w_pre_vec, pt, w_cross_p);
        v_point[0] = v_pre_vec[0] + w_cross_p[0];
        v_point[1] = v_pre_vec[1] + w_cross_p[1];
        v_point[2] = v_pre_vec[2] + w_cross_p[2];
        float v_app = tanhf(vec3_dot(v_point, nrm) / v_scale) * has_enc;
        float v_opp = tanhf(-vec3_dot(v_point, j_hat) / v_scale) * has_enc;

        float ac_surf_term = 0.0f;
        if (mic_valid != 0u) {
            float dm[3] = {
                pt[0] - IMPACT_H0_MBOT2_BODY.mic_xyz_m[0],
                pt[1] - IMPACT_H0_MBOT2_BODY.mic_xyz_m[1],
                pt[2] - IMPACT_H0_MBOT2_BODY.mic_xyz_m[2]
            };
            float d_mic = vec3_norm(dm);
            float expected_h2l = 1.6f * expf(-14.0f * d_mic);
            float lr = logf((ac_h2l + 0.08f) / (expected_h2l + 0.08f)) / 1.8f;
            ac_surf_term = -0.5f * lr * lr;
        }

        float slam_surf_term = 0.0f;
        if (map_valid != 0u && num_slam_obstacles > 0u) {
            float min_d = 0.15f;
            for (uint16_t oi = 0; oi < num_slam_obstacles; ++oi) {
                float dxy = hypotf(pt[0] - slam_obstacles_xy[oi].x, pt[1] - slam_obstacles_xy[oi].y);
                if (dxy < min_d) {
                    min_d = dxy;
                }
            }
            float ratio = min_d / 0.030f;
            slam_surf_term = -w_self * 0.5f * ratio * ratio;
        }

        float comp_pen = fmaxf(0.0f, 0.15f - compression) / 0.16f;
        float mom_r = moment_err_m / 0.012f;
        float sf[IMPACT_H0_SURFACE_FEAT_DIM];
        sf[0] = -0.5f * mom_r * mom_r;
        sf[1] = -0.5f * comp_pen * comp_pen;
        sf[2] = compression;
        sf[3] = w_self * v_app;
        sf[4] = w_self * v_opp;
        sf[5] = ac_surf_term;
        sf[6] = slam_surf_term;

        float logit = 0.0f;
        for (size_t f = 0; f < IMPACT_H0_SURFACE_FEAT_DIM; ++f) {
            logit += sf[f] * w->w_surface[f];
        }
        state->scratch.surface_logits[i] = logit;
    }

    softmax_vec(state->scratch.surface_logits, out->surface_probs, (size_t)m_nodes);
    out->num_surface_probs = m_nodes;

    uint16_t best_node = 0u;
    float best_p = out->surface_probs[0];
    float entropy = 0.0f;
    float sector_sum = 0.0f;
    for (uint16_t i = 0; i < m_nodes; ++i) {
        float p = out->surface_probs[i];
        if (p > best_p) {
            best_p = p;
            best_node = i;
        }
        entropy -= p * logf(fmaxf(p, 1e-15f));
        if (nodes[i].sector_id < IMPACT_H0_NUM_EXTERIOR_SECTORS) {
            out->sector_probs[nodes[i].sector_id] += p;
            sector_sum += p;
        }
    }
    if (sector_sum > 1e-9f) {
        for (size_t s = 0; s < IMPACT_H0_NUM_EXTERIOR_SECTORS; ++s) {
            out->sector_probs[s] /= sector_sum;
        }
    }
    float max_ent = logf((float)((m_nodes > 2u) ? m_nodes : 2u));
    float loc_conf = clampf_h0(1.0f - entropy / max_ent, 0.0f, 1.0f);

    /* Compute MAP node line-of-action miss. */
    float map_r[3] = {
        nodes[best_node].x - IMPACT_H0_MBOT2_BODY.com_m[0],
        nodes[best_node].y - IMPACT_H0_MBOT2_BODY.com_m[1],
        nodes[best_node].z - IMPACT_H0_MBOT2_BODY.com_m[2]
    };
    float map_lp[3], map_ld[3];
    vec3_cross(map_r, J, map_lp);
    map_ld[0] = map_lp[0] - L[0];
    map_ld[1] = map_lp[1] - L[1];
    map_ld[2] = map_lp[2] - L[2];
    float line_miss_m = vec3_norm(map_ld) / fmaxf(j_mag, 1e-6f);

    /* 6. 13-D physics features + temperature-calibrated 6-hypothesis softmax. */
    float phys_feat[IMPACT_H0_PHYS_FEAT_DIM];
    phys_feat[0] = j_mag;
    phys_feat[1] = l_mag * 100.0f;
    phys_feat[2] = state->scratch.a_mag[peak_idx];
    phys_feat[3] = peak_jerk * 0.001f;
    phys_feat[4] = pulse_ms * 0.01f;
    phys_feat[5] = rho_k;
    phys_feat[6] = pre_speed;
    phys_feat[7] = cmd_step_v;
    phys_feat[8] = cmd_step_w;
    phys_feat[9] = J[2] / fmaxf(j_horiz, 0.01f);
    phys_feat[10] = (mic_valid != 0u) ? (ac_snr * 0.1f) : 0.0f;
    phys_feat[11] = min_moment_err * 100.0f;
    phys_feat[12] = is_top_like ? 1.0f : 0.0f;

    float xpn[IMPACT_H0_PHYS_FEAT_DIM];
    for (size_t j = 0; j < IMPACT_H0_PHYS_FEAT_DIM; ++j) {
        out->phys_features[j] = phys_feat[j];
        xpn[j] = (phys_feat[j] - w->p_mean[j]) / w->p_std[j];
    }

    float hyp_logits[IMPACT_H0_NUM_HYPOTHESES];
    float inv_temp = 1.0f / w->temperature;
    for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        float acc = w->b_hyp[c];
        for (size_t j = 0; j < IMPACT_H0_PHYS_FEAT_DIM; ++j) {
            acc += w->w_hyp[c][j] * xpn[j];
        }
        hyp_logits[c] = acc * inv_temp;
        if (!isfinite(hyp_logits[c])) {
            zero_fail_closed(out);
            return false;
        }
    }
    softmax_vec(hyp_logits, out->hypothesis_probs, IMPACT_H0_NUM_HYPOTHESES);

    uint8_t top_hyp = 0u;
    float best_hp = out->hypothesis_probs[0];
    for (uint8_t c = 1u; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        if (out->hypothesis_probs[c] > best_hp) {
            best_hp = out->hypothesis_probs[c];
            top_hyp = c;
        }
    }

    float contact_prob = out->hypothesis_probs[IMPACT_HYP_STATIONARY_OBSTACLE]
                       + out->hypothesis_probs[IMPACT_HYP_MOVING_EXTERNAL_OBJECT]
                       + out->hypothesis_probs[IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH];
    bool is_contact = (contact_prob >= 0.5f) && (j_mag >= 0.022f);

    impact_h0_slam_action_t slam_act = IMPACT_SLAM_NONE;
    if (is_contact && top_hyp != IMPACT_HYP_INTERNAL_DISTURBANCE
        && top_hyp != IMPACT_HYP_GROUND_DISTURBANCE) {
        if (top_hyp == IMPACT_HYP_STATIONARY_OBSTACLE) {
            slam_act = IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY;
        } else {
            slam_act = IMPACT_SLAM_INFLATE_UNCERTAINTY;
        }
    }

    out->impulse_6d[0] = J[0];
    out->impulse_6d[1] = J[1];
    out->impulse_6d[2] = J[2];
    out->impulse_6d[3] = L[0];
    out->impulse_6d[4] = L[1];
    out->impulse_6d[5] = L[2];
    out->surface_entropy_nats = entropy;
    out->line_miss_m = line_miss_m;
    out->energy_ratio_rho = rho_k;
    out->contact_probability = contact_prob;
    out->top_hypothesis = top_hyp;
    out->slam_action = (uint8_t)slam_act;
    out->is_contact = is_contact;

    if (is_contact) {
        out->contact_point_m[0] = nodes[best_node].x;
        out->contact_point_m[1] = nodes[best_node].y;
        out->contact_point_m[2] = nodes[best_node].z;
        out->contact_normal[0] = nodes[best_node].nx;
        out->contact_normal[1] = nodes[best_node].ny;
        out->contact_normal[2] = nodes[best_node].nz;
        out->localization_confidence = loc_conf;
        uint8_t best_sec = 0u;
        float best_sp = out->sector_probs[0];
        for (uint8_t s = 1u; s < IMPACT_H0_NUM_EXTERIOR_SECTORS; ++s) {
            if (out->sector_probs[s] > best_sp) {
                best_sp = out->sector_probs[s];
                best_sec = s;
            }
        }
        out->impact_sector = best_sec;
        populate_virtual_bumper_fields(out, &nodes[best_node], J);
    } else {
        out->contact_point_m[0] = 0.0f;
        out->contact_point_m[1] = 0.0f;
        out->contact_point_m[2] = 0.0f;
        out->contact_normal[0] = 0.0f;
        out->contact_normal[1] = 0.0f;
        out->contact_normal[2] = 0.0f;
        out->localization_confidence = 0.0f;
        out->impact_sector = (uint8_t)IMPACT_SECTOR_NONE;
        populate_virtual_bumper_fields(out, NULL, J);
    }

    /* Final fail-closed check on all outputs. */
    for (size_t i = 0; i < 6u; ++i) {
        if (!isfinite(out->impulse_6d[i]) || !isfinite(out->hypothesis_probs[i])) {
            zero_fail_closed(out);
            return false;
        }
    }
    if (!isfinite(out->surface_entropy_nats) || !isfinite(out->localization_confidence)
        || !isfinite(out->contact_normal_xy[0]) || !isfinite(out->contact_normal_xy[1])) {
        zero_fail_closed(out);
        return false;
    }

    out->valid = true;
    return true;
}

static void fill_safe_no_imu(impact_h0_result_t *out, uint16_t m_nodes) {
    zero_fail_closed(out);
    out->num_surface_probs = m_nodes;
    if (m_nodes > 0u) {
        float u_node = 1.0f / (float)m_nodes;
        for (uint16_t i = 0; i < m_nodes; ++i) {
            out->surface_probs[i] = u_node;
        }
    }
    float u_sec = 1.0f / (float)IMPACT_H0_NUM_EXTERIOR_SECTORS;
    for (size_t s = 0; s < IMPACT_H0_NUM_EXTERIOR_SECTORS; ++s) {
        out->sector_probs[s] = u_sec;
    }
    for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        out->hypothesis_probs[c] = 0.08f;
    }
    out->hypothesis_probs[IMPACT_HYP_UNKNOWN] = 1.0f - 0.08f * (float)(IMPACT_H0_NUM_HYPOTHESES - 1u);
    out->top_hypothesis = (uint8_t)IMPACT_HYP_UNKNOWN;
    out->slam_action = (uint8_t)IMPACT_SLAM_NONE;
    out->impact_sector = (uint8_t)IMPACT_SECTOR_NONE;
    out->bumper_zone = (uint8_t)IMPACT_SECTOR_NONE;
    out->height_band = (uint8_t)IMPACT_HEIGHT_NONE;
    out->is_contact = false;
    out->valid = true;
}

bool impact_h04_estimate_ex(
    impact_h0_state_t *state,
    const impact_h04_model_t *model,
    const impact_h0_modality_mask_t *modality_override,
    const float (*slam_obstacles_body)[2],
    size_t num_slam_obstacles,
    impact_h0_result_t *out
) {
    if (out == NULL) {
        return false;
    }
    zero_fail_closed(out);

    if (state == NULL || model == NULL || state->fault != 0u || state->filled < 4u
        || state->filled > IMPACT_H0_RING_LEN) {
        return false;
    }
    if (!weights_h04_are_valid(model->weights)
        || !surface_nodes_are_valid(model->surface_nodes, model->num_surface_nodes)) {
        return false;
    }
    if (num_slam_obstacles > 0u) {
        if (slam_obstacles_body == NULL || num_slam_obstacles > (size_t)IMPACT_H0_MAX_SLAM_OBSTACLES) {
            return false;
        }
        for (size_t i = 0; i < num_slam_obstacles; ++i) {
            if (!isfinite(slam_obstacles_body[i][0]) || !isfinite(slam_obstacles_body[i][1])) {
                return false;
            }
        }
    }

    const uint16_t n = state->filled;
    uint16_t clip_cnt = 0u;
    for (uint16_t k = 0; k < n; ++k) {
        const impact_h0_sample_t *sk = ring_at(state, k);
        if (!sample_is_finite(sk)) {
            return false;
        }
        if (fabsf(sk->accel_imu[0]) >= 77.0f
            || fabsf(sk->accel_imu[1]) >= 77.0f
            || fabsf(sk->accel_imu[2]) >= 77.0f) {
            clip_cnt++;
        }
    }

    const impact_h0_sample_t *latest = ring_at(state, (uint16_t)(n - 1u));
    uint8_t imu_valid = (modality_override != NULL) ? modality_override->imu_valid : latest->imu_valid;
    uint8_t enc_valid = (modality_override != NULL) ? modality_override->encoder_valid : latest->encoder_valid;
    uint8_t mic_valid = (modality_override != NULL) ? modality_override->mic_valid : latest->mic_valid;
    uint8_t map_valid = (modality_override != NULL) ? modality_override->map_valid : latest->map_valid;

    const impact_h04_weights_t *w = model->weights;
    const impact_h0_surface_node_t *nodes = model->surface_nodes;
    const uint16_t m_nodes = model->num_surface_nodes;

    if (imu_valid == 0u) {
        fill_safe_no_imu(out, m_nodes);
        return true;
    }

    float clip_frac = (float)clip_cnt / (float)n;
    float r_imu = clampf_h0(1.0f - 0.45f * fminf(clip_frac * 5.0f, 1.0f), 0.35f, 1.0f);
    float r_enc = (enc_valid != 0u) ? 1.0f : 0.0f;
    float r_mic = (mic_valid != 0u) ? 1.0f : 0.0f;
    float r_map = (map_valid != 0u && slam_obstacles_body != NULL && num_slam_obstacles > 0u) ? 1.0f : 0.0f;

    const float mass = IMPACT_H0_MBOT2_BODY.mass_kg;
    const float dt = IMPACT_H0_DT_S;

    /* 1 & 2. Newton-Euler residuals, onset, pulse width, and peak jerk. */
    uint16_t peak_idx = 0u;
    uint16_t onset_idx = 0u;
    float pulse_ms = 0.0f;
    float peak_jerk = 0.0f;
    compute_residuals_and_onset(state, imu_valid, enc_valid,
                                &peak_idx, &onset_idx, &pulse_ms, &peak_jerk);

    /* 3. Impulsive 6D impulse [i0, i1] AND sustained-window 6D impulse [si0, si1]. */
    uint16_t i0 = (onset_idx > 0u) ? (uint16_t)(onset_idx - 1u) : 0u;
    uint16_t i1 = (uint16_t)(onset_idx + IMPACT_H0_IMPACT_WINDOW_SAMPLES);
    if (i1 >= n) {
        i1 = (uint16_t)(n - 1u);
        if (i1 > IMPACT_H0_IMPACT_WINDOW_SAMPLES) {
            uint16_t min_i0 = (uint16_t)(i1 - IMPACT_H0_IMPACT_WINDOW_SAMPLES);
            if (i0 > min_i0) {
                i0 = min_i0;
            }
        } else {
            i0 = 0u;
        }
    }
    if (i1 <= i0 && i1 + 1u < n) {
        i1 = (uint16_t)(i0 + 1u);
    }

    float J[3], L[3];
    integrate_impulse_6d(state, i0, i1, 1.0f, J, L);
    float j_mag = vec3_norm(J);
    float l_mag = vec3_norm(L);
    float j_horiz = hypotf(J[0], J[1]);

    /* Half-peak pulse width on acceleration residual (argmax of a_mag). */
    uint16_t pk_a = 0u;
    float pk_a_val = state->scratch.a_mag[0];
    for (uint16_t k = 1u; k < n; ++k) {
        if (state->scratch.a_mag[k] > pk_a_val) {
            pk_a_val = state->scratch.a_mag[k];
            pk_a = k;
        }
    }
    float half_pk_a = 0.5f * fmaxf(pk_a_val, 1e-6f);
    uint16_t la = pk_a;
    while (la > 0u && state->scratch.a_mag[la - 1u] >= half_pk_a) {
        la--;
    }
    uint16_t ra = pk_a;
    while (ra + 1u < n && state->scratch.a_mag[ra + 1u] >= half_pk_a) {
        ra++;
    }
    float pulse_ms_sust = (ra > la) ? ((float)(ra - la) * dt * 1000.0f) : (dt * 1000.0f);

    /* When an ongoing sustained push is evaluated causally at the right edge of the ring,
     * onset_idx (capped to 4-sample lookback) sits near n-1; anchor the sustained window
     * at the left half-peak boundary la so the full accumulated push in the ring is integrated. */
    uint16_t sust_onset = (onset_idx + IMPACT_H04_SUST_WINDOW_SAMPLES >= n && la < onset_idx)
                        ? la : onset_idx;
    uint16_t si0 = (sust_onset > 0u) ? (uint16_t)(sust_onset - 1u) : 0u;
    uint16_t si1 = (uint16_t)(sust_onset + IMPACT_H04_SUST_WINDOW_SAMPLES);
    if (si1 >= n) {
        si1 = (uint16_t)(n - 1u);
    }
    if (si1 <= si0 && si0 + 1u < n) {
        si1 = (uint16_t)(si0 + 1u);
    }
    float J_sust[3], L_sust[3];
    integrate_impulse_6d(state, si0, si1, 1.0f, J_sust, L_sust);
    float j_sust_mag = vec3_norm(J_sust);
    float j_sust_horiz = hypotf(J_sust[0], J_sust[1]);

    /* 4. Pre/impact/post/sustained window statistics & work-energy invariants. */
    uint16_t pre_count = (uint16_t)(onset_idx + 1u);
    uint16_t imp_end = (uint16_t)(onset_idx + IMPACT_H0_IMPACT_WINDOW_SAMPLES);
    if (imp_end >= n) {
        imp_end = (uint16_t)(n - 1u);
    }
    uint16_t post_start = imp_end;
    uint16_t post_end = (uint16_t)(post_start + IMPACT_H04_SUST_WINDOW_SAMPLES);
    if (post_end >= n) {
        post_end = (uint16_t)(n - 1u);
    }
    uint16_t sust_end = (uint16_t)(sust_onset + IMPACT_H04_SUST_WINDOW_SAMPLES);
    if (sust_end >= n) {
        sust_end = (uint16_t)(n - 1u);
    }

    float v_pre = 0.0f;
    float w_pre = 0.0f;
    float v_post = 0.0f;
    float cmd_v_pre = 0.0f;
    float cmd_w_pre = 0.0f;
    if (enc_valid != 0u) {
        for (uint16_t k = 0; k < pre_count; ++k) {
            state->scratch.sort_tmp[k] = ring_at(state, k)->wheel_v_mps;
        }
        v_pre = median_small(state->scratch.sort_tmp, pre_count);
        for (uint16_t k = 0; k < pre_count; ++k) {
            state->scratch.sort_tmp[k] = ring_at(state, k)->wheel_w_rads;
        }
        w_pre = median_small(state->scratch.sort_tmp, pre_count);
        for (uint16_t k = 0; k < pre_count; ++k) {
            state->scratch.sort_tmp[k] = ring_at(state, k)->cmd_v_mps;
        }
        cmd_v_pre = median_small(state->scratch.sort_tmp, pre_count);
        for (uint16_t k = 0; k < pre_count; ++k) {
            state->scratch.sort_tmp[k] = ring_at(state, k)->cmd_w_rads;
        }
        cmd_w_pre = median_small(state->scratch.sort_tmp, pre_count);

        float vp_sum = 0.0f;
        uint16_t post_cnt = (uint16_t)(post_end - post_start + 1u);
        for (uint16_t k = post_start; k <= post_end; ++k) {
            vp_sum += ring_at(state, k)->wheel_v_mps;
        }
        v_post = vp_sum / (float)post_cnt;
    }

    uint16_t c_lo = (onset_idx > 12u) ? (uint16_t)(onset_idx - 12u) : 0u;
    uint16_t c_hi = (onset_idx + 12u < n) ? (uint16_t)(onset_idx + 12u) : (uint16_t)(n - 1u);
    float cmd_step_v = 0.0f;
    float cmd_step_w = 0.0f;
    float cmd_step_v_s = 0.0f;
    float cmd_step_w_s = 0.0f;
    float cmd_v_delta_s = 0.0f;
    if (enc_valid != 0u) {
        float cv_min = ring_at(state, c_lo)->cmd_v_mps;
        float cv_max = cv_min;
        float cw_min = ring_at(state, c_lo)->cmd_w_rads;
        float cw_max = cw_min;
        for (uint16_t k = (uint16_t)(c_lo + 1u); k <= c_hi; ++k) {
            float cv = ring_at(state, k)->cmd_v_mps;
            float cw = ring_at(state, k)->cmd_w_rads;
            if (cv < cv_min) cv_min = cv;
            if (cv > cv_max) cv_max = cv;
            if (cw < cw_min) cw_min = cw;
            if (cw > cw_max) cw_max = cw;
        }
        cmd_step_v = cv_max - cv_min;
        cmd_step_w = cw_max - cw_min;

        uint16_t cs_lo = (onset_idx > 16u) ? (uint16_t)(onset_idx - 16u) : 0u;
        uint16_t cs_hi = sust_end;
        float csv_min = ring_at(state, cs_lo)->cmd_v_mps;
        float csv_max = csv_min;
        float csw_min = ring_at(state, cs_lo)->cmd_w_rads;
        float csw_max = csw_min;
        for (uint16_t k = (uint16_t)(cs_lo + 1u); k <= cs_hi; ++k) {
            float cv = ring_at(state, k)->cmd_v_mps;
            float cw = ring_at(state, k)->cmd_w_rads;
            if (cv < csv_min) csv_min = cv;
            if (cv > csv_max) csv_max = cv;
            if (cw < csw_min) csw_min = cw;
            if (cw > csw_max) csw_max = cw;
        }
        cmd_step_v_s = csv_max - csv_min;
        cmd_step_w_s = csw_max - csw_min;
        float cv_ip_sum = 0.0f;
        uint16_t cv_ip_cnt = 0u;
        for (uint16_t k = onset_idx; k <= post_end; ++k) {
            cv_ip_sum += ring_at(state, k)->cmd_v_mps;
            cv_ip_cnt++;
        }
        float cmd_v_post = (cv_ip_cnt > 0u) ? (cv_ip_sum / (float)cv_ip_cnt) : cmd_v_pre;
        cmd_v_delta_s = cmd_v_post - cmd_v_pre;
    }

    float v_pre_vec[3] = {v_pre, 0.0f, 0.0f};
    float w_pre_vec[3] = {0.0f, 0.0f, w_pre};
    float inv_i_l[3];
    mat3_mul_vec3(IMPACT_H0_MBOT2_BODY.inv_inertia, L, inv_i_l);
    float k_imp = 0.5f * vec3_dot(J, J) / mass + 0.5f * vec3_dot(L, inv_i_l);
    float delta_k = vec3_dot(v_pre_vec, J) + vec3_dot(w_pre_vec, L) + k_imp;
    float rho_k = clampf_h0(delta_k / fmaxf(k_imp, 1e-9f), -4.0f, 4.0f);

    float inv_i_ls[3];
    mat3_mul_vec3(IMPACT_H0_MBOT2_BODY.inv_inertia, L_sust, inv_i_ls);
    float k_sust = 0.5f * vec3_dot(J_sust, J_sust) / mass + 0.5f * vec3_dot(L_sust, inv_i_ls);
    float dk_sust = vec3_dot(v_pre_vec, J_sust) + vec3_dot(w_pre_vec, L_sust) + k_sust;
    float rho_sust = clampf_h0(dk_sust / fmaxf(k_sust, 1e-9f), -2.0f, 2.5f);

    float pre_speed = fabsf(v_pre) + IMPACT_H0_MBOT2_BODY.body_radius_m * fabsf(w_pre);
    bool is_top_like = (J[2] < -0.015f) && (fabsf(J[2]) > 0.9f * fmaxf(j_horiz, 1e-6f));
    float p_ext;
    if (is_top_like) {
        p_ext = 0.95f;
    } else if (enc_valid != 0u && pre_speed < 0.045f) {
        p_ext = 0.95f;
    } else if (enc_valid != 0u) {
        p_ext = sigmoidf_h0((rho_k - 0.18f) / 0.24f);
    } else {
        p_ext = 0.35f;
    }
    float w_self = 1.0f - p_ext;

    /* Streaming 4-band acoustic energy summary + pre/impact log-RMS contrast. */
    float ac_snr = 0.0f;
    float ac_h2l = 0.5f;
    float ac_ratio = 0.0f;
    if (mic_valid != 0u) {
        uint16_t ac_pre_end = (onset_idx > 0u) ? onset_idx : 1u;
        float e_pre_sum = 0.0f;
        for (uint16_t k = 0; k < ac_pre_end; ++k) {
            e_pre_sum += ring_at(state, k)->acoustic_bands[3];
        }
        float e_pre_mean = e_pre_sum / (float)ac_pre_end;

        float sum_low = 0.0f, sum_high = 0.0f, e_imp_sum = 0.0f;
        uint16_t imp_cnt = (uint16_t)(i1 - i0 + 1u);
        for (uint16_t k = i0; k <= i1; ++k) {
            const impact_h0_sample_t *sk = ring_at(state, k);
            sum_low += sk->acoustic_bands[0];
            sum_high += sk->acoustic_bands[2];
            e_imp_sum += sk->acoustic_bands[3];
        }
        float e_imp_mean = e_imp_sum / (float)imp_cnt;
        ac_snr = clampf_h0(10.0f * log10f(fmaxf(e_imp_mean, 1e-9f) / fmaxf(e_pre_mean, 1e-9f)),
                           -10.0f, 40.0f);
        ac_h2l = fminf((sum_high + 1e-9f) / (sum_low + 1e-9f), 3.0f);
        float r_pre_ac = sqrtf(fmaxf(e_pre_mean, 0.0f));
        float r_imp_ac = sqrtf(fmaxf(e_imp_mean, 0.0f));
        ac_ratio = clampf_h0(logf((r_imp_ac + 1e-5f) / (r_pre_ac + 1e-5f)), -2.0f, 4.0f);
    }

    /* Pre/impact/post/sustained residual acceleration & gyro summaries. */
    float pre_a_sum = 0.0f;
    float pre_g_sum = 0.0f;
    for (uint16_t k = 0; k < pre_count; ++k) {
        pre_a_sum += state->scratch.a_mag[k];
        pre_g_sum += vec3_norm(ring_at(state, k)->gyro);
    }
    float pre_a_mean = pre_a_sum / (float)pre_count;
    float pre_g_mean = pre_g_sum / (float)pre_count;
    float pre_a_var = 0.0f;
    for (uint16_t k = 0; k < pre_count; ++k) {
        float d = state->scratch.a_mag[k] - pre_a_mean;
        pre_a_var += d * d;
    }
    float pre_a_std = sqrtf(pre_a_var / (float)pre_count);

    float imp_a_sum = 0.0f;
    float imp_a_peak = 0.0f;
    uint16_t imp_win_cnt = (uint16_t)(imp_end - onset_idx + 1u);
    for (uint16_t k = onset_idx; k <= imp_end; ++k) {
        float am = state->scratch.a_mag[k];
        imp_a_sum += am;
        if (am > imp_a_peak) {
            imp_a_peak = am;
        }
    }
    float imp_a_mean = imp_a_sum / (float)imp_win_cnt;

    float post_a_sum = 0.0f;
    uint16_t post_win_cnt = (uint16_t)(post_end - post_start + 1u);
    for (uint16_t k = post_start; k <= post_end; ++k) {
        post_a_sum += state->scratch.a_mag[k];
    }
    float post_a_mean = post_a_sum / (float)post_win_cnt;

    float sust_a_sum = 0.0f;
    uint16_t sust_win_cnt = (uint16_t)(sust_end - sust_onset + 1u);
    for (uint16_t k = sust_onset; k <= sust_end; ++k) {
        sust_a_sum += state->scratch.a_mag[k];
    }
    float sust_mean_a = sust_a_sum / (float)sust_win_cnt;

    /* Uncommanded mechanical indicator (purely encoder/command, zero audio). */
    float uncommanded_ind;
    if (enc_valid != 0u) {
        bool quiet_cmd = (fabsf(cmd_v_pre) < 0.08f) && (fabsf(cmd_w_pre) < 0.25f)
                      && (cmd_step_v_s < 0.10f) && (cmd_step_w_s < 0.35f);
        bool strong_cmd = (cmd_step_v_s >= 0.15f) || (cmd_step_w_s >= 0.60f);
        uncommanded_ind = quiet_cmd ? 1.0f : (strong_cmd ? -1.2f : 0.15f);
    } else {
        uncommanded_ind = 0.25f;
    }

    bool is_floor_bump = (J_sust[2] > 0.0f)
                      && (fabsf(J_sust[2]) > 1.25f * fmaxf(j_sust_horiz, 1e-6f));
    float not_floor_bump = is_floor_bump ? -2.5f : 1.0f;

    float sust_feat[IMPACT_H04_SUST_DIM];
    sust_feat[0] = fminf(j_sust_mag / 0.10f, 4.0f);
    sust_feat[1] = fminf(sust_mean_a / 2.8f, 4.0f);
    sust_feat[2] = fminf(pulse_ms_sust / 45.0f, 3.0f);
    sust_feat[3] = uncommanded_ind;
    sust_feat[4] = not_floor_bump;
    sust_feat[5] = rho_sust;

    bool sust_mech_ok = false;
    if (!is_floor_bump && j_sust_mag >= 0.045f) {
        if (enc_valid != 0u) {
            sust_mech_ok = (sust_mean_a >= 1.6f) && (uncommanded_ind >= 0.5f);
        } else {
            sust_mech_ok = (sust_mean_a >= 2.0f) && (uncommanded_ind >= 0.20f);
        }
    }

    /* 5. Minimum line-of-action moment error across CAD nodes (needed for phys_feat[11]). */
    float min_moment_err = 1e9f;
    for (uint16_t i = 0; i < m_nodes; ++i) {
        float r_rel[3] = {
            nodes[i].x - IMPACT_H0_MBOT2_BODY.com_m[0],
            nodes[i].y - IMPACT_H0_MBOT2_BODY.com_m[1],
            nodes[i].z - IMPACT_H0_MBOT2_BODY.com_m[2]
        };
        float l_pred[3], l_diff[3];
        vec3_cross(r_rel, J, l_pred);
        l_diff[0] = l_pred[0] - L[0];
        l_diff[1] = l_pred[1] - L[1];
        l_diff[2] = l_pred[2] - L[2];
        float merr = vec3_norm(l_diff) / fmaxf(j_mag, 1e-6f);
        if (merr < min_moment_err) {
            min_moment_err = merr;
        }
    }

    /* 6. 13-D physics features + neutral missing-modality imputation. */
    float phys_feat[IMPACT_H0_PHYS_FEAT_DIM];
    phys_feat[0] = j_mag;
    phys_feat[1] = l_mag * 100.0f;
    phys_feat[2] = state->scratch.a_mag[peak_idx];
    phys_feat[3] = peak_jerk * 0.001f;
    phys_feat[4] = pulse_ms * 0.01f;
    phys_feat[5] = rho_k;
    phys_feat[6] = pre_speed;
    phys_feat[7] = cmd_step_v;
    phys_feat[8] = cmd_step_w;
    phys_feat[9] = J[2] / fmaxf(j_horiz, 0.01f);
    phys_feat[10] = (mic_valid != 0u) ? (ac_snr * 0.1f) : 0.0f;
    phys_feat[11] = min_moment_err * 100.0f;
    phys_feat[12] = is_top_like ? 1.0f : 0.0f;

    float xpn[IMPACT_H0_PHYS_FEAT_DIM];
    for (size_t j = 0; j < IMPACT_H0_PHYS_FEAT_DIM; ++j) {
        out->phys_features[j] = phys_feat[j];
        xpn[j] = (phys_feat[j] - w->base.p_mean[j]) / w->base.p_std[j];
    }
    xpn[5] *= r_enc;
    xpn[6] *= r_enc;
    xpn[7] *= r_enc;
    xpn[8] *= r_enc;
    xpn[10] *= r_mic;

    /* 7. 14-D temporal summary + bounded 14->10 residual MLP. */
    float imp_gyro_delta = 0.0f;
    if (imp_end > onset_idx) {
        const impact_h0_sample_t *sg0 = ring_at(state, onset_idx);
        const impact_h0_sample_t *sg1 = ring_at(state, imp_end);
        float dg[3] = {
            sg1->gyro[0] - sg0->gyro[0],
            sg1->gyro[1] - sg0->gyro[1],
            sg1->gyro[2] - sg0->gyro[2]
        };
        imp_gyro_delta = vec3_norm(dg);
    }
    float j_z_ratio = clampf_h0(J_sust[2] / fmaxf(j_sust_horiz, 0.015f), -3.0f, 3.0f);
    float sust_ratio = clampf_h0(j_sust_mag / fmaxf(j_mag, 0.015f), 0.0f, 6.0f);

    float t_sum[IMPACT_H04_TEMPORAL_DIM];
    t_sum[0] = pre_a_mean * 0.2f;
    t_sum[1] = pre_a_std * 0.5f;
    t_sum[2] = pre_g_mean * 0.5f;
    t_sum[3] = v_pre * r_enc;
    t_sum[4] = imp_a_mean * 0.1f;
    t_sum[5] = imp_a_peak * 0.05f;
    t_sum[6] = imp_gyro_delta * 0.5f;
    t_sum[7] = j_z_ratio;
    t_sum[8] = post_a_mean * 0.2f;
    t_sum[9] = clampf_h0(post_a_mean / fmaxf(imp_a_peak, 0.5f), 0.0f, 2.0f);
    t_sum[10] = (v_post - v_pre) * r_enc;
    t_sum[11] = sust_ratio * 0.25f;
    t_sum[12] = ac_ratio * r_mic;
    t_sum[13] = r_enc - 0.5f;

    float tn[IMPACT_H04_TEMPORAL_DIM];
    for (size_t j = 0; j < IMPACT_H04_TEMPORAL_DIM; ++j) {
        tn[j] = (t_sum[j] - w->t_mean[j]) / w->t_std[j];
    }

    float hid[IMPACT_H04_HIDDEN_DIM];
    for (size_t h = 0; h < IMPACT_H04_HIDDEN_DIM; ++h) {
        float acc = w->t_b1[h];
        for (size_t j = 0; j < IMPACT_H04_TEMPORAL_DIM; ++j) {
            acc += tn[j] * w->t_w1[j][h];
        }
        hid[h] = tanhf(acc);
    }

    float d_hyp[IMPACT_H0_NUM_HYPOTHESES];
    for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        float acc = w->t_b2_hyp[c];
        for (size_t h = 0; h < IMPACT_H04_HIDDEN_DIM; ++h) {
            acc += hid[h] * w->t_w2_hyp[h][c];
        }
        d_hyp[c] = 0.85f * tanhf(acc);
    }

    float d_surf[IMPACT_H0_SURFACE_FEAT_DIM];
    for (size_t s = 0; s < IMPACT_H0_SURFACE_FEAT_DIM; ++s) {
        float acc = w->t_b2_surf[s];
        for (size_t h = 0; h < IMPACT_H04_HIDDEN_DIM; ++h) {
            acc += hid[h] * w->t_w2_surf[h][s];
        }
        d_surf[s] = 0.35f * tanhf(acc);
    }

    /* 8. Modality-uncertainty-scaled temperature & dual-branch contact fusion. */
    float t_base = fmaxf(w->base.temperature, 0.15f);
    float avail = 0.55f * r_imu + 0.25f * r_enc + 0.15f * r_mic + 0.05f * r_map;
    float t_eff = fmaxf(0.15f, t_base * (1.0f + w->alpha_unc * fmaxf(0.0f, 1.0f - avail)));
    float inv_t_eff = 1.0f / t_eff;

    float hyp_logits[IMPACT_H0_NUM_HYPOTHESES];
    for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        float acc = w->base.b_hyp[c];
        for (size_t j = 0; j < IMPACT_H0_PHYS_FEAT_DIM; ++j) {
            acc += w->base.w_hyp[c][j] * xpn[j];
        }
        hyp_logits[c] = (acc + d_hyp[c]) * inv_t_eff;
        if (!isfinite(hyp_logits[c])) {
            zero_fail_closed(out);
            return false;
        }
    }
    softmax_vec(hyp_logits, out->hypothesis_probs, IMPACT_H0_NUM_HYPOTHESES);

    float p_imp_contact = out->hypothesis_probs[IMPACT_HYP_STATIONARY_OBSTACLE]
                        + out->hypothesis_probs[IMPACT_HYP_MOVING_EXTERNAL_OBJECT]
                        + out->hypothesis_probs[IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH];
    bool imp_triggered = (p_imp_contact >= w->contact_threshold) && (j_mag >= 0.022f);

    float sust_z = w->b_sust;
    for (size_t j = 0; j < IMPACT_H04_SUST_DIM; ++j) {
        sust_z += sust_feat[j] * w->w_sust[j];
    }
    float p_sust = sigmoidf_h0(sust_z);
    bool sust_triggered = (p_sust >= w->sust_threshold) && sust_mech_ok;
    bool is_contact = imp_triggered || sust_triggered;

    bool use_sust_branch = false;
    if (sust_triggered && ((!imp_triggered)
        || (pulse_ms_sust >= 42.0f && uncommanded_ind > 0.5f
            && p_sust >= fmaxf(0.55f, w->sust_threshold)))) {
        use_sust_branch = true;
        float bg = (1.0f - p_sust) / (float)(IMPACT_H0_NUM_HYPOTHESES - 1u);
        float alpha_blend = (!imp_triggered) ? fmaxf(0.65f, p_sust) : 0.72f;
        float sum_p = 0.0f;
        for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
            float tgt = (c == (size_t)IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH) ? p_sust : bg;
            out->hypothesis_probs[c] = (1.0f - alpha_blend) * out->hypothesis_probs[c]
                                     + alpha_blend * tgt;
            sum_p += out->hypothesis_probs[c];
        }
        if (sum_p > 1e-12f && isfinite(sum_p)) {
            float inv_s = 1.0f / sum_p;
            for (size_t c = 0; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
                out->hypothesis_probs[c] *= inv_s;
            }
        }
    }

    uint8_t top_hyp = 0u;
    float best_hp = out->hypothesis_probs[0];
    for (uint8_t c = 1u; c < IMPACT_H0_NUM_HYPOTHESES; ++c) {
        if (out->hypothesis_probs[c] > best_hp) {
            best_hp = out->hypothesis_probs[c];
            top_hyp = c;
        }
    }

    /* Commanded-braking / acceleration residual guard (mirrors impact_h0_variants.py):
     * Rejects small longitudinal motor-torque transients aligned with an abrupt cmd_v step. */
    if (is_contact && enc_valid != 0u) {
        const float *j_chk = use_sust_branch ? J_sust : J;
        float j_chk_mag = vec3_norm(j_chk);
        if (cmd_step_v_s >= 0.15f
            && (cmd_v_delta_s * j_chk[0] > 0.0f)
            && j_chk_mag < 0.70f * mass * cmd_step_v_s
            && fabsf(j_chk[1]) < 0.04f) {
            is_contact = false;
            top_hyp = (uint8_t)IMPACT_HYP_INTERNAL_DISTURBANCE;
        }
    }

    /* Non-holonomic Newtonian passivity guard on flat ground (mirrors impact_h0_variants.py):
     * A stationary obstacle cannot inject net linear kinetic energy via a lateral shove
     * exceeding rotational-swing + friction bounds, nor push the chassis faster along its
     * own travel direction. Prevents phantom walls from external lateral/rear pushes. */
    if (is_contact && top_hyp == (uint8_t)IMPACT_HYP_STATIONARY_OBSTACLE && enc_valid != 0u) {
        float up_x_sum = 0.0f;
        float up_y_sum = 0.0f;
        for (uint16_t k = 0; k < pre_count; ++k) {
            up_x_sum += ring_at(state, k)->up[0];
            up_y_sum += ring_at(state, k)->up[1];
        }
        float inv_pre = 1.0f / (float)pre_count;
        bool flat_ground = (hypotf(up_x_sum * inv_pre, up_y_sum * inv_pre) < 0.20f);
        if (flat_ground) {
            const float *j_chk = use_sust_branch ? J_sust : J;
            float dke_lin = j_chk[0] * v_pre
                          + 0.5f * vec3_dot(j_chk, j_chk) / fmaxf(mass, 1e-6f);
            float jy_passive_cap = 0.12f * fabsf(w_pre) + 0.65f * fabsf(j_chk[0]) + 0.045f;
            bool lat_viol = (fabsf(j_chk[1]) > jy_passive_cap) && (dke_lin > 0.012f);
            bool along_viol = (((v_pre >= 0.06f && j_chk[0] > 0.065f)
                             || (v_pre <= -0.06f && j_chk[0] < -0.065f))
                            && (dke_lin > 0.012f));
            if (lat_viol || along_viol) {
                top_hyp = (use_sust_branch || pulse_ms_sust >= 35.0f)
                    ? (uint8_t)IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH
                    : (uint8_t)IMPACT_HYP_MOVING_EXTERNAL_OBJECT;
            }
        }
    }

    float contact_prob = out->hypothesis_probs[IMPACT_HYP_STATIONARY_OBSTACLE]
                       + out->hypothesis_probs[IMPACT_HYP_MOVING_EXTERNAL_OBJECT]
                       + out->hypothesis_probs[IMPACT_HYP_SUSTAINED_EXTERNAL_PUSH];

    impact_h0_slam_action_t slam_act = IMPACT_SLAM_NONE;
    if (is_contact && top_hyp != IMPACT_HYP_INTERNAL_DISTURBANCE
        && top_hyp != IMPACT_HYP_GROUND_DISTURBANCE) {
        if (top_hyp == IMPACT_HYP_STATIONARY_OBSTACLE) {
            slam_act = IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY;
        } else {
            slam_act = IMPACT_SLAM_INFLATE_UNCERTAINTY;
        }
    }

    /* 9. Modality-gated + temporal-residual-modulated exterior CAD surface fusion. */
    float gates[IMPACT_H0_SURFACE_FEAT_DIM] = {
        r_imu * w->w_rel[0],
        r_imu * w->w_rel[0],
        r_imu * w->w_rel[0],
        r_enc * w->w_rel[1],
        r_enc * w->w_rel[1],
        r_mic * w->w_rel[2],
        r_map * w->w_rel[3]
    };
    float w_surf_eff[IMPACT_H0_SURFACE_FEAT_DIM];
    for (size_t f = 0; f < IMPACT_H0_SURFACE_FEAT_DIM; ++f) {
        float wb = w->base.w_surface[f] * gates[f];
        float active = (wb > 1e-9f) ? 1.0f : 0.0f;
        w_surf_eff[f] = clampf_h0(wb + d_surf[f] * active, 0.0f, 6.0f);
    }
    if (w_surf_eff[0] < 0.85f * r_imu) {
        w_surf_eff[0] = 0.85f * r_imu;
    }

    const float *J_act = use_sust_branch ? J_sust : J;
    const float *L_act = use_sust_branch ? L_sust : L;
    const float j_act_mag = use_sust_branch ? j_sust_mag : j_mag;
    const float mom_sigma = use_sust_branch ? 0.014f : 0.012f;

    float j_hat[3] = {0.0f, 0.0f, 0.0f};
    if (j_act_mag > 1e-9f) {
        j_hat[0] = J_act[0] / j_act_mag;
        j_hat[1] = J_act[1] / j_act_mag;
        j_hat[2] = J_act[2] / j_act_mag;
    }
    float v_scale = fmaxf(0.08f, fabsf(v_pre) + IMPACT_H0_MBOT2_BODY.body_radius_m * fabsf(w_pre));

    for (uint16_t i = 0; i < m_nodes; ++i) {
        float pt[3] = {nodes[i].x, nodes[i].y, nodes[i].z};
        float nrm[3] = {nodes[i].nx, nodes[i].ny, nodes[i].nz};
        float r_rel[3] = {
            pt[0] - IMPACT_H0_MBOT2_BODY.com_m[0],
            pt[1] - IMPACT_H0_MBOT2_BODY.com_m[1],
            pt[2] - IMPACT_H0_MBOT2_BODY.com_m[2]
        };
        float l_pred[3], l_diff[3];
        vec3_cross(r_rel, J_act, l_pred);
        l_diff[0] = l_pred[0] - L_act[0];
        l_diff[1] = l_pred[1] - L_act[1];
        l_diff[2] = l_pred[2] - L_act[2];
        float moment_err_m = vec3_norm(l_diff) / fmaxf(j_act_mag, 1e-6f);
        float compression = -vec3_dot(nrm, j_hat);

        float v_app = 0.0f;
        float v_opp = 0.0f;
        if (!use_sust_branch) {
            float w_cross_p[3], v_point[3];
            vec3_cross(w_pre_vec, pt, w_cross_p);
            v_point[0] = v_pre_vec[0] + w_cross_p[0];
            v_point[1] = v_pre_vec[1] + w_cross_p[1];
            v_point[2] = v_pre_vec[2] + w_cross_p[2];
            v_app = w_self * tanhf(vec3_dot(v_point, nrm) / v_scale) * r_enc;
            v_opp = w_self * tanhf(-vec3_dot(v_point, j_hat) / v_scale) * r_enc;
        }

        float ac_surf_term = 0.0f;
        if (mic_valid != 0u) {
            float dm[3] = {
                pt[0] - IMPACT_H0_MBOT2_BODY.mic_xyz_m[0],
                pt[1] - IMPACT_H0_MBOT2_BODY.mic_xyz_m[1],
                pt[2] - IMPACT_H0_MBOT2_BODY.mic_xyz_m[2]
            };
            float d_mic = vec3_norm(dm);
            float expected_h2l = 1.6f * expf(-14.0f * d_mic);
            float lr = logf((ac_h2l + 0.08f) / (expected_h2l + 0.08f)) / 1.8f;
            ac_surf_term = -0.5f * lr * lr;
        }

        float slam_surf_term = 0.0f;
        if (r_map > 0.5f) {
            float min_d = 0.15f;
            for (size_t oi = 0; oi < num_slam_obstacles; ++oi) {
                float dxy = hypotf(pt[0] - slam_obstacles_body[oi][0],
                                   pt[1] - slam_obstacles_body[oi][1]);
                if (dxy < min_d) {
                    min_d = dxy;
                }
            }
            float ratio = min_d / 0.030f;
            slam_surf_term = -w_self * 0.5f * ratio * ratio;
        }

        float comp_pen = fmaxf(0.0f, 0.15f - compression) / 0.16f;
        float mom_r = moment_err_m / mom_sigma;
        float sf[IMPACT_H0_SURFACE_FEAT_DIM];
        sf[0] = -0.5f * mom_r * mom_r;
        sf[1] = -0.5f * comp_pen * comp_pen;
        sf[2] = compression;
        sf[3] = v_app;
        sf[4] = v_opp;
        sf[5] = ac_surf_term;
        sf[6] = slam_surf_term;

        float logit = 0.0f;
        for (size_t f = 0; f < IMPACT_H0_SURFACE_FEAT_DIM; ++f) {
            logit += sf[f] * w_surf_eff[f];
        }
        state->scratch.surface_logits[i] = logit;
    }

    softmax_vec(state->scratch.surface_logits, out->surface_probs, (size_t)m_nodes);
    out->num_surface_probs = m_nodes;

    uint16_t best_node = 0u;
    float best_p = out->surface_probs[0];
    float entropy = 0.0f;
    float sector_sum = 0.0f;
    for (uint16_t i = 0; i < m_nodes; ++i) {
        float p = out->surface_probs[i];
        if (p > best_p) {
            best_p = p;
            best_node = i;
        }
        entropy -= p * logf(fmaxf(p, 1e-15f));
        if (nodes[i].sector_id < IMPACT_H0_NUM_EXTERIOR_SECTORS) {
            out->sector_probs[nodes[i].sector_id] += p;
            sector_sum += p;
        }
    }
    if (sector_sum > 1e-9f) {
        for (size_t s = 0; s < IMPACT_H0_NUM_EXTERIOR_SECTORS; ++s) {
            out->sector_probs[s] /= sector_sum;
        }
    }
    float max_ent = logf((float)((m_nodes > 2u) ? m_nodes : 2u));
    float loc_conf = clampf_h0(1.0f - entropy / max_ent, 0.0f, 1.0f);

    float map_r[3] = {
        nodes[best_node].x - IMPACT_H0_MBOT2_BODY.com_m[0],
        nodes[best_node].y - IMPACT_H0_MBOT2_BODY.com_m[1],
        nodes[best_node].z - IMPACT_H0_MBOT2_BODY.com_m[2]
    };
    float map_lp[3], map_ld[3];
    vec3_cross(map_r, J_act, map_lp);
    map_ld[0] = map_lp[0] - L_act[0];
    map_ld[1] = map_lp[1] - L_act[1];
    map_ld[2] = map_lp[2] - L_act[2];
    float line_miss_m = vec3_norm(map_ld) / fmaxf(j_act_mag, 1e-6f);

    out->impulse_6d[0] = J_act[0];
    out->impulse_6d[1] = J_act[1];
    out->impulse_6d[2] = J_act[2];
    out->impulse_6d[3] = L_act[0];
    out->impulse_6d[4] = L_act[1];
    out->impulse_6d[5] = L_act[2];
    out->surface_entropy_nats = entropy;
    out->line_miss_m = line_miss_m;
    out->energy_ratio_rho = use_sust_branch ? rho_sust : rho_k;
    out->contact_probability = contact_prob;
    out->top_hypothesis = top_hyp;
    out->slam_action = (uint8_t)slam_act;
    out->is_contact = is_contact;

    if (is_contact) {
        out->contact_point_m[0] = nodes[best_node].x;
        out->contact_point_m[1] = nodes[best_node].y;
        out->contact_point_m[2] = nodes[best_node].z;
        out->contact_normal[0] = nodes[best_node].nx;
        out->contact_normal[1] = nodes[best_node].ny;
        out->contact_normal[2] = nodes[best_node].nz;
        out->localization_confidence = loc_conf;
        uint8_t best_sec = 0u;
        float best_sp = out->sector_probs[0];
        for (uint8_t s = 1u; s < IMPACT_H0_NUM_EXTERIOR_SECTORS; ++s) {
            if (out->sector_probs[s] > best_sp) {
                best_sp = out->sector_probs[s];
                best_sec = s;
            }
        }
        out->impact_sector = best_sec;
        populate_virtual_bumper_fields(out, &nodes[best_node], J_act);
    } else {
        out->contact_point_m[0] = 0.0f;
        out->contact_point_m[1] = 0.0f;
        out->contact_point_m[2] = 0.0f;
        out->contact_normal[0] = 0.0f;
        out->contact_normal[1] = 0.0f;
        out->contact_normal[2] = 0.0f;
        out->localization_confidence = 0.0f;
        out->impact_sector = (uint8_t)IMPACT_SECTOR_NONE;
        populate_virtual_bumper_fields(out, NULL, J_act);
    }

    for (size_t i = 0; i < 6u; ++i) {
        if (!isfinite(out->impulse_6d[i]) || !isfinite(out->hypothesis_probs[i])) {
            zero_fail_closed(out);
            return false;
        }
    }
    if (!isfinite(out->surface_entropy_nats) || !isfinite(out->localization_confidence)
        || !isfinite(out->contact_normal_xy[0]) || !isfinite(out->contact_normal_xy[1])) {
        zero_fail_closed(out);
        return false;
    }

    out->valid = true;
    return true;
}

bool impact_h04_estimate(
    impact_h0_state_t *state,
    const impact_h04_model_t *model,
    const float (*slam_obstacles_body)[2],
    size_t num_slam_obstacles,
    impact_h0_result_t *out
) {
    return impact_h04_estimate_ex(state, model, NULL, slam_obstacles_body, num_slam_obstacles, out);
}
