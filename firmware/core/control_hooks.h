/* SPDX-License-Identifier: MIT */
#pragma once

#include <stdbool.h>

/* Two weak hooks of the motion controller (motion.c) that other branches override with a strong
 * definition; the defaults here disable the feature, they never fabricate data.
 *
 * openmbot_control_attitude: 6D fused attitude (roll right-side-down, pitch nose-up, rad) from the
 *   attitude estimator (fix/attitude-filter, attitude_logic.*). false = unknown: slope feedforward and tip
 *   protection are skipped.
 * openmbot_control_stuck: the stuck / slip detector's flag (feat/stuck-detect). true fades the feedback
 *   loops out; the profile and the feedforward stay on. */
bool openmbot_control_attitude(float *roll_rad, float *pitch_rad);
bool openmbot_control_stuck(void);
