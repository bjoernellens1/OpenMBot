// Firmware glue of the opt-in SLAM test release (OPENMBOT_SLAM=1): the worker task and the estimator-tick hooks.
#pragma once

void openmbot_slam_start(void);                                     // boot: feed + worker, SLAM disabled
// The estimator tick feeds slam_feed_pose() / slam_feed_sonar() (slam_feed.h) directly; they are wait-free.
