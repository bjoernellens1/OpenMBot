/* SPDX-License-Identifier: MIT */

#pragma once

#include <stdbool.h>
#include <stdint.h>

// Takes ownership of an authenticated, nonblocking socket (session key from the Link TCP handshake)
// and replaces any earlier speech-stream session. Returns false and closes fd on failure.
bool openmbot_audio_stream_open(int fd, const uint8_t session_key[32]);
// Socket to watch for reads, or -1 when there is no session or the PCM ring has no room (flow control:
// the host blocks in TCP until the player drains the ring).
int openmbot_audio_stream_fd(void);
// Called every loop pass of the Link TCP task: reads when `readable`, completes END, enforces timeouts.
void openmbot_audio_stream_service(bool readable);
// Speech-stream TCP port (0 = off); call before starting Link TCP.
void openmbot_audio_stream_set_port(uint16_t port);
