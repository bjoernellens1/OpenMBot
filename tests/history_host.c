/* SPDX-License-Identifier: MIT */
// Host harness for firmware/core/history_codec.h (compiled by tests/test_history.py and
// scripts/history_bench.py). Rows are 24 int32: present mask then enc2 imu6 sonar batt pose10 cmd2 state.
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "history_codec.h"

enum { ROW = 24, MAX_OUT_BLOCKS = 65536 };

static hist_writer_t writer;
static uint8_t *out;
static uint32_t blocks;
static uint32_t capacity;

static void emit(void *context, const uint8_t *block, uint32_t seq) {
    (void)context;
    (void)seq;
    if (blocks < capacity) {
        memcpy(out + (size_t)blocks * HIST_BLOCK_BYTES, block, HIST_BLOCK_BYTES);
    }
    ++blocks;
}

void ht_reset(uint32_t first_seq, uint32_t max_blocks) {
    free(out);
    capacity = max_blocks < MAX_OUT_BLOCKS ? max_blocks : MAX_OUT_BLOCKS;
    out = malloc((size_t)capacity * HIST_BLOCK_BYTES);
    blocks = 0;
    hist_writer_init(&writer, emit, NULL);
    writer.next_seq = first_seq;
}

static void push(uint64_t slot, uint64_t tick_us, const int32_t *row) {
    hist_input_t in;
    memset(&in, 0, sizeof(in));
    in.present = (uint8_t)row[0];
    memcpy(in.v.enc, row + 1, sizeof(in.v.enc));
    memcpy(in.v.imu, row + 3, sizeof(in.v.imu));
    in.v.sonar = row[9];
    in.v.batt = row[10];
    memcpy(in.v.pose, row + 11, sizeof(in.v.pose));
    memcpy(in.v.cmd, row + 21, sizeof(in.v.cmd));
    in.v.state = (uint32_t)row[23];
    hist_writer_push(&writer, slot, tick_us, &in);
}

// Returns the elapsed nanoseconds spent encoding (excluding the row copy loop overhead of Python).
int64_t ht_run(const int64_t *slots, const int32_t *rows, size_t n, uint64_t base_us) {
    struct timespec a, b;
    clock_gettime(CLOCK_MONOTONIC, &a);
    for (size_t i = 0; i < n; ++i) {
        push((uint64_t)slots[i], base_us + (uint64_t)slots[i] * HIST_TICK_US, rows + i * ROW);
    }
    clock_gettime(CLOCK_MONOTONIC, &b);
    return (int64_t)(b.tv_sec - a.tv_sec) * 1000000000LL + (b.tv_nsec - a.tv_nsec);
}

void ht_flush(void) {
    hist_writer_seal(&writer, HIST_FLAG_FLUSHED);
}

void ht_request_flush(void) {
    writer.flush = 1;
}

uint32_t ht_blocks(void) {
    return blocks;
}

const uint8_t *ht_data(void) {
    return out;
}
