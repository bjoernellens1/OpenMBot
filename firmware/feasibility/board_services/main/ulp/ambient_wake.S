/* SPDX-License-Identifier: MIT */
#include "soc/rtc_cntl_reg.h"
#include "soc/soc_ulp.h"

    .bss
    .global heartbeat
heartbeat:
    .long 0
    .global last_adc
last_adc:
    .long 0
    .global threshold
threshold:
    .long 0
    .global wake_armed
wake_armed:
    .long 0
    .global above_count
above_count:
    .long 0
    .global wake_count
wake_count:
    .long 0

    .text
    .global entry
entry:
    move r3, heartbeat
    ld r0, r3, 0
    add r0, r0, 1
    st r0, r3, 0

    // GPIO33 is the light sensor on ADC1 channel 5. The FSM mux is channel + 1.
    adc r0, 0, 6
    move r3, last_adc
    st r0, r3, 0
    move r3, wake_armed
    ld r1, r3, 0
    and r1, r1, 1
    jump clear_run, eq

    move r3, threshold
    ld r1, r3, 0
    sub r2, r0, r1
    jump clear_run, ov

    move r3, above_count
    ld r0, r3, 0
    jumpr ready, 3, ge
    add r0, r0, 1
    st r0, r3, 0
    jumpr done, 3, lt
ready:
    READ_RTC_FIELD(RTC_CNTL_LOW_POWER_ST_REG, RTC_CNTL_RDY_FOR_WAKEUP)
    and r0, r0, 1
    jump done, eq
    move r3, wake_count
    ld r0, r3, 0
    add r0, r0, 1
    st r0, r3, 0
    move r3, wake_armed
    move r0, 0
    st r0, r3, 0
    wake
    halt

clear_run:
    move r3, above_count
    move r0, 0
    st r0, r3, 0
done:
    halt
