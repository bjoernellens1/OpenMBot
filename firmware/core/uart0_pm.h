// UART0 (CH340 USB Link / REPL) light-sleep protection. See uart0_pm_logic.h and docs/POWER.md.
#pragma once

// Enable the UART0 wake source and take the boot hold. Call once, after the UART0 console is set up.
void openmbot_uart0_pm_init(void);
// Around every UART0 TX write: takes the no-light-sleep lock now and keeps it until the FIFO has drained.
void openmbot_uart0_pm_tx(void);
// Re-evaluate the hold (boot window, RX window, TX drain, maintenance); cheap, called from the Link task
// every pass and when maintenance starts.
void openmbot_uart0_pm_service(void);
