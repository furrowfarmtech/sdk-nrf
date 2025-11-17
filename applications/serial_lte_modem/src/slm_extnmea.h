/*
 * Copyright (c) 2019 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#ifndef SLM_EXTNMEA_
#define SLM_EXTNMEA_

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

int  slm_extnmea_init(void);
int  slm_extnmea_start(void);
int  slm_extnmea_stop(void);
bool slm_extnmea_is_running(void);
uint32_t slm_extnmea_current_baud(void);

/* URC send shim — wire this to your app’s unsolicited-out function */
void urc_send(const char *fmt, ...);

#endif /* SLM_EXTNMEA_ */
