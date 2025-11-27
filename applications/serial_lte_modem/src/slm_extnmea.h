/*******************************************************************************
*
* Link 9151 firmware
* Copyright: Furrow 2025
* Created: Anthony Kahl
*
*******************************************************************************/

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

#endif /* SLM_EXTNMEA_ */
