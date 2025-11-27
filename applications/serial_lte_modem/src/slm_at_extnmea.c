/*******************************************************************************
*
* Link 9151 firmware
* Copyright: Furrow 2025
* Created: Anthony Kahl
*
*******************************************************************************/

#include "slm_at_extnmea.h"
#include "slm_extnmea.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <modem/at_parser.h>
#include "slm_at_host.h"

LOG_MODULE_REGISTER(slm_at_extnmea, LOG_LEVEL_INF);

/* Call this from your SLM init alongside other AT modules */
int slm_at_extnmea_init(void)
{
#if defined(CONFIG_SLM_EXT_NMEA)
	return slm_extnmea_init();
#else
	return 0;
#endif
}

int slm_at_extnmea_uninit(void)
{
	return 0;
}

SLM_AT_CMD_CUSTOM(xextnmea, "AT#XEXTNMEA", slm_at_extnmea_handle);
static int slm_at_extnmea_handle(enum at_parser_cmd_type cmd_type, struct at_parser *parser,
				 uint32_t cmd_len)
{

	int err = -EINVAL;

	switch (cmd_type) {
	case AT_PARSER_CMD_TYPE_SET:
		int onoff = -1; // use int (what at_parser_num_get expects)
		//int baud = 0;	// use int (fits 115200)
		// Param 1: <0|1> (required)
		err = at_parser_num_get(parser, 1, &onoff);
		if (err) {
			// urc_send("ERROR\r\n");
			return err;
		}
		// Param 2: <baud> (optional)
		// if (at_parser_num_get(parser, 2, &baud) != 0) {
		// 	baud = 0; // keep current UART cfg if not provided
		// }
		if (onoff == 1) {
			slm_extnmea_start();
		} else if (onoff == 0) {
			slm_extnmea_stop();
		} else {
			return -EINVAL;
		}
		if (err) {
			// helpful one-liner to see why:
			rsp_send("#XEXTNMEA ERR:%d\r\n", err);
			return err;
		}
		break;

	case AT_PARSER_CMD_TYPE_READ:
		rsp_send("\r\n#XEXTNMEA: %d,%u\r\n", slm_extnmea_is_running() ? 1 : 0, (unsigned)slm_extnmea_current_baud());
		err = 0;
		break;

	case AT_PARSER_CMD_TYPE_TEST:
		rsp_send("\r\n#XEXTNMEA: (0,1)\r\n");
		err = 0;
		break;

	default:
		break;
	}
	return err;
}
