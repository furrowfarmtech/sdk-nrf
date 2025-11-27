/*******************************************************************************
*
* Link 9151 firmware
* Copyright: Furrow 2025
* Created: Anthony Kahl
*
*******************************************************************************/

#include "slm_extnmea.h"
#include "slm_at_host.h"
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/printk.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/pm/device.h>

LOG_MODULE_REGISTER(slm_extnmea, LOG_LEVEL_INF);

#define kMaxNmeaLineSize CONFIG_SLM_EXT_NMEA_LINE_MAX
#define kNmeaQueueSize	 8
#define kUartTimeout	 20000

K_MSGQ_DEFINE(nmea_q, kMaxNmeaLineSize, kNmeaQueueSize, 4);

static const struct device *gps_uart = DEVICE_DT_GET(DT_ALIAS(extnmea));

static void nmea_tx_thread(void)
{
	char line[kMaxNmeaLineSize];
	while (1) {
		if (k_msgq_get(&nmea_q, line, K_FOREVER) == 0) {
			rsp_send_indicate("#XEXTNMEA: \"%s\"\r\n", line);
		}
	}
}
K_THREAD_DEFINE(nmea_tx_tid, 1024, nmea_tx_thread, NULL, NULL, NULL, 5, 0, 0);

static struct uart_callback_data {
	struct k_mutex lock;
	bool running;
	uint32_t baud;
	uint8_t line[CONFIG_SLM_EXT_NMEA_LINE_MAX];
	size_t line_len;
} ctx;

static uint8_t rx_buf_a[CONFIG_SLM_EXT_NMEA_RX_BUF_SZ];
static uint8_t rx_buf_b[CONFIG_SLM_EXT_NMEA_RX_BUF_SZ];
static uint8_t *next_buf;

#if defined(CONFIG_SLM_EXT_NMEA_CHECKSUM)
static bool nmea_checksum_ok(const uint8_t *s, size_t len)
{
	/* Expects a line like: $....*HH[\r]\n ; len includes terminator(s) */
	const uint8_t *star = NULL;
	for (size_t i = 0; i < len; i++) {
		if (s[i] == '*') {
			star = &s[i];
			break;
		}
	}
	if (!star || (star + 2 >= s + len)) {
		return false;
	}
	/* XOR of chars between '$' (excluded) and '*' (excluded) */
	uint8_t sum = 0;
	bool seen_dollar = false;
	for (const uint8_t *p = s; p < star; p++) {
		if (!seen_dollar) {
			if (*p == '$') {
				seen_dollar = true;
			}
			continue;
		}
		sum ^= *p;
	}
	char hh[3] = {(char)star[1], (char)star[2], 0};
	unsigned int want = 0;
	(void)sscanf(hh, "%02x", &want);
	return (sum == (uint8_t)want);
}
#endif

static void flush_line_if_complete(void)
{
	if (ctx.line_len == 0) {
		return;
	}

#if defined(CONFIG_SLM_EXT_NMEA_CHECKSUM)
	if (!nmea_checksum_ok(ctx.line, ctx.line_len)) {
		LOG_DBG("drop bad checksum line");
		ctx.line_len = 0;
		return;
	}
#endif

	size_t safe_len = MIN(ctx.line_len, (size_t)kMaxNmeaLineSize - 1);
	ctx.line[safe_len] = '\0';
	int rc = k_msgq_put(&nmea_q, ctx.line, K_NO_WAIT);
	if (rc) {
		LOG_WRN("NMEA queue full, dropping line");
	}
	ctx.line_len = 0;
}

static K_SEM_DEFINE(rx_disabled_sem, 0, 1);

static void gps_uart_cb(const struct device *dev, struct uart_event *evt, void *user_data)
{
	switch (evt->type) {
	case UART_RX_RDY: {
		const uint8_t *d = &evt->data.rx.buf[evt->data.rx.offset];
		size_t n = evt->data.rx.len;
		for (size_t i = 0; i < n; i++) {
			uint8_t c = d[i];
			if (c == '\r' || c == '\n') {
				flush_line_if_complete(); // push whatever we’ve got
				continue;
			}
			if (ctx.line_len < CONFIG_SLM_EXT_NMEA_LINE_MAX - 1) {
				ctx.line[ctx.line_len++] = c; // raw passthrough: don’t filter
			} else {
				flush_line_if_complete();
			}
		}
		break;
	}
	case UART_RX_BUF_REQUEST:
		uart_rx_buf_rsp(gps_uart, next_buf,
				(next_buf == rx_buf_a) ? sizeof(rx_buf_a) : sizeof(rx_buf_b));
		next_buf = (next_buf == rx_buf_a) ? rx_buf_b : rx_buf_a;
		break;

	case UART_RX_BUF_RELEASED:
		/* Optional: LOG_DBG("buf released %p", evt->data.rx_buf.buf); */
		break;

	case UART_RX_DISABLED:
		if (ctx.line_len) {
			flush_line_if_complete();
		}
		if (ctx.running) {
			next_buf = rx_buf_b;
			(void)uart_rx_enable(gps_uart, rx_buf_a, sizeof(rx_buf_a), kUartTimeout);
		} else {
			k_sem_give(&rx_disabled_sem);
		}
		break;

	case UART_RX_STOPPED:
		LOG_WRN("UART_RX_STOPPED reason=%d", evt->data.rx_stop.reason);
		break;

	case UART_TX_DONE:
	case UART_TX_ABORTED:
	default:
		break;
	}
}

static const struct gpio_dt_spec sGpsPwrPin = GPIO_DT_SPEC_GET(DT_NODELABEL(gpspwr), gpios);

int slm_extnmea_init(void)
{
	if (!device_is_ready(gps_uart)) {
		LOG_ERR("extnmea UART not ready");
		return -ENODEV;
	}

    if (device_is_ready(sGpsPwrPin.port)) {
        gpio_pin_configure_dt(&sGpsPwrPin, GPIO_OUTPUT_INACTIVE);
    }

	k_mutex_init(&ctx.lock);
	ctx.running = false;
	ctx.line_len = 0;
	ctx.baud = 0;
	uart_callback_set(gps_uart, gps_uart_cb, NULL);
	(void)uart_rx_disable(gps_uart);
	(void)pm_device_action_run(gps_uart, PM_DEVICE_ACTION_SUSPEND);
	return 0;
}

bool slm_extnmea_is_running(void)
{
	return ctx.running;
}

uint32_t slm_extnmea_current_baud(void)
{
	return ctx.baud;
}

int slm_extnmea_start(void)
{
	k_mutex_lock(&ctx.lock, K_FOREVER);
	(void)pm_device_action_run(gps_uart, PM_DEVICE_ACTION_RESUME);
	next_buf = rx_buf_b;
	int err = uart_rx_enable(gps_uart, rx_buf_a, sizeof(rx_buf_a), kUartTimeout);
	if (err) {
		LOG_ERR("uart_rx_enable: %d", err);
		k_mutex_unlock(&ctx.lock);
		return err;
	}
	gpio_pin_set_dt(&sGpsPwrPin, 1);
	ctx.running = true;
	k_mutex_unlock(&ctx.lock);
	return 0;
}

int slm_extnmea_stop(void)
{
	k_mutex_lock(&ctx.lock, K_FOREVER);
	if (!ctx.running) {
		k_mutex_unlock(&ctx.lock);
		return 0;
	}
	ctx.running = false; /* set before disable to gate re-enable */
	ctx.line_len = 0;
	(void)uart_rx_disable(gps_uart);
	k_sem_take(&rx_disabled_sem, K_MSEC(100));
	(void)pm_device_action_run(gps_uart, PM_DEVICE_ACTION_SUSPEND);
	gpio_pin_set_dt(&sGpsPwrPin, 0);
	k_mutex_unlock(&ctx.lock);
	return 0;
}
