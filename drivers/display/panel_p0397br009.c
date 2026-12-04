/*
 * Copyright (c) 2026 Evlers
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polcd P0397BR009-V5-CTP RGB panel control driver (ST7701S controller).
 *
 * This device owns only the panel's 9-bit, bit-banged 3-wire control
 * interface and initializes the panel at POST_KERNEL.  It is independent of
 * the RGB display controller and does not require a display phandle.
 */

#define DT_DRV_COMPAT polcd_p0397br009

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(panel_p0397br009, CONFIG_DISPLAY_LOG_LEVEL);

struct p0397br009_cmd {
	uint8_t cmd;
	uint8_t len;
	uint8_t data[16];
	uint16_t delay_ms;
};

struct p0397br009_config {
	struct gpio_dt_spec cs;
	struct gpio_dt_spec sck;
	struct gpio_dt_spec sda;
	struct gpio_dt_spec reset;
};

static void p0397br009_sclk(const struct p0397br009_config *cfg, int level)
{
	(void)gpio_pin_set_dt(&cfg->sck, level);
}

static void p0397br009_sda(const struct p0397br009_config *cfg, int level)
{
	(void)gpio_pin_set_dt(&cfg->sda, level);
}

static void p0397br009_write_byte(const struct p0397br009_config *cfg,
			       bool is_data, uint8_t value)
{
	/* cs-gpios is GPIO_ACTIVE_LOW: logical 1 asserts CS. */
	(void)gpio_pin_set_dt(&cfg->cs, 1);
	p0397br009_sda(cfg, is_data ? 1 : 0);
	p0397br009_sclk(cfg, 0);
	p0397br009_sclk(cfg, 1);

	for (int bit = 7; bit >= 0; bit--) {
		p0397br009_sda(cfg, (value >> bit) & 1U);
		p0397br009_sclk(cfg, 0);
		p0397br009_sclk(cfg, 1);
	}
	(void)gpio_pin_set_dt(&cfg->cs, 0);
	k_busy_wait(1);
}

static void p0397br009_command(const struct p0397br009_config *cfg, uint8_t cmd)
{
	p0397br009_write_byte(cfg, false, cmd);
}

static void p0397br009_data(const struct p0397br009_config *cfg, uint8_t data)
{
	p0397br009_write_byte(cfg, true, data);
}

static const struct p0397br009_cmd p0397br009_init_sequence[] = {
	{ 0x11, 0, {  }, 20 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x13 }, 0 },
	{ 0xef, 1, { 0x08 }, 0 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x10 }, 0 },
	{ 0xc0, 2, { 0x63, 0x00 }, 0 },
	{ 0xc1, 2, { 0x09, 0x02 }, 0 },
	{ 0xc2, 2, { 0x21, 0x02 }, 0 },
	{ 0xcc, 1, { 0x18 }, 0 },
	{ 0xb0, 16, { 0x40, 0x0e, 0x51, 0x0f, 0x11, 0x07, 0x00, 0x09, 0x06, 0x1e, 0x04, 0x12, 0x11, 0x64, 0x29, 0xdf }, 0 },
	{ 0xb1, 16, { 0x40, 0x07, 0x4c, 0x0a, 0x0e, 0x04, 0x00, 0x08, 0x09, 0x1d, 0x01, 0x0e, 0x0c, 0x6a, 0x34, 0xdf }, 0 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x11 }, 0 },
	{ 0xb0, 1, { 0x30 }, 0 },
	{ 0xb1, 1, { 0x40 }, 0 },
	{ 0xb2, 1, { 0x80 }, 0 },
	{ 0xb3, 1, { 0x80 }, 0 },
	{ 0xb5, 1, { 0x4f }, 0 },
	{ 0xb7, 1, { 0x85 }, 0 },
	{ 0xb8, 1, { 0x23 }, 0 },
	{ 0xb9, 2, { 0x22, 0x13 }, 0 },
	{ 0xbb, 1, { 0x03 }, 0 },
	{ 0xbc, 1, { 0x10 }, 0 },
	{ 0xc0, 1, { 0x89 }, 0 },
	{ 0xc1, 1, { 0x78 }, 0 },
	{ 0xc2, 1, { 0x78 }, 0 },
	{ 0xd0, 1, { 0x88 }, 0 },
	{ 0xe0, 3, { 0x00, 0x00, 0x02 }, 0 },
	{ 0xe1, 11, { 0x04, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x10, 0x10 }, 0 },
	{ 0xe2, 13, { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, 0 },
	{ 0xe3, 4, { 0x00, 0x00, 0x33, 0x00 }, 0 },
	{ 0xe4, 2, { 0x22, 0x00 }, 0 },
	{ 0xe5, 16, { 0x03, 0x34, 0xaf, 0xb3, 0x05, 0x34, 0xaf, 0xb3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, 0 },
	{ 0xe6, 4, { 0x00, 0x00, 0x33, 0x00 }, 0 },
	{ 0xe7, 2, { 0x22, 0x00 }, 0 },
	{ 0xe8, 16, { 0x04, 0x34, 0xaf, 0xb3, 0x06, 0x34, 0xaf, 0xb3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, 0 },
	{ 0xeb, 7, { 0x02, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00 }, 0 },
	{ 0xec, 2, { 0x00, 0x00 }, 0 },
	{ 0xed, 16, { 0xfa, 0x45, 0x0b, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xb0, 0x54, 0xaf }, 0 },
	{ 0xef, 6, { 0x08, 0x08, 0x08, 0x45, 0x3f, 0x54 }, 0 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x13 }, 0 },
	{ 0xe6, 2, { 0x16, 0x7c }, 0 },
	{ 0xe8, 2, { 0x00, 0x0e }, 0 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x00 }, 0 },
	{ 0x11, 0, {  }, 120 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x13 }, 0 },
	{ 0xe8, 2, { 0x00, 0x0c }, 10 },
	{ 0xe8, 2, { 0x00, 0x00 }, 0 },
	{ 0xff, 5, { 0x77, 0x01, 0x00, 0x00, 0x00 }, 0 },
	{ 0x35, 1, { 0x00 }, 0 },
	{ 0x29, 0, {  }, 0 },
};

static int p0397br009_init(const struct device *dev)
{
	const struct p0397br009_config *cfg = dev->config;
	int ret;

	if (!gpio_is_ready_dt(&cfg->cs) ||
	    !gpio_is_ready_dt(&cfg->sck) ||
	    !gpio_is_ready_dt(&cfg->sda)) {
		LOG_ERR("panel GPIO is not ready");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&cfg->cs, GPIO_OUTPUT_INACTIVE);
	if (ret != 0) {
		LOG_ERR("panel CS configure failed: %d", ret);
		return ret;
	}
	ret = gpio_pin_configure_dt(&cfg->sck, GPIO_OUTPUT_INACTIVE);
	if (ret != 0) {
		LOG_ERR("panel SCK configure failed: %d", ret);
		return ret;
	}
	ret = gpio_pin_configure_dt(&cfg->sda, GPIO_OUTPUT_INACTIVE);
	if (ret != 0) {
		LOG_ERR("panel SDA configure failed: %d", ret);
		return ret;
	}

	if (cfg->reset.port != NULL) {
		if (!gpio_is_ready_dt(&cfg->reset)) {
			LOG_ERR("panel reset GPIO is not ready");
			return -ENODEV;
		}

		ret = gpio_pin_configure_dt(&cfg->reset, GPIO_OUTPUT_ACTIVE);
		if (ret != 0) {
			LOG_ERR("panel reset configure failed: %d", ret);
			return ret;
		}
		ret = gpio_pin_set_dt(&cfg->reset, 1);
		if (ret != 0) {
			LOG_ERR("panel reset assert failed: %d", ret);
			return ret;
		}
		k_msleep(10);
		ret = gpio_pin_set_dt(&cfg->reset, 0);
		if (ret != 0) {
			LOG_ERR("panel reset release failed: %d", ret);
			return ret;
		}
		k_msleep(120);
	} else {
		/*
		 * Some hardware designs drive the panel reset outside the SoC.  Wait
		 * for that controller to release the panel before sending the
		 * init sequence.
		 */
		LOG_WRN("no panel reset GPIO; assuming external reset");
		k_msleep(120);
	}

	for (size_t i = 0U; i < ARRAY_SIZE(p0397br009_init_sequence); i++) {
		const struct p0397br009_cmd *entry = &p0397br009_init_sequence[i];

		p0397br009_command(cfg, entry->cmd);
		for (uint8_t j = 0U; j < entry->len; j++) {
			p0397br009_data(cfg, entry->data[j]);
		}
		if (entry->delay_ms != 0U) {
			k_msleep(entry->delay_ms);
		}
	}

	(void)gpio_pin_set_dt(&cfg->cs, 0);
	LOG_INF("P0397BR009 panel initialized");
	return 0;
}

#define P0397BR009_DEFINE(inst)						\
	static const struct p0397br009_config p0397br009_cfg_##inst = {	\
		.cs = GPIO_DT_SPEC_INST_GET(inst, cs_gpios),		\
		.sck = GPIO_DT_SPEC_INST_GET(inst, sck_gpios),		\
		.sda = GPIO_DT_SPEC_INST_GET(inst, sda_gpios),		\
		COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, reset_gpios),	\
			    (.reset = GPIO_DT_SPEC_INST_GET(inst, reset_gpios),), \
			    ())							\
	};								\
	DEVICE_DT_INST_DEFINE(inst, p0397br009_init, NULL, NULL,		\
			      &p0397br009_cfg_##inst, POST_KERNEL,	\
			      CONFIG_DISPLAY_POLCD_P0397BR009_INIT_PRIORITY, \
			      NULL);

DT_INST_FOREACH_STATUS_OKAY(P0397BR009_DEFINE)
