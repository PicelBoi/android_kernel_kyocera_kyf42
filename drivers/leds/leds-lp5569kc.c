/*
 * This software is contributed or developed by KYOCERA Corporation.
 * (C) 2021 KYOCERA Corporation
 */
/*
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 * 
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/i2c.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/input.h>
#include <linux/wakelock.h>

#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <asm/uaccess.h>
#include <linux/miscdevice.h>
#include <linux/leds.h>
#include <linux/kc_led.h>


// function switch
//#define DISABLE_DISP_DETECT
//#define FORCE_WLED_ALWAYS_ON
//#define FORCE_WLED_ON
#define KEEP_DEVICE_STATE_ON_PROBE
//#define ENABLE_PWM

#ifdef FORCE_WLED_ALWAYS_ON
#ifndef FORCE_WLED_ON
#define FORCE_WLED_ON
#endif
#ifdef KEEP_DEVICE_STATE_ON_PROBE
#undef KEEP_DEVICE_STATE_ON_PROBE
#endif
#endif

/* Registr */
#define KCLIGHT_REG_MASTER_FADER1	0x46

#define KCLIGHT_REG_LED0_PWM		0x16
#define KCLIGHT_REG_LED1_PWM		0x17
#define KCLIGHT_REG_LED2_PWM		0x18
#define KCLIGHT_REG_LED0_CURRENT	0x22
#define KCLIGHT_REG_LED1_CURRENT	0x23
#define KCLIGHT_REG_LED2_CURRENT	0x24

// debug
//#define DEBUG (1)
//#define KCLIGHT_DEBUG

#ifdef KCLIGHT_DEBUG
#define KCLIGHT_V_LOG(msg, ...)	\
	pr_notice("[LEDDRV][%s][V](%d): " msg "\n", __func__, __LINE__, ## __VA_ARGS__)
#define KCLIGHT_D_LOG(msg, ...)	\
	pr_notice("[LEDDRV][%s][D](%d): " msg "\n", __func__, __LINE__, ## __VA_ARGS__)
#else
#define KCLIGHT_V_LOG(msg, ...)
#define KCLIGHT_D_LOG(msg, ...)	\
	pr_debug ("[LEDDRV][%s][D](%d): " msg "\n", __func__, __LINE__, ## __VA_ARGS__)
#endif

#define KCLIGHT_E_LOG(msg, ...)	\
	pr_err   ("[LEDDRV][%s][E](%d): " msg "\n", __func__, __LINE__, ## __VA_ARGS__)
#define KCLIGHT_N_LOG(msg, ...)	\
	pr_notice("[LEDDRV][%s][N](%d): " msg "\n", __func__, __LINE__, ## __VA_ARGS__)


#define KCLIGHT_DRV_NAME "LP5569"

#define I2C_RETRIES_NUM				(5)
#define KCLIGHT_I2C_WRITE_MSG_NUM	(1)
#define KCLIGHT_I2C_READ_MSG_NUM		(2)
#define KCLIGHT_WRITE_BUF_LEN		(2)

#define KCLIGHT_COMBINATION_ILLUM1		0x82818181
#define KCLIGHT_COMBINATION_ILLUM1_MAX	10
static uint32_t combination_illumination_tbl[KCLIGHT_COMBINATION_ILLUM1_MAX] = {
	0x00FF0000,
	0x0000FF00,
	0x000000FF,
	0x00FFFF00,
	0x00FF00FF,
	0x0000FFFF,
	0x00FF00FF,
	0x00FFFF00,
	0x000000FF,
	0x0000FF00
};
static kclight_led_illum_count = 0;

struct kclight_reg_info {
	uint8_t	value;
	bool	written;
};

struct kclight_reg_write_info {
	uint8_t	reg;
	uint8_t	val;
	uint8_t	mask;
};

static struct kclight_reg_write_info kclight_reg_poweron_seq[] =
{
	{0x2F,	0x7D,	0x7D},
	{0x00,	0x40,	0x40},
	{0x0A,	0x20,	0x20},
	{0x0B,	0x20,	0x20},
	{0x0C,	0x20,	0x20},
	{0x0D,	0x20,	0x20},
	{0x0E,	0x20,	0x20},
	{0x0F,	0x20,	0x20},
	{0x19,	0xFF,	0xFF},
	{0x1A,	0xFF,	0xFF},
	{0x1B,	0xFF,	0xFF},
	{0x1C,	0xFF,	0xFF},
	{0x1D,	0xFF,	0xFF},
	{0x1E,	0xFF,	0xFF},
	{0x22,	0x42,	0xFF},
	{0x23,	0x12,	0xFF},
	{0x24,	0x1E,	0xFF},
	{0x25,	0x98,	0xFF},
	{0x26,	0x98,	0xFF},
	{0x27,	0x98,	0xFF},
	{0x28,	0x98,	0xFF},
	{0x29,	0x98,	0xFF},
	{0x2A,	0x98,	0xFF},
	{0x2F,	0x7D,	0x7D},
	{0x33,	0x02,	0x1F},
};
#define KCLIGHT_REG_ON_SEQ_MAX (sizeof(kclight_reg_poweron_seq)/sizeof(struct kclight_reg_write_info))

#define BLINK_COLOR_ARRAY_POS		12
#define BLINK_COLOR_PWM_ARRAY_POS	24

static struct kclight_reg_write_info kclight_reg_pattern_seq[] =
{
	/* LED0-2 Add:16-18h Data:00h(PWM_00) */
	{0x16,	0x00,	0xFF},		//[0]
	{0x17,	0x00,	0xFF},		//[1]
	{0x18,	0x00,	0xFF},		//[2]

	/* LED0_B Add:22h Data:42h(6.6mA) */
	{0x22,	0x42,	0xFF},		//[3]
	/* LED1_G Add:23h Data:12h(1.8mA) */
	{0x23,	0x12,	0xFF},		//[4]
	/* LED2_R Add:24h Data:1Eh(3.2mA) */
	{0x24,	0x1E,	0xFF},		//[5]

	{0x02,	0x00,	0xFF},		//[6]
	{0x02,	0x54,	0xFF},		//[7]

	/* Add:4Fh Data:00h(page00) */
	{0x4F,	0x00,	0xFF},		//[8]
	{0x50,	0x00,	0xFF},		//[9]
	{0x51,	0x04,	0xFF},		//[10]
	{0x52,	0x00,	0xFF},		//[11]
	{0x53,	0x05,	0xFF},		//[12]->[BLINK_COLOR_ARRAY_POS] RGB
	{0x54,	0x40,	0xFF},		//[13]
	{0x55,	0x00,	0xFF},		//[14]
	{0x56,	0x9F,	0xFF},		//[15]
	{0x57,	0x80,	0xFF},		//[16]
	{0x58,	0xE1,	0xFF},		//[17]
	{0x59,	0x00,	0xFF},		//[18]
	{0x5A,	0x40,	0xFF},		//[19]
	{0x5B,	0x00,	0xFF},		//[20]
	{0x5C,	0x42,	0xFF},		//[21]
	{0x5D,	0x00,	0xFF},		//[22]
	{0x5E,	0x40,	0xFF},		//[23]
	{0x5F,	0x00,	0xFF},		//[24]->[BLINK_COLOR_PWM_ARRAY_POS] RGB
	{0x60,	0x4C,	0xFF},		//[25]
	{0x61,	0x00,	0xFF},		//[26]
	{0x62,	0x40,	0xFF},		//[27]
	{0x63,	0x00,	0xFF},		//[28]
	{0x64,	0x40,	0xFF},		//[29]
	{0x65,	0xFF,	0xFF},		//[30]
	{0x66,	0xA0,	0xFF},		//[31]
	{0x67,	0x02,	0xFF},		//[32]
	{0x68,	0xC0,	0xFF},		//[33]
	{0x69,	0x00,	0xFF},		//[34]
	{0x6A,	0x40,	0xFF},		//[35]
	{0x6B,	0x00,	0xFF},		//[36]
	{0x6C,	0x9F,	0xFF},		//[37]
	{0x6D,	0x81,	0xFF},		//[38]
	{0x6E,	0xE0,	0xFF},		//[39]
	{0x6F,	0x02,	0xFF},		//[40]

	/* Add:4Fh Data:01h(page01) */
	{0x4F,	0x01,	0xFF},		//[41]
	{0x50,	0x40,	0xFF},		//[42]
	{0x51,	0xFF,	0xFF},		//[43]
	{0x52,	0x4E,	0xFF},		//[44]
	{0x53,	0x00,	0xFF},		//[45]
	{0x54,	0x40,	0xFF},		//[46]
	{0x55,	0x00,	0xFF},		//[47]
	{0x56,	0x7E,	0xFF},		//[48]
	{0x57,	0x00,	0xFF},		//[49]
	{0x58,	0x7E,	0xFF},		//[50]
	{0x59,	0x00,	0xFF},		//[51]
	{0x5A,	0x7E,	0xFF},		//[52]
	{0x5B,	0x00,	0xFF},		//[53]
	{0x5C,	0x7A,	0xFF},		//[54]
	{0x5D,	0x00,	0xFF},		//[55]
	{0x5E,	0xA0,	0xFF},		//[56]
	{0x5F,	0x02,	0xFF},		//[57]
	{0x60,	0xC0,	0xFF},		//[58]
	{0x61,	0x00,	0xFF},		//[59]
	{0x62,	0xC0,	0xFF},		//[60]
	{0x63,	0x00,	0xFF},		//[61]
	{0x64,	0x00,	0xFF},		//[62]
	{0x65,	0x00,	0xFF},		//[63]
	{0x66,	0x00,	0xFF},		//[64]
	{0x67,	0x00,	0xFF},		//[65]
	{0x68,	0x00,	0xFF},		//[66]
	{0x69,	0x00,	0xFF},		//[67]
	{0x6A,	0x00,	0xFF},		//[68]
	{0x6B,	0x00,	0xFF},		//[69]
	{0x6C,	0x00,	0xFF},		//[70]
	{0x6D,	0x00,	0xFF},		//[71]
	{0x6E,	0x00,	0xFF},		//[72]
	{0x6F,	0x00,	0xFF},		//[73]

	/* Add:02h Data:00h(Disable) */
	{0x02,	0x00,	0xFF},		//[74]

	/* Add:4Bh Data:03h(engine1start_register) */
	{0x4B,	0x02,	0xFF},		//[75]

	/* Add:4Ch Data:10h(engine1start_register)*/
	{0x4C,	0x0D,	0xFF},		//[76]

	/* Add:4Dh Data:1Ah(engine1start_register) */
	{0x4D,	0x19,	0xFF},		//[77]
};
#define KCLIGHT_REG_SRAM_PATTERN_SEQ_MAX (sizeof(kclight_reg_pattern_seq)/sizeof(struct kclight_reg_write_info))

static struct kclight_reg_write_info kclight_reg_setpattern1_seq[] =
{
	{0x16,	0x00,	0xFF},
	{0x02,	0x20,	0xFF},
	{0x01,	0x20,	0xFF},
};

static struct kclight_reg_write_info kclight_reg_setpattern2_seq[] =
{
	{0x18,	0x00,	0xFF},
	{0x02,	0xA0,	0xFF},
	{0x01,	0xA0,	0xFF},
};

static struct kclight_reg_write_info kclight_reg_setpatternoff_seq[] =
{
	{0x16,	0x00,	0xFF},
	{0x02,	0x00,	0xFF},
	{0x01,	0x00,	0xFF},
};
#define KCLIGHT_REG_SRAM_SETPATTERNONOFF_SEQ_MAX (sizeof(kclight_reg_setpatternoff_seq)/sizeof(struct kclight_reg_write_info))

#define LABEL_MLED		"mled"
#define LABEL_RGB		"rgb"
#define LABEL_CLED		"cled"
#define LABEL_KEYLED	"keyled"
#define LABEL_SLED		"sled"
#define LABEL_ALED		"aled"

#define NUM_OF_COLORVARIATION	(5)
#define COLORVARIATION_DEFAULT	(3)

enum {
	LED_COLOR_OFF = 0,
	LED_COLOR_R,
	LED_COLOR_G,
	LED_COLOR_B,
	LED_COLOR_RG,
	LED_COLOR_GB,
	LED_COLOR_RB,
	LED_COLOR_RGB,
	LED_COLOR_MAX
};

static int rgb_table[LED_COLOR_MAX+1] = {
	LED_COLOR_OFF,
	LED_COLOR_R,
	LED_COLOR_G,
	LED_COLOR_RG,
	LED_COLOR_B,
	LED_COLOR_RB,
	LED_COLOR_GB,
	LED_COLOR_RGB
};

#define	kclight_get_color(n)	rgb_table[n]

enum {
	LEDLIGHT_PATTERN_MANUAL = 0,
	LEDLIGHT_PATTERN_1,
	LEDLIGHT_PATTERN_2,
	LEDLIGHT_PATTERN_3,
	LEDLIGHT_PATTERN_4,
	LEDLIGHT_PATTERN_5,
	LEDLIGHT_PATTERN_6,
	LEDLIGHT_PATTERN_7,
	LEDLIGHT_PATTERN_8,
	LEDLIGHT_PATTERN_9,
	LEDLIGHT_PATTERN_10,
	LEDLIGHT_PATTERN_11,
	LEDLIGHT_PATTERN_12,
	LEDLIGHT_PATTERN_MAX
};

#define BRIGHTNESS_MAX	(0xFFFFFFFFul)
#define BL_BRIGHTNESS_MAX	255

enum {
	LED_TYPE_MLED = 0,
	LED_TYPE_RGB,
	LED_TYPE_CLED,
	LED_TYPE_KEYLED,
	LED_TYPE_SLED,
	LED_TYPE_ALED,
	LED_TYPE_MAX
};

enum {
	CTRL_MODE_MANUAL = 0,
	CTRL_MODE_ALC,
	CTRL_MODE_ALC_CAMERA,
	CTRL_MODE_DIM,
	CTRL_MODE_MAX
};

#define GET_CTRL_MODE(a)			(a & 0x0f)
#define CTRL_MODE_EXT_CAMERA		0x10

static int rgb_blink_pwm_table[LED_COLOR_MAX] = {
	0x00,		/* OFF */
	0x00,		/* B   */
	0x00,		/* G   */
	0x00,		/* BG  */
	0x00,		/* R   */
	0xC8,		/* RB  */
	0xFF,		/* RG  */
	0xAA,		/* RGB */
};

#define	kclight_get_blink_pwm_val(n)	rgb_blink_pwm_table[n]

struct kclight_led_param {
	uint32_t				value;

	// for rgb
	uint32_t				blink_control;
	uint32_t				blink_low_pause_time;
	uint32_t				blink_high_pause_time;
	uint32_t				blink_off_color;

	// for mled/keyled
	uint32_t				ctrl_mode_mled;
	uint32_t				ctrl_mode_keyled;

	// for keyled
	uint32_t				keyled_threshold;
};

struct kclight_data;
struct kclight_led_data;
typedef void (*kclight_ctrl_func_t)(struct kclight_led_data *led,
	struct kclight_led_param *param_next);

struct kclight_led_data {
	struct kclight_data			*parent;
	struct led_classdev			cdev;
	bool						cdev_registered;
	struct work_struct			work;
	struct workqueue_struct		*workqueue;
	int							led_type;
	kclight_ctrl_func_t			ctrl_func;
	struct mutex				param_next_lock;
	struct kclight_led_param		param_next;
	struct kclight_led_param		param_prev;
};

struct kclight_blink_ctl {
	bool						next;
	struct kclight_led_param		param;
};

struct kclight_data {
	struct i2c_client			*client;
	int							reset_gpio;
	int							keyled_gpio;
	int							keyled_on_gpio;
	int							sled_gpio;

	struct mutex				control_lock;
	struct kclight_led_data		led_data[LED_TYPE_MAX];
	struct mutex				param_lock;
	struct kclight_led_param	param;
	int							power_state;
	int							power_vkey_state;
	struct delayed_work			blink_work;
	struct kclight_blink_ctl	blink_ctl;
	struct wake_lock			wake_lock;
	struct workqueue_struct		*work_queue;
	int							colorvariation;
	struct mutex				mled_lock;
};

static struct kclight_data *kclight_data;

static atomic_t g_panel_class = ATOMIC_INIT(0);
static const uint8_t mled_bl_level_reg[256] = {
	0x00,			/* 0 */
	0x07,
	0x07,
	0x07,
	0x07,
	0x07,
	0x07,
	0x07,
	0x07,
	0x07,
	0x1B, /* 10 */
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B, /* 20 */
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B, /* 30 */
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x1B,
	0x36, /* 40 */
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36, /* 50 */
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36, /* 60 */
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x36,
	0x54, /* 70 */
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54, /* 80 */
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54, /* 90 */
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54, /* 100 */
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0x54,
	0xA1, /* 110 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 120 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 130 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 140 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 150 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 160 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 170 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 180 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1, /* 190 */
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xA1,
	0xFF, /* 200 */
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF, /* 210 */
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF, /* 220 */
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF, /* 230 */
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF, /* 240 */
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF, /* 250 */
	0xFF,
	0xFF,
	0xFF,
	0xFF,
	0xFF,
};

struct kclight_rgb_current_regs {
	uint8_t	reg16;
	uint8_t	reg17;
	uint8_t	reg18;
	uint8_t	reg22;
	uint8_t	reg23;
	uint8_t	reg24;
};

struct kclight_rgb_current_info {
	struct kclight_rgb_current_regs reg_color[LED_COLOR_MAX];
};

static const struct kclight_rgb_current_info rgb_current_setting[NUM_OF_COLORVARIATION] = {
	{
		{
			/* reg16	reg17	reg18	reg22	reg23	reg24	*/
			{ 0x00,		0x00,	0x00,	0x00,	0x00,	0x00 }, // OFF
			{ 0x00,		0x00,	0xFF,	0x00,	0x00,	0x24 }, // R
			{ 0x00,		0xFF,	0x00,	0x00,	0x12,	0x00 }, // G
			{ 0xFF,		0x00,	0x00,	0x42,	0x00,	0x00 }, // B
			{ 0x00,		0xFF,	0xFF,	0x00,	0x0C,	0x24 }, // R + G
			{ 0xFF,		0xFF,	0x00,	0x24,	0x0C,	0x00 }, // G + B
			{ 0xFF,		0x00,	0xFF,	0x12,	0x00,	0x24 }, // R + B
			{ 0xFF,		0xFF,	0xFF,	0x18,	0x12,	0x18 }, // R + G + B
		}
	},
	{
		{
			/* reg16	reg17	reg18	reg22	reg23	reg24	*/
			{ 0x00,		0x00,	0x00,	0x00,	0x00,	0x00 }, // OFF
			{ 0x00,		0x00,	0xFF,	0x00,	0x00,	0x24 }, // R
			{ 0x00,		0xFF,	0x00,	0x00,	0x12,	0x00 }, // G
			{ 0xFF,		0x00,	0x00,	0x42,	0x00,	0x00 }, // B
			{ 0x00,		0xFF,	0xFF,	0x00,	0x0C,	0x24 }, // R + G
			{ 0xFF,		0xFF,	0x00,	0x24,	0x0C,	0x00 }, // G + B
			{ 0xFF,		0x00,	0xFF,	0x12,	0x00,	0x24 }, // R + B
			{ 0xFF,		0xFF,	0xFF,	0x18,	0x12,	0x18 }, // R + G + B
		}
	},
	{
		{
			/* reg16	reg17	reg18	reg22	reg23	reg24	*/
			{ 0x00,		0x00,	0x00,	0x00,	0x00,	0x00 }, // OFF
			{ 0x00,		0x00,	0xFF,	0x00,	0x00,	0x24 }, // R
			{ 0x00,		0xFF,	0x00,	0x00,	0x12,	0x00 }, // G
			{ 0xFF,		0x00,	0x00,	0x42,	0x00,	0x00 }, // B
			{ 0x00,		0xFF,	0xFF,	0x00,	0x0C,	0x24 }, // R + G
			{ 0xFF,		0xFF,	0x00,	0x24,	0x0C,	0x00 }, // G + B
			{ 0xFF,		0x00,	0xFF,	0x12,	0x00,	0x24 }, // R + B
			{ 0xFF,		0xFF,	0xFF,	0x18,	0x12,	0x18 }, // R + G + B
		}
	},
	{
		{
			/* reg16	reg17	reg18	reg22	reg23	reg24	*/
			{ 0x00,		0x00,	0x00,	0x00,	0x00,	0x00 }, // OFF
			{ 0x00,		0x00,	0xFF,	0x00,	0x00,	0x24 }, // R
			{ 0x00,		0xFF,	0x00,	0x00,	0x12,	0x00 }, // G
			{ 0xFF,		0x00,	0x00,	0x42,	0x00,	0x00 }, // B
			{ 0x00,		0xFF,	0xFF,	0x00,	0x0C,	0x24 }, // R + G
			{ 0xFF,		0xFF,	0x00,	0x24,	0x0C,	0x00 }, // G + B
			{ 0xFF,		0x00,	0xFF,	0x12,	0x00,	0x24 }, // R + B
			{ 0xFF,		0xFF,	0xFF,	0x18,	0x12,	0x18 }, // R + G + B
		}
	},
	{
		{
			/* reg16	reg17	reg18	reg22	reg23	reg24	*/
			{ 0x00,		0x00,	0x00,	0x00,	0x00,	0x00 }, // OFF
			{ 0x00,		0x00,	0xFF,	0x00,	0x00,	0x24 }, // R
			{ 0x00,		0xFF,	0x00,	0x00,	0x12,	0x00 }, // G
			{ 0xFF,		0x00,	0x00,	0x42,	0x00,	0x00 }, // B
			{ 0x00,		0xFF,	0xFF,	0x00,	0x0C,	0x24 }, // R + G
			{ 0xFF,		0xFF,	0x00,	0x24,	0x0C,	0x00 }, // G + B
			{ 0xFF,		0x00,	0xFF,	0x12,	0x00,	0x24 }, // R + B
			{ 0xFF,		0xFF,	0xFF,	0x18,	0x12,	0x18 }, // R + G + B
		}
	}
};

#define KCLIGHT_LED_ABOOT_ON		(1)
#define KCLIGHT_LED_ABOOT_OFF	(0)
#define BOOT_LED_STAT_BL_ON     0x00000001
#define BOOT_LED_STAT_3COLOR_ON 0x00000002
#define BOOT_LED_STAT_OFF       0x00000000
#define OEM_BOOT_LED_STAT_BL_LEVEL(level)  ((level&0x00ff0000)>>16)
#define BOOT_LED_STAT_BOARD_ID    0x01000000
static int kclight_led_stat_aboot = KCLIGHT_LED_ABOOT_OFF;
static int wled_stat_aboot_level = 0;
static int kclight_stat_aboot_board_id = 0;
/* Local Function */
#if 0
static int kclight_i2c_read(struct i2c_client *client, uint8_t uc_reg, uint8_t *rbuf, int len);
#endif //LIGHT_ALC_ENABLE
static int kclight_i2c_write(struct i2c_client *client, uint8_t uc_reg, uint8_t uc_val);
static void kclight_work(struct work_struct *work);
static void kclight_blink_work(struct work_struct *work);
static int kclight_remove(struct i2c_client *client);
static int kclight_probe(struct i2c_client *client, const struct i2c_device_id *id);
static bool light_led_disp_enabled(void);
static void kclight_rgb_current_write(struct i2c_client *client, int color);
static bool light_lcd_power_off(void);
static int32_t light_led_disp_set(e_light_main_wled_disp disp_status);
static int kclight_i2c_masked_write(struct i2c_client *client, uint8_t uc_reg, uint8_t uc_val, uint8_t mask);
static void kclight_rgb_onoff_write(struct i2c_client *client, int color);

static void kclight_mled_set_bl(struct i2c_client *client, int level)
{
	kclight_i2c_masked_write(client, KCLIGHT_REG_MASTER_FADER1, mled_bl_level_reg[level], 0xFF);
}

#if 0
static int kclight_i2c_read(struct i2c_client *client, uint8_t uc_reg, uint8_t *rbuf, int len)
{
	int ret = 0;
	int retry = 0;
	struct i2c_msg i2cMsg[KCLIGHT_I2C_READ_MSG_NUM];
	u8 reg = 0;
	int i = 0;

	KCLIGHT_V_LOG("[IN] client=0x%p reg=0x%02X len=%d", client, uc_reg, len);

	if (client == NULL) {
		KCLIGHT_E_LOG("fail client=0x%p", client);
		return -ENODEV;
	}

	reg = uc_reg;

	i2cMsg[0].addr = client->addr;
	i2cMsg[0].flags = 0;
	i2cMsg[0].len = 1;
	i2cMsg[0].buf = &reg;

	i2cMsg[1].addr = client->addr;
	i2cMsg[1].flags = I2C_M_RD;
	i2cMsg[1].len = len;
	i2cMsg[1].buf = rbuf;

	do {
		ret = i2c_transfer(client->adapter, &i2cMsg[0], KCLIGHT_I2C_READ_MSG_NUM);
		KCLIGHT_V_LOG("i2c_transfer() call end ret=%d", ret);
	} while ((ret != KCLIGHT_I2C_READ_MSG_NUM) && (++retry < I2C_RETRIES_NUM));

	if (ret != KCLIGHT_I2C_READ_MSG_NUM) {
		KCLIGHT_E_LOG("fail (try:%d) uc_reg=0x%02x, rbuf=0x%02x ret=%d", retry, uc_reg, *rbuf, ret);
		ret = -1;
	} else {
		ret = 0;
		KCLIGHT_V_LOG("i2c read success");
		for (i = 0; i < len; i++)
		{
			KCLIGHT_D_LOG("i2c read  reg=0x%02x,value=0x%02x", (unsigned int)(uc_reg + i), (unsigned int)*(rbuf + i));
		}
	}
	KCLIGHT_V_LOG("[OUT] ret=%d", ret);

	return ret;
}
#endif

static int kclight_i2c_write(struct i2c_client *client, uint8_t uc_reg, uint8_t uc_val)
{
	int ret = 0;
	int retry = 0;
	struct i2c_msg i2cMsg;
	u8 ucwritebuf[KCLIGHT_WRITE_BUF_LEN];

	KCLIGHT_V_LOG("[IN] client=0x%p reg=0x%02x val=0x%02X", client, uc_reg, uc_val);

	if (client == NULL) {
		KCLIGHT_E_LOG("fail client=0x%p", client);
		return -ENODEV;
	}

	ucwritebuf[0] = uc_reg;
	ucwritebuf[1] = uc_val;
	i2cMsg.addr  = client->addr;
	i2cMsg.flags = 0;
	i2cMsg.len   =  sizeof(ucwritebuf);
	i2cMsg.buf   =  &ucwritebuf[0];

	KCLIGHT_D_LOG("i2c write reg=0x%02x,value=0x%02x", uc_reg, uc_val);

	do {
		ret = i2c_transfer(client->adapter, &i2cMsg, KCLIGHT_I2C_WRITE_MSG_NUM);
		KCLIGHT_V_LOG("i2c_transfer() call end ret=%d", ret);
	} while ((ret != KCLIGHT_I2C_WRITE_MSG_NUM) && (++retry < I2C_RETRIES_NUM));

	KCLIGHT_V_LOG("[OUT] ret=%d", ret);

	return ret;
}

static int kclight_i2c_masked_write(struct i2c_client *client, uint8_t uc_reg, uint8_t uc_val, uint8_t mask)
{
	uint8_t new_value;
	int ret;

	KCLIGHT_V_LOG("[IN] reg=0x%02x val=0x%02x mask=0x%02x", uc_reg, uc_val, mask);

	ret = kclight_i2c_write(client, uc_reg, uc_val);

	KCLIGHT_V_LOG("[OUT] ret=%d", ret);

	return ret;
}

static void led_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct kclight_led_data *led =
		container_of(cdev, struct kclight_led_data, cdev);
	struct kclight_data *data = led->parent;

	KCLIGHT_D_LOG("[IN] name=%s value=0x%08x", cdev->name, value);

	mutex_lock(&data->param_lock);
	mutex_lock(&led->param_next_lock);
	memcpy(&led->param_next, &data->param, sizeof(led->param_next));
	led->param_next.value = (uint32_t)value;
	mutex_unlock(&led->param_next_lock);
	mutex_unlock(&data->param_lock);

	queue_work(led->workqueue, &led->work);

	KCLIGHT_D_LOG("[OUT]");
}

static enum led_brightness led_get(struct led_classdev *cdev)
{
	int32_t lret = 0;
	struct kclight_led_data *led =
		container_of(cdev, struct kclight_led_data, cdev);

	KCLIGHT_D_LOG("[IN] name=%s", cdev->name);

	lret = (int32_t)led->param_next.value;

	KCLIGHT_D_LOG("[OUT] lret=0x%08x", lret);

	return lret;
}

static void kclight_ctrl_mled(struct kclight_led_data *led,
	struct kclight_led_param *param_next)
{
	struct kclight_data *data = led->parent;
	struct i2c_client *client = data->client;
	int level;

	KCLIGHT_V_LOG("[IN] value=0x%08x", param_next->value);
	mutex_lock(&data->mled_lock);

	if (!light_led_disp_enabled()) {
		KCLIGHT_V_LOG("discard light_led_disp_enabled()");
		goto exit;
	}

	if (light_lcd_power_off()){
			param_next->value = 0;
	}

	if (param_next->value) {

		switch (GET_CTRL_MODE(param_next->ctrl_mode_mled)) {
		case CTRL_MODE_DIM:
			KCLIGHT_V_LOG("CTRL_MODE_DIM");
			kclight_mled_set_bl(client, 1);
			break;
		case CTRL_MODE_MANUAL:
			KCLIGHT_V_LOG("CTRL_MODE_MANUAL");
			/* FALL THROUGH */
		default:
			KCLIGHT_V_LOG("default");
			level = param_next->value & 0xFF;
			kclight_mled_set_bl(client, level);
			break;
		}
	} else {
		kclight_mled_set_bl(client, 0);
	}

exit:
	mutex_unlock(&data->mled_lock);
	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_ctrl_sled(struct kclight_led_data *led,
							 struct kclight_led_param *param_next)
{
	struct kclight_data *data = led->parent;

	KCLIGHT_V_LOG("[IN]");

	KCLIGHT_V_LOG("[OUT]");
	return;
}

static void kclight_rgb_oneshot_onoff_write(struct i2c_client *client, int pattern)
{
	struct kclight_reg_write_info *reg_info;
	int i;
	KCLIGHT_V_LOG("[IN]");

	if (pattern == 1) {
		reg_info = kclight_reg_setpattern1_seq;
	} else if (pattern == 2) {
		reg_info = kclight_reg_setpattern2_seq;
	} else {
		reg_info = kclight_reg_setpatternoff_seq;
	}

	for (i = 0; i < KCLIGHT_REG_SRAM_SETPATTERNONOFF_SEQ_MAX; i++) {
		kclight_i2c_masked_write(client, reg_info->reg, reg_info->val, 0xFF);
		reg_info++;
	}

	KCLIGHT_V_LOG("[IN/OUT]");
}


static void kclight_rgb_off(struct kclight_data *data)
{
	struct i2c_client *client = data->client;
	KCLIGHT_V_LOG("[IN]");
	wake_unlock(&data->wake_lock);
	cancel_delayed_work(&data->blink_work);

	kclight_rgb_current_write(client, 0);
	kclight_rgb_onoff_write(client, 0);
	kclight_rgb_oneshot_onoff_write(client, 0);

	kclight_led_stat_aboot = KCLIGHT_LED_ABOOT_OFF;
	kclight_led_illum_count = 0;
	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_rgb_on(struct i2c_client *client, uint32_t value)
{
	uint8_t rgb_on;
	int color;

	KCLIGHT_V_LOG("[IN] value=0x%08x", value);

	rgb_on = ((value & 0x00ff0000) ? 0x01 : 0) |
			 ((value & 0x0000ff00) ? 0x02 : 0) |
			 ((value & 0x000000ff) ? 0x04 : 0);

	// current & on
	color = kclight_get_color(rgb_on);
	kclight_rgb_current_write(client, color);
	kclight_rgb_onoff_write(client, color);

	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_rgb_blink_oneshot(struct i2c_client *client, struct kclight_led_param *param)
{
	uint8_t i;
	struct kclight_reg_write_info *reg_info;
	uint8_t *pattern_seq;
	int pattern = 0;
	int color;
	int rgb_on;
	int bgr_on;

	KCLIGHT_D_LOG("[IN] value=0x%08x off=0x%08x on=%dms off=%dms",
		param->value, param->blink_off_color,
		param->blink_high_pause_time, param->blink_low_pause_time);

	rgb_on = 0;
	bgr_on = 0;
	if (param->value&0x000000FF) {
		rgb_on |= 0x1;
		bgr_on |= 0x04;
	}
	if (param->value&0x0000FF00) {
		rgb_on |= 0x2;
		bgr_on |= 0x02;
	}
	if (param->value&0x00FF0000) {
		rgb_on |= 0x4;
		bgr_on |= 0x01;
	}

		if (param->blink_off_color == 0) {
			pattern = 1;
		} else {
			pattern = 2;
			bgr_on |= 0x01;
		}

	KCLIGHT_D_LOG("rgb_on=%x bgr_on=%x", rgb_on, bgr_on);

	reg_info = kclight_reg_pattern_seq;
	(reg_info+BLINK_COLOR_ARRAY_POS)->val = rgb_on;
	(reg_info+BLINK_COLOR_PWM_ARRAY_POS)->val = kclight_get_blink_pwm_val(rgb_on);

	for (i = 0; i < KCLIGHT_REG_SRAM_PATTERN_SEQ_MAX; i++) {
		kclight_i2c_masked_write(client, reg_info->reg, reg_info->val, 0xFF);
		reg_info++;
	}

	color = kclight_get_color(bgr_on);
	kclight_rgb_current_write(client, color);
	kclight_rgb_oneshot_onoff_write(client, pattern);


	KCLIGHT_D_LOG("[OUT]");
}

static void kclight_rgb_blink(struct kclight_data *data, struct kclight_led_param *param)
{
	bool blink;
	struct i2c_client *client = data->client;
	int32_t total_time;
	struct kclight_led_data *led = &data->led_data[LED_TYPE_RGB];

	KCLIGHT_V_LOG("[IN]");

	if (!param->value)
		return;

	if (param->blink_high_pause_time && param->blink_low_pause_time)
		blink = true;
	else
		blink = false;

	if (blink) {
		total_time = param->blink_high_pause_time + param->blink_low_pause_time;
		if (total_time >= 1000) {
			kclight_rgb_blink_oneshot(client, param);
		} else {
			wake_lock(&data->wake_lock);

			data->blink_ctl.next  = true;
			data->blink_ctl.param = *param;
			queue_delayed_work(led->workqueue, &data->blink_work, msecs_to_jiffies(1));
		}
	} else {
		kclight_rgb_on(client, param->value);
	}

	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_rgb_current_write(struct i2c_client *client, int color)
{
	struct kclight_data *data = i2c_get_clientdata(client);
	const struct kclight_rgb_current_regs *reg_color;
	KCLIGHT_V_LOG("[IN] colvar:%d color:%d",data->colorvariation, color);

	if (color >= 0 && color < LED_COLOR_MAX) {
		reg_color = &rgb_current_setting[data->colorvariation].reg_color[color];
		kclight_i2c_masked_write(client, KCLIGHT_REG_LED0_CURRENT, reg_color->reg22, 0xFF);
		kclight_i2c_masked_write(client, KCLIGHT_REG_LED1_CURRENT, reg_color->reg23, 0xFF);
		kclight_i2c_masked_write(client, KCLIGHT_REG_LED2_CURRENT, reg_color->reg24, 0xFF);
	}
	KCLIGHT_V_LOG("[IN/OUT]");
}

static void kclight_rgb_onoff_write(struct i2c_client *client, int color)
{
	struct kclight_data *data = i2c_get_clientdata(client);
	const struct kclight_rgb_current_regs *reg_color;
	KCLIGHT_V_LOG("[IN] colvar:%d color:%d",data->colorvariation, color);

	if (color >= 0 && color < LED_COLOR_MAX) {
		reg_color = &rgb_current_setting[data->colorvariation].reg_color[color];
		kclight_i2c_masked_write(client, KCLIGHT_REG_LED0_PWM, reg_color->reg16, 0xFF);
		kclight_i2c_masked_write(client, KCLIGHT_REG_LED1_PWM, reg_color->reg17, 0xFF);
		kclight_i2c_masked_write(client, KCLIGHT_REG_LED2_PWM, reg_color->reg18, 0xFF);
	}
	KCLIGHT_V_LOG("[IN/OUT]");
}

static void kclight_ctrl_rgb(struct kclight_led_data *led,
	struct kclight_led_param *param_next)
{
	struct kclight_data *data = led->parent;

	KCLIGHT_V_LOG("[IN] value=0x%08x", param_next->value);

	if (param_next->value) {
		kclight_rgb_off(data);
		kclight_rgb_blink(data, param_next);
	} else {
		kclight_rgb_off(data);
	}
	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_ctrl_cled(struct kclight_led_data *led,
	struct kclight_led_param *param_next)
{
	struct kclight_data *data = led->parent;
	struct i2c_client *client = led->parent->client;

	KCLIGHT_V_LOG("[IN] value=0x%08x", param_next->value);

	if (param_next->value) {
	} else {
	}

	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_ctrl_keyled(struct kclight_led_data *led,
	struct kclight_led_param *param_next)
{
	struct kclight_data *data = led->parent;

	KCLIGHT_V_LOG("[IN] value=0x%08x", param_next->value);

	if (param_next->value) {
			gpio_set_value(data->keyled_on_gpio, 1);
	} else {
		gpio_set_value(data->keyled_on_gpio, 0);
	}

	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_blink_work(struct work_struct *work)
{

	struct kclight_data *data =
		container_of(work, struct kclight_data, blink_work.work);
	struct kclight_led_data *led = &data->led_data[LED_TYPE_RGB];
	uint32_t value;

	KCLIGHT_V_LOG("[IN]");

	mutex_lock(&data->control_lock);
	if (!data->blink_ctl.next) {
		data->blink_ctl.next = true;
		kclight_rgb_on(data->client, data->blink_ctl.param.blink_off_color);
		queue_delayed_work(led->workqueue, &data->blink_work,
			msecs_to_jiffies(data->blink_ctl.param.blink_low_pause_time));
	} else {
		data->blink_ctl.next = false;
		value = data->blink_ctl.param.value;
		if (value == (KCLIGHT_COMBINATION_ILLUM1&0x00ffffff)) {
			KCLIGHT_V_LOG("ILLUMI #1 value=%x count=%d", value, kclight_led_illum_count);
			if (kclight_led_illum_count > KCLIGHT_COMBINATION_ILLUM1_MAX) {
				kclight_led_illum_count = 0;
			}
			value = combination_illumination_tbl[kclight_led_illum_count];
			kclight_led_illum_count++;
			KCLIGHT_V_LOG("ILLUMI #2 value=%x count=%d", value, kclight_led_illum_count);
		}
		kclight_rgb_on(data->client, value);
		queue_delayed_work(led->workqueue, &data->blink_work,
			msecs_to_jiffies(data->blink_ctl.param.blink_high_pause_time));
	}
	mutex_unlock(&data->control_lock);

	KCLIGHT_V_LOG("[OUT]");
}

static void kclight_work(struct work_struct *work)
{
	struct kclight_led_data *led =
		container_of(work, struct kclight_led_data, work);
	struct kclight_data *data = led->parent;
	struct kclight_led_param param_next;

	KCLIGHT_V_LOG("[IN] led_type[%d]", led->led_type);

	mutex_lock(&led->param_next_lock);
	memcpy(&param_next, &led->param_next, sizeof(param_next));
	mutex_unlock(&led->param_next_lock);

	if (led->ctrl_func) {
		mutex_lock(&data->control_lock);
		led->ctrl_func(led, &param_next);
		mutex_unlock(&data->control_lock);
	}

	memcpy(&led->param_prev, &param_next, sizeof(led->param_prev));

	KCLIGHT_V_LOG("[OUT]");
}

//
// for device ioctl
//
#define LEDLIGHT_PARAM_NUM      (5)
#define LEDLIGHT                'L'
#define LEDLIGHT_SET_BLINK		_IOW(LEDLIGHT, 0, T_LEDLIGHT_IOCTL)
#define LEDLIGHT_SET_PARAM      _IOW(LEDLIGHT, 1, T_LEDLIGHT_IOCTL)
#define LEDLIGHT_SET_HWCHECK    _IOW(LEDLIGHT, 2, T_LEDLIGHT_IOCTL)

#define LEDLIGHT_PARAM_MLED     (1)
#define LEDLIGHT_PARAM_RGB      (2)
#define LEDLIGHT_PARAM_CLED     (3)
#define LEDLIGHT_PARAM_KEYLED   (4)

#define LEDLIGHT_PARAM_CHANGE_COLORVARIATION   (10)

#define LEDLIGHT_PARAM_HWCHECK_VLEDONOFF	1

typedef struct _t_ledlight_ioctl {
	uint32_t data[LEDLIGHT_PARAM_NUM];
} T_LEDLIGHT_IOCTL;

static int32_t leds_open(struct inode* inode, struct file* filp)
{
	KCLIGHT_V_LOG("[IN/OUT]");
	return 0;
}

static int32_t leds_release(struct inode* inode, struct file* filp)
{
	KCLIGHT_V_LOG("[IN/OUT]");
	return 0;
}

static long leds_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	int32_t ret = -1;
	T_LEDLIGHT_IOCTL st_ioctl;
	struct kclight_data *data = kclight_data;
	struct kclight_led_param *param = &data->param;

	KCLIGHT_V_LOG("[IN]");

	if (!data) {
		KCLIGHT_N_LOG("Error data == NULL");
		return -EFAULT;
	}
	switch (cmd) {
	case LEDLIGHT_SET_PARAM:
		KCLIGHT_V_LOG("LEDLIGHT_SET_CONTROL 0x%08x", LEDLIGHT_SET_PARAM);
		ret = copy_from_user(&st_ioctl,
					argp,
					sizeof(T_LEDLIGHT_IOCTL));
		if (ret) {
			KCLIGHT_N_LOG("Error leds_ioctl(cmd = LEDLIGHT_SET_CONTROL_MODE)");
			return -EFAULT;
		}
		KCLIGHT_V_LOG("st_ioctl data[0]=[0x%08x] data[1]=[0x%08x] data[2]=[0x%08x] data[3]=[0x%08x] data[4]=[0x%08x]",
			st_ioctl.data[0], st_ioctl.data[1], st_ioctl.data[2], st_ioctl.data[3], st_ioctl.data[4]);

		switch(st_ioctl.data[0]) {
		case LEDLIGHT_PARAM_MLED:
			mutex_lock(&data->param_lock);
			param->ctrl_mode_mled = st_ioctl.data[1];
			mutex_unlock(&data->param_lock);
			KCLIGHT_D_LOG("LEDLIGHT_PARAM_MLED ctrl_mode_mled=0x%x", param->ctrl_mode_mled);
			break;
		case LEDLIGHT_PARAM_RGB:
			mutex_lock(&data->param_lock);
			param->blink_high_pause_time = st_ioctl.data[1];
			param->blink_low_pause_time  = st_ioctl.data[2];
			param->blink_control         = st_ioctl.data[3];
			param->blink_off_color       = st_ioctl.data[4];
			mutex_unlock(&data->param_lock);
			KCLIGHT_D_LOG("LEDLIGHT_PARAM_RGB blink_control=%d high=%d low=%d off_color=0x%08x",
				param->blink_control, param->blink_high_pause_time,
				param->blink_low_pause_time, param->blink_off_color);
			break;
		case LEDLIGHT_PARAM_KEYLED:
			mutex_lock(&data->param_lock);
			param->ctrl_mode_keyled = st_ioctl.data[1];
			param->keyled_threshold = st_ioctl.data[2];
			mutex_unlock(&data->param_lock);
			KCLIGHT_D_LOG("LEDLIGHT_PARAM_KEYLED ctrl_mode_keyled=%d keyled_threshold=%d",
				param->ctrl_mode_keyled, param->keyled_threshold);
			break;
		default:
			KCLIGHT_N_LOG("invalid param 0x%08x", st_ioctl.data[0]);
			return -EFAULT;
			break;
		}
		break;
	case LEDLIGHT_SET_BLINK:
		KCLIGHT_N_LOG("not supported. cmd 0x%08x", cmd);
		break;
	default:
		KCLIGHT_N_LOG("invalid cmd 0x%08x", cmd);
		return -ENOTTY;
	}

	KCLIGHT_V_LOG("[OUT]");

	return 0;
}

static struct file_operations leds_fops = {
	.owner		  = THIS_MODULE,
	.open		 = leds_open,
	.release	= leds_release,
	.unlocked_ioctl = leds_ioctl,
};

static struct miscdevice leds_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "leds-ledlight",
	.fops  = &leds_fops,
};


static void kclight_shutdown(struct i2c_client *client)
{
	struct kclight_data *data = i2c_get_clientdata(client);

	kclight_i2c_masked_write(client, 0x00, 0x00, 0xFF);
	gpio_set_value(data->reset_gpio, 0);
	usleep_range(15000, 15000);
}

static int kclight_remove(struct i2c_client *client)
{
	struct kclight_data *data = i2c_get_clientdata(client);
	struct kclight_led_data *led;
	int i;

	KCLIGHT_V_LOG("[IN]");

	kclight_data = NULL;

	if (data) {
		misc_deregister(&leds_device);

		for (i = 0; i < LED_TYPE_MAX; i++) {
			led = &data->led_data[i];

			if (led->cdev_registered) {
				led_classdev_unregister(&led->cdev);
				flush_work(&led->work);
				led->cdev_registered = false;
			}
			mutex_destroy(&led->param_next_lock);
		}
		destroy_workqueue(data->work_queue);
		data->work_queue = NULL;
		if (gpio_is_valid(data->keyled_gpio)) {
			gpio_free(data->keyled_gpio);
		}
#ifndef KEEP_DEVICE_STATE_ON_PROBE
		gpio_free(data->reset_gpio);
#endif
		i2c_set_clientdata(client, NULL);
		mutex_destroy(&data->param_lock);
		mutex_destroy(&data->control_lock);
		mutex_destroy(&data->mled_lock);
		wake_lock_destroy(&data->wake_lock);
		kfree(data);
	}

	KCLIGHT_V_LOG("[OUT]");

	return 0;
}

static int kclight_init_client(struct i2c_client *client)
{
	struct kclight_data *data = i2c_get_clientdata(client);
	struct kclight_reg_write_info *reg_info;
	int i;
	int level;

	KCLIGHT_V_LOG("[IN] client=0x%p", client);

#ifndef KEEP_DEVICE_STATE_ON_PROBE
	KCLIGHT_V_LOG("[IN] reset L");
	// GPIO	HARDWARE Reset L->H
	gpio_set_value(data->reset_gpio, 0);
	usleep_range(30, 30);
#endif

	level = gpio_get_value(data->reset_gpio);
	KCLIGHT_V_LOG("[IN] reset #1 level=%d", level);

	KCLIGHT_V_LOG("[IN] reset H");
	gpio_set_value(data->reset_gpio, 1);
	usleep_range(3000, 4000);

	level = gpio_get_value(data->reset_gpio);
	KCLIGHT_V_LOG("[IN] reset #2 level=%d", level);

	reg_info = kclight_reg_poweron_seq;
	for (i = 0; i < KCLIGHT_REG_ON_SEQ_MAX; i++) {
		kclight_i2c_masked_write(client, reg_info->reg, reg_info->val, 0xFF);
		reg_info++;
	}

#ifdef FORCE_WLED_ON
	// force WLED ON
	KCLIGHT_V_LOG("force WLED ON");

	kclight_mled_set_bl(client, 255);
#endif
	KCLIGHT_V_LOG("[OUT]");

	return 0;
}

static int kclight_probe(struct i2c_client *client,
				   const struct i2c_device_id *id)
{
	struct i2c_adapter *adapter = to_i2c_adapter(client->dev.parent);
	struct kclight_data *data;
	struct kclight_led_data *led;
	struct device_node *node;
	struct device_node *temp;
	const char *led_label;
	const char *linux_name;
	int i;
	int err = 0;

	KCLIGHT_V_LOG("[IN] client=0x%p", client);

	if (!i2c_check_functionality(adapter, I2C_FUNC_SMBUS_BYTE)) {
		err = -EIO;
		KCLIGHT_E_LOG("fail i2c_check_functionality");
		goto exit;
	}

	node = client->dev.of_node;
	if (node == NULL){
		KCLIGHT_E_LOG("client->dev.of_node == null");
		err = -ENODEV;
		goto exit;
	}

	data = kzalloc(sizeof(struct kclight_data), GFP_KERNEL);
	if (!data) {
		KCLIGHT_E_LOG("Failed kzalloc");
		err = -ENOMEM;
		goto exit;
	}

	wake_lock_init(&data->wake_lock, WAKE_LOCK_SUSPEND, KCLIGHT_DRV_NAME);
	mutex_init(&data->control_lock);
	mutex_init(&data->param_lock);
	mutex_init(&data->mled_lock);
	data->client = client;
	i2c_set_clientdata(client, data);
	INIT_DELAYED_WORK(&data->blink_work, kclight_blink_work);

	data->work_queue = create_singlethread_workqueue(KCLIGHT_DRV_NAME);
	if (!data->work_queue) {
		err = -ENODEV;
		goto fail_create_workqueue;
	}

	data->keyled_gpio = -ENOSYS;
	data->keyled_on_gpio = -ENOSYS;
	data->sled_gpio = -ENOSYS;
	temp = NULL;
	while ((temp = of_get_next_child(node, temp))) {

		KCLIGHT_V_LOG("read label");
		err = of_property_read_string(temp, "label", &led_label);
		if (err < 0) {
			KCLIGHT_E_LOG("Failure reading label, Dev=[0x%08x] err=[%d]", (unsigned int)&client->dev, err);
			continue;
		}
		KCLIGHT_V_LOG("read linux,name");
		err = of_property_read_string(temp, "linux,name", &linux_name);
		if (err < 0) {
			KCLIGHT_E_LOG("Failure reading linux,name, Dev=[0x%08x] err=[%d]", (unsigned int)&client->dev, err);
			continue;
		}

		KCLIGHT_V_LOG("label=%s linux,name=%s", led_label, linux_name);
		led = NULL;
		if (strcmp(led_label, LABEL_MLED) == 0) {
			KCLIGHT_V_LOG("probe MLED");
			led = &data->led_data[LED_TYPE_MLED];
			led->led_type = LED_TYPE_MLED;
			led->ctrl_func = kclight_ctrl_mled;
			led->workqueue = system_wq;
		} else if (strcmp(led_label, LABEL_RGB) == 0) {
			KCLIGHT_V_LOG("probe RGB");
			led = &data->led_data[LED_TYPE_RGB];
			led->led_type = LED_TYPE_RGB;
			led->ctrl_func = kclight_ctrl_rgb;
			led->workqueue = data->work_queue;
		} else if (strcmp(led_label, LABEL_CLED) == 0) {
			KCLIGHT_V_LOG("probe MLED");
			led = &data->led_data[LED_TYPE_CLED];
			led->led_type = LED_TYPE_CLED;
			led->ctrl_func = kclight_ctrl_cled;
			led->workqueue = system_wq;
		} else if (strcmp(led_label, LABEL_KEYLED) == 0) {
			KCLIGHT_V_LOG("probe KEYLED");
			led = &data->led_data[LED_TYPE_KEYLED];
			led->led_type = LED_TYPE_KEYLED;
			led->ctrl_func = kclight_ctrl_keyled;
			led->workqueue = system_wq;
			data->keyled_on_gpio = of_get_named_gpio(client->dev.of_node, "kc,keyled-on-gpio", 0);
			if (!gpio_is_valid(data->keyled_on_gpio)) {
				KCLIGHT_E_LOG("No valid KEYLED ON GPIO specified %d", data->keyled_on_gpio);
				goto fail_id_check;
			}
		} else if (strcmp(led_label, LABEL_SLED) == 0) {
			KCLIGHT_V_LOG("probe SLED");
			led = &data->led_data[LED_TYPE_SLED];
			led->led_type = LED_TYPE_SLED;
			led->ctrl_func = kclight_ctrl_sled;
			led->workqueue = system_wq;
			data->sled_gpio = of_get_named_gpio(client->dev.of_node, "kc,subled-gpio", 0);
			if (!gpio_is_valid(data->sled_gpio)) {
				KCLIGHT_E_LOG("No valid SUBLED GPIO specified %d", data->sled_gpio);
				goto fail_id_check;
			}
		} else if (strcmp(led_label, LABEL_ALED) == 0) {
			KCLIGHT_V_LOG("probe ALED");
			led = &data->led_data[LED_TYPE_ALED];
			led->led_type = LED_TYPE_ALED;
			led->ctrl_func = NULL;
			led->workqueue = system_wq;
		} else {
			KCLIGHT_N_LOG("unknown label:%s", led_label);
		}

		if (led) {
			mutex_init(&led->param_next_lock);
			led->cdev.brightness_set = led_set;
			led->cdev.brightness_get = led_get;
			led->cdev.name			 = linux_name;
			led->cdev.max_brightness = BRIGHTNESS_MAX;
			if ( strcmp(led_label, LABEL_MLED) == 0 ) {
				led->cdev.brightness = wled_stat_aboot_level;
				led->cdev.usr_brightness_req = wled_stat_aboot_level;
				led->param_next.value = led->cdev.brightness;
				led->cdev.max_brightness = BL_BRIGHTNESS_MAX;
				KCLIGHT_N_LOG("brightness=%d", led->cdev.brightness);
			}
			INIT_WORK(&led->work, kclight_work);
			led->parent = data;
			err = led_classdev_register(&client->dev, &led->cdev);
			if (err < 0) {
				KCLIGHT_E_LOG("unable to register led %s", led->cdev.name);
				goto fail_id_check;
			}
			led->cdev_registered = true;
		}
	}

	err = misc_register(&leds_device);
	if (err < 0) {
		KCLIGHT_E_LOG("unable to register misc device");
		goto fail_misc_register;
	}

	data->reset_gpio = of_get_named_gpio(client->dev.of_node, "kc,reset-gpio", 0);
	if (!gpio_is_valid(data->reset_gpio)) {
		KCLIGHT_E_LOG("No valid RESET GPIO specified %d", data->reset_gpio);
		err = -ENODEV;
		goto fail_get_reset_gpio;
	}

#ifndef KEEP_DEVICE_STATE_ON_PROBE
	err = gpio_request(data->reset_gpio, KCLIGHT_DRV_NAME);
	KCLIGHT_V_LOG("gpio_request GPIO=%d err=%d", data->reset_gpio, err);
	if (err < 0) {
		KCLIGHT_E_LOG("failed to request GPIO=%d, ret=%d",
				data->reset_gpio,
				err);
		goto fail_request_reset_gpio;
	}
#endif

	if (gpio_is_valid(data->keyled_gpio)) {
		err = gpio_request(data->keyled_gpio, KCLIGHT_DRV_NAME);
		KCLIGHT_V_LOG("gpio_request GPIO=%d err=%d", data->keyled_gpio, err);
		if (err < 0) {
			KCLIGHT_E_LOG("failed to request GPIO=%d, ret=%d",
					data->keyled_gpio,
					err);
			goto fail_request_keyled_gpio;
		}
	}

	if (gpio_is_valid(data->keyled_on_gpio)) {
		err = gpio_request(data->keyled_on_gpio, KCLIGHT_DRV_NAME);
		KCLIGHT_V_LOG("gpio_request ON GPIO=%d err=%d", data->keyled_on_gpio, err);
		if (err < 0) {
			KCLIGHT_E_LOG("failed to request ON GPIO=%d, ret=%d",
					data->keyled_on_gpio,
					err);
			goto fail_request_keyled_on_gpio;
		}
	}

	err = kclight_init_client(client);
	if (err)
	{
		KCLIGHT_E_LOG("Failed kclight_init_client");
		goto fail_init_client;
	}

	data->colorvariation = COLORVARIATION_DEFAULT;

	kclight_data = data;

	KCLIGHT_V_LOG("[OUT]");

	return 0;

fail_init_client:
	if (gpio_is_valid(data->keyled_on_gpio)) {
		gpio_free(data->keyled_on_gpio);
	}
fail_request_keyled_on_gpio:
	if (gpio_is_valid(data->keyled_gpio)) {
		gpio_free(data->keyled_gpio);
	}
fail_request_keyled_gpio:
#ifndef KEEP_DEVICE_STATE_ON_PROBE
	gpio_free(data->reset_gpio);
fail_request_reset_gpio:
#endif
fail_get_reset_gpio:
	misc_deregister(&leds_device);
fail_misc_register:
fail_id_check:
	for (i = 0; i < LED_TYPE_MAX; i++) {
		led = &data->led_data[i];

		if (led->cdev_registered) {
			led_classdev_unregister(&led->cdev);
			flush_work(&led->work);
			led->cdev_registered = false;
		}
		mutex_destroy(&led->param_next_lock);
	}
	destroy_workqueue(data->work_queue);
	data->work_queue = NULL;
fail_create_workqueue:
	i2c_set_clientdata(client, NULL);
	mutex_destroy(&data->param_lock);
	mutex_destroy(&data->control_lock);
	mutex_destroy(&data->mled_lock);
	wake_lock_destroy(&data->wake_lock);
	kfree(data);
exit:
	KCLIGHT_E_LOG("[OUT] err=%d", err);
	return err;
}

static const struct i2c_device_id kclight_id[] = {
	{ KCLIGHT_DRV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, kclight_id);

static struct of_device_id kclight_match_table[] = {
	{ .compatible = KCLIGHT_DRV_NAME,},
	{ },
};

static struct i2c_driver kclight_driver = {
	.driver = {
		.name   = KCLIGHT_DRV_NAME,
		.owner  = THIS_MODULE,
		.of_match_table = kclight_match_table,
	},
	.probe  = kclight_probe,
	.remove = kclight_remove,
	.shutdown = kclight_shutdown,
	.id_table = kclight_id,
};

static int32_t __init lp5569_led_init(void)
{
	int32_t rc = 0;

	KCLIGHT_V_LOG("[IN]");

	if (!kclight_stat_aboot_board_id) {
		KCLIGHT_E_LOG("[IN] mismatch lp5569");
		return 0;
	}

	rc = i2c_add_driver(&kclight_driver);
	if (rc != 0) {
		KCLIGHT_E_LOG("can't add i2c driver");
		rc = -ENOTSUPP;
		return rc;
	}

	KCLIGHT_V_LOG("[OUT]");

	return rc;

}

static void __exit lp5569_led_exit(void)
{
	KCLIGHT_V_LOG("[IN]");

	i2c_del_driver(&kclight_driver);

	KCLIGHT_V_LOG("[OUT]");
}

static int __init kclight_set_led_stat_aboot(char *buf)
{
	int ret;
	unsigned long led_stat_aboot = BOOT_LED_STAT_OFF;

	KCLIGHT_V_LOG("[IN]");

	ret = kstrtoul(buf, 0, &led_stat_aboot);
	if (ret) {
		KCLIGHT_V_LOG("failed to kstrtoul ret=%d", ret);
	} else {
		if (led_stat_aboot&BOOT_LED_STAT_3COLOR_ON) {
			kclight_led_stat_aboot = KCLIGHT_LED_ABOOT_ON;
		}
		KCLIGHT_V_LOG("[OUT] led_stat_aboot=0x%lx", led_stat_aboot);
		if (led_stat_aboot&BOOT_LED_STAT_BL_ON) {
			wled_stat_aboot_level = OEM_BOOT_LED_STAT_BL_LEVEL(led_stat_aboot);
		} else {
			wled_stat_aboot_level = 0;
		}
		if (led_stat_aboot&BOOT_LED_STAT_BOARD_ID) {
			kclight_stat_aboot_board_id = 1;
		} else {
			kclight_stat_aboot_board_id = 0;
		}
		KCLIGHT_V_LOG("[OUT] led_stat_aboot=0x%lx wled_stat_aboot_level=%d board_id=%d",
						led_stat_aboot, wled_stat_aboot_level, kclight_stat_aboot_board_id);
	}
	return 0;
}
early_param("led_stat", kclight_set_led_stat_aboot);

int32_t lp5569_light_led_disp_set_panel(e_light_main_wled_disp disp_status, e_light_lcd_panel panel_class)
{
	KCLIGHT_V_LOG("[IN] panel_class=0x%x", panel_class);
	
	atomic_set(&g_panel_class,panel_class);

	switch( panel_class ){
	case LIGHT_LCD_PANEL0:
		KCLIGHT_V_LOG("panel class = LIGHT_LCD_PANEL0");
		break;
	case LIGHT_LCD_PANEL1:
		KCLIGHT_V_LOG("panel class = LIGHT_LCD_PANEL1");
		break;
	case LIGHT_LCD_PANEL2:
		KCLIGHT_V_LOG("panel class = LIGHT_LCD_PANEL2");
		break;
	default:
		KCLIGHT_E_LOG("unknown panel class");
		break;
	}

	return light_led_disp_set(disp_status);
}
EXPORT_SYMBOL(lp5569_light_led_disp_set_panel);

#ifndef DISABLE_DISP_DETECT

static void kclight_queue_mled_work(void)
{
	struct kclight_data *data = kclight_data;
	struct kclight_led_data *led;

	if (data) {
		led = &data->led_data[LED_TYPE_MLED];
		if (led->cdev_registered) {
			if (led->param_next.value) {
				queue_work(led->workqueue, &led->work);
			}
		}
	}
}

static atomic_t g_display_detect = ATOMIC_INIT(0);

static bool light_led_disp_enabled(void)
{
	return (atomic_read(&g_display_detect) == 1) ? true : false;
}

static int32_t light_led_disp_set(e_light_main_wled_disp disp_status)
{
	int32_t ret = 0;

	KCLIGHT_V_LOG("[IN] disp_status=[0x%x]", (uint32_t)disp_status);

	if ((atomic_read(&g_display_detect)) != 0) {
		KCLIGHT_V_LOG("already determined.");
		return ret;
	}

	switch(disp_status) {
	case LIGHT_MAIN_WLED_LCD_EN:
		KCLIGHT_N_LOG("LIGHT_MAIN_WLED_LCD_EN");
		atomic_set(&g_display_detect,1);
		kclight_queue_mled_work();
		break;
	case LIGHT_MAIN_WLED_LCD_DIS:
		KCLIGHT_N_LOG("LIGHT_MAIN_WLED_LCD_DIS");
		atomic_set(&g_display_detect,-1);
		break;
	default:
		break;
	}

	KCLIGHT_V_LOG("[OUT] ret=%d", ret);
	return ret;
}

static atomic_t g_detect_lcd_pwren = ATOMIC_INIT(0);

static bool light_lcd_power_off(void)
{
	return (atomic_read(&g_detect_lcd_pwren) == -1) ? true : false;
}

int32_t lp5569_light_led_disp_power_set(e_light_main_wled_disp disp_status)
{
	struct kclight_data *data = kclight_data;
	struct kclight_led_data *led;
	struct kclight_led_param param_next;
	int32_t ret = 0;

	KCLIGHT_V_LOG("[IN] disp_status=[0x%x]", (uint32_t)disp_status);

	switch(disp_status) {
	case LIGHT_MAIN_WLED_LCD_PWREN:
		KCLIGHT_V_LOG("LIGHT_MAIN_WLED_LCD_PWREN");
		atomic_set(&g_detect_lcd_pwren,1);
		if (light_led_disp_enabled()) {
			kclight_queue_mled_work();
		}
		break;
	case LIGHT_MAIN_WLED_LCD_PWRDIS:
		KCLIGHT_V_LOG("LIGHT_MAIN_WLED_LCD_PWRDIS");
		atomic_set(&g_detect_lcd_pwren,-1);
		if (light_led_disp_enabled()) {
			if (data) {
				led = &data->led_data[LED_TYPE_MLED];
				if (led->cdev_registered) {
	                mutex_lock(&led->param_next_lock);
	                memcpy(&param_next, &led->param_next, sizeof(param_next));
	                mutex_unlock(&led->param_next_lock);
				    kclight_ctrl_mled(led, &param_next);
					KCLIGHT_V_LOG(" prev.value=%x  next.value=%x \n", led->param_prev.value,led->param_next.value);
				}
			}
		}
		break;
	default:
		break;
	}

	KCLIGHT_V_LOG("[OUT] ret=%d", ret);
	return ret;
}
EXPORT_SYMBOL(lp5569_light_led_disp_power_set);

#else  /* DISABLE_DISP_DETECT */

static bool light_led_disp_enabled(void)
{
	return true;
}

static int32_t light_led_disp_set(e_light_main_wled_disp disp_status)
{
	KCLIGHT_N_LOG("DISABLE_DISP_DETECT");
	return 0;
}

int32_t lp5569_light_led_disp_power_set(e_light_main_wled_disp disp_status)
{
	KCLIGHT_N_LOG("invalid DISCARD_BL_LCDPOWER_OFF disp_status=0x%x",  (uint32_t)disp_status);
	return 0;
}
EXPORT_SYMBOL(lp5569_light_led_disp_power_set);

#endif  /* DISABLE_DISP_DETECT */

int32_t lp5569_light_led_disp_test_led(int onoff)
{
	int32_t ret = 0;

	KCLIGHT_N_LOG("[IN] onoff=[0x%x]", (uint32_t)onoff);

	KCLIGHT_N_LOG("[OUT] ret=%d", ret);
	return ret;
}
EXPORT_SYMBOL(lp5569_light_led_disp_test_led);

module_init(lp5569_led_init);
module_exit(lp5569_led_exit);

MODULE_AUTHOR("KYOCERA Corporation");
MODULE_DESCRIPTION("LED");
MODULE_LICENSE("GPL");
