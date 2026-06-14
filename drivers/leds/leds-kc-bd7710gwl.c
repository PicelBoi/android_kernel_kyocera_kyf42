/*
 * This software is contributed or developed by KYOCERA Corporation.
 * (C) 2021 KYOCERA Corporation
 */
/*
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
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

#define KCLIGHT_DRV_NAME "BD7710GWL_KC"

struct fled_data {
	struct i2c_client			*client;
	struct led_classdev			cdev;
	struct mutex				fled_lock;
	int							reset_gpio;
	int							strb0_gpio;
	int							strb1_gpio;
	int							state;
};

#define I2C_RETRIES_NUM				(5)
#define KCLIGHT_I2C_WRITE_MSG_NUM	(1)
#define KCLIGHT_WRITE_BUF_LEN		(2)

#define TORCH_BRIGHTNESS_LEVEL_MAX	3

static uint8_t fled_reg_torch_level[TORCH_BRIGHTNESS_LEVEL_MAX] =
{
	0x08,	//level 1
	0x10,	//level 2
	0x18,	//level 3
};

struct kclight_reg_write_info {
	uint8_t	reg;
	uint8_t	val;
};

static struct kclight_reg_write_info fled_reg_torchmode[] =
{
	{0x00,	0x18},
	{0x05,	0x21},
	{0x02,	0x40},
};
#define FLED_REG_TORCHMODE_SIZE sizeof(fled_reg_torchmode)/sizeof(struct kclight_reg_write_info)

static struct kclight_reg_write_info fled_reg_flashmode[] =
{
	{0x05,	0x25},
	{0x02,	0x90},
};
#define FLED_REG_FLASHMODE_SIZE sizeof(fled_reg_flashmode)/sizeof(struct kclight_reg_write_info)

static struct kclight_reg_write_info fled_reg_offmode[] =
{
	{0x05,	0x00},
	{0x02,	0x00},
};
#define FLED_REG_OFFMODE_SIZE sizeof(fled_reg_offmode)/sizeof(struct kclight_reg_write_info)

/****************************************************************************
 * DEBUG MACROS
 ***************************************************************************/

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

static int debug_enable_led = 1;
#define LEDS_DRV_DEBUG(format, args...) do { \
	if (debug_enable_led) {	\
		pr_err(format, ##args);\
	} \
} while (0)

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

static void fled_off(struct fled_data *data)
{
	struct kclight_reg_write_info *reg_data;
	int size;
	int i;

	KCLIGHT_D_LOG("[IN]");

	gpio_set_value(data->strb1_gpio, 1);

	reg_data = fled_reg_offmode;
	size = FLED_REG_OFFMODE_SIZE;

	for (i=0; i<size; i++) {
		kclight_i2c_write(data->client, reg_data->reg, reg_data->val);
		reg_data++;
	}

	gpio_set_value(data->strb0_gpio, 0);
	gpio_set_value(data->strb1_gpio, 0);

	usleep_range(100, 200);
	gpio_set_value(data->reset_gpio, 0);
}

static void fled_on_flash(struct fled_data *data)
{
	struct kclight_reg_write_info *reg_data;
	int size;
	int i;

	KCLIGHT_D_LOG("[IN]");

	gpio_set_value(data->reset_gpio, 1);
	usleep_range(100, 200);

	gpio_set_value(data->strb1_gpio, 1);
	usleep_range(100, 200);

	reg_data = fled_reg_flashmode;
	size = FLED_REG_FLASHMODE_SIZE;

	for (i=0; i<size; i++) {
		kclight_i2c_write(data->client, reg_data->reg, reg_data->val);
		reg_data++;
	}

	gpio_set_value(data->strb1_gpio, 0);
	gpio_set_value(data->strb0_gpio, 1);
}

static void fled_on_torch(struct fled_data *data, int level)
{
	struct kclight_reg_write_info *reg_data;
	int size;
	int i;

	KCLIGHT_D_LOG("[IN]");

	if (!level) {
		pr_err("[KCDIDP] %s: level=0\n", __func__);
		return;
	}

	if (level > TORCH_BRIGHTNESS_LEVEL_MAX) {
		level = TORCH_BRIGHTNESS_LEVEL_MAX;
	}

	reg_data = fled_reg_torchmode;
	size = FLED_REG_TORCHMODE_SIZE;

	if (level) {
		if (reg_data->reg == 0x00) {
			reg_data->val = fled_reg_torch_level[level-1];
		} else {
			pr_err("[KCDIDP] %s: addr error\n", __func__);
		}
	}

	gpio_set_value(data->reset_gpio, 1);
	usleep_range(100, 200);

	gpio_set_value(data->strb1_gpio, 1);
	usleep_range(100, 200);

	for (i=0; i<size; i++) {
		kclight_i2c_write(data->client, reg_data->reg, reg_data->val);
		reg_data++;
	}

	gpio_set_value(data->strb0_gpio, 1);
}


static void led_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct fled_data *data =
		container_of(cdev, struct fled_data, cdev);
	struct kclight_reg_write_info *reg_data;
	int size;
	int i;
	int ret;
	int strb1_ctrl = 0;

	KCLIGHT_D_LOG("[IN] name=%s value=0x%08x", cdev->name, value);

	mutex_lock(&data->fled_lock);

	if (data->state) {
		fled_off(data);
	}

	if ((value > 0)&&(value <= TORCH_BRIGHTNESS_LEVEL_MAX)) {
		fled_on_torch(data, value);
	} else if (value == 0x10) {
		fled_on_flash(data);
	}

	data->state = value;

	mutex_unlock(&data->fled_lock);

	KCLIGHT_D_LOG("[OUT]");
}

static enum led_brightness led_get(struct led_classdev *cdev)
{
	int32_t lret = 0;
	struct fled_data *data =
		container_of(cdev, struct fled_data, cdev);

	KCLIGHT_D_LOG("[IN] name=%s", cdev->name);

	lret = data->cdev.brightness;

	KCLIGHT_D_LOG("[OUT] lret=0x%08x", lret);

	return lret;
}

static int bd7710gwl_led_probe(struct i2c_client *client,
				   const struct i2c_device_id *id)
{
	struct i2c_adapter *adapter = to_i2c_adapter(client->dev.parent);
	struct device_node *node;
	struct device_node *temp;
	struct fled_data *data;
	int ret;

	KCLIGHT_V_LOG("[IN] client=0x%p", client);

	if (!i2c_check_functionality(adapter, I2C_FUNC_SMBUS_BYTE)) {
		ret = -EIO;
		KCLIGHT_E_LOG("fail i2c_check_functionality");
		goto exit;
	}

	node = client->dev.of_node;
	if (node == NULL){
		KCLIGHT_E_LOG("client->dev.of_node == null");
		ret = -ENODEV;
		goto exit;
	}

	data = kzalloc(sizeof(struct fled_data), GFP_KERNEL);
	if (!data) {
		KCLIGHT_E_LOG("Failed kzalloc");
		ret = -ENOMEM;
		goto exit;
	}

	mutex_init(&data->fled_lock);
	data->client = client;
	i2c_set_clientdata(client, data);

	data->cdev.name			  = "mobilelightinfo";
	data->cdev.brightness_set = led_set;
	data->cdev.brightness_get = led_get;
	data->cdev.brightness     = 0;
	data->cdev.max_brightness = 0xffffffff;

	ret = led_classdev_register(&client->dev, &data->cdev);
	if (ret < 0) {
		KCLIGHT_E_LOG("unable to register led %s", data->cdev.name);
		goto fail_led_classdev_register;
	}

	data->reset_gpio = of_get_named_gpio(client->dev.of_node, "kc,reset-gpio", 0);
	if (!gpio_is_valid(data->reset_gpio)) {
		KCLIGHT_E_LOG("No valid RESET GPIO specified %d", data->reset_gpio);
		ret = -ENODEV;
		goto fail_fled_get_gpio;
	}

	data->strb0_gpio = of_get_named_gpio(client->dev.of_node, "kc,strb0-gpio", 0);
	if (!gpio_is_valid(data->strb0_gpio)) {
		KCLIGHT_E_LOG("No valid STRB0 GPIO specified %d", data->strb0_gpio);
		ret = -ENODEV;
		goto fail_fled_get_gpio;
	}

	data->strb1_gpio = of_get_named_gpio(client->dev.of_node, "kc,strb1-gpio", 0);
	if (!gpio_is_valid(data->strb1_gpio)) {
		KCLIGHT_E_LOG("No valid STRB1 GPIO specified %d", data->strb1_gpio);
		ret = -ENODEV;
		goto fail_fled_get_gpio;
	}

	ret = gpio_request(data->reset_gpio, KCLIGHT_DRV_NAME);
	if (ret < 0) {
		KCLIGHT_E_LOG("failed to request GPIO=%d, ret=%d",
				data->reset_gpio, ret);
		goto fail_fled_req_reset_gpio;
	}

	ret = gpio_request(data->strb0_gpio, KCLIGHT_DRV_NAME);
	if (ret < 0) {
		KCLIGHT_E_LOG("failed to request GPIO=%d, ret=%d",
				data->strb0_gpio, ret);
		goto fail_fled_req_strb0_gpio;
	}

	ret = gpio_request(data->strb1_gpio, KCLIGHT_DRV_NAME);
	if (ret < 0) {
		KCLIGHT_E_LOG("failed to request GPIO=%d, ret=%d",
				data->strb1_gpio, ret);
		goto fail_fled_req_strb1_gpio;
	}

	gpio_set_value(data->reset_gpio, 0);
	gpio_set_value(data->strb0_gpio, 0);
	gpio_set_value(data->strb1_gpio, 0);

	data->state = 0;

	KCLIGHT_V_LOG("[OUT]");

	return 0;

fail_fled_req_strb1_gpio:
	gpio_free(data->strb0_gpio);
fail_fled_req_strb0_gpio:
	gpio_free(data->reset_gpio);
fail_fled_req_reset_gpio:
fail_fled_get_gpio:
fail_led_classdev_register:
	mutex_destroy(&data->fled_lock);
	kfree(data);

exit:
	KCLIGHT_E_LOG("[OUT] ret=%d", ret);
	return ret;
}

static int bd7710gwl_led_remove(struct i2c_client *client)
{
	struct fled_data *data = i2c_get_clientdata(client);
	int i;

	KCLIGHT_V_LOG("[IN]");

	gpio_set_value(data->reset_gpio, 0);
	usleep_range(3000, 4000);
	gpio_free(data->reset_gpio);

	i2c_set_clientdata(client, NULL);
	mutex_destroy(&data->fled_lock);

	KCLIGHT_V_LOG("[OUT]");

	return 0;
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


static struct i2c_driver bd7710gwl_led_driver = {
	.driver = {
		.name   = KCLIGHT_DRV_NAME,
		.owner  = THIS_MODULE,
		.of_match_table = kclight_match_table,
	},
	.probe  = bd7710gwl_led_probe,
	.remove = bd7710gwl_led_remove,
	.id_table = kclight_id,
};

static int __init bd7710gwl_led_init(void)
{
	int32_t rc = 0;

	KCLIGHT_V_LOG("[IN]");

	rc = i2c_add_driver(&bd7710gwl_led_driver);
	if (rc != 0) {
		KCLIGHT_E_LOG("can't add i2c driver");
		rc = -ENOTSUPP;
		return rc;
	}

	KCLIGHT_V_LOG("[OUT]");

	return 0;
}

static void __exit bd7710gwl_led_exit(void)
{
	KCLIGHT_V_LOG("[IN]");

	i2c_del_driver(&bd7710gwl_led_driver);

	KCLIGHT_V_LOG("[OUT]");
}

module_init(bd7710gwl_led_init);
module_exit(bd7710gwl_led_exit);

MODULE_AUTHOR("Kyocera Inc.");
MODULE_DESCRIPTION("KC LED driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("leds-bd7710gwlkc");
