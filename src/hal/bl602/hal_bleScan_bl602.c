#include "../../obk_config.h"

#if PLATFORM_BL602 && !PLATFORM_BL_NEW && ENABLE_DRIVER_BLEREMOTE

// Passive, scan-only use of the Bouffalo BLE controller and host stack.
#include <FreeRTOS.h>
#include <task.h>
#include <hosal_adc.h>
#include <string.h>
#include <ble_lib_api.h>
#include <hci_driver.h>
#include <bluetooth.h>
#include "../../logging/logging.h"
#include "../../driver/drv_bleRemote.h"

// not declared in any SDK header
extern int hci_driver_init(void);

static volatile int g_state;
static bool g_stackStarted;
static volatile bool g_stackReady, g_wanted;
static struct bt_le_scan_param g_param;

static void scan_cb(const bt_addr_le_t *addr, s8_t rssi, u8_t adv_type, struct net_buf_simple *buf)
{
	uint8_t mac[6];
	int i;

	for (i = 0; i < 6; i++)
		mac[i] = addr->a.val[5 - i];
	BLERemote_OnAdvertisement(mac, rssi, buf->data, buf->len);
}

static int start_scan(void)
{
	int err = bt_le_scan_start(&g_param, scan_cb);

	g_state = err ? (err > 0 ? -err : err) : 2;
	return err;
}

static void ready_cb(int err)
{
	if (err) {
		g_state = err > 0 ? -err : err;
		return;
	}
	g_stackReady = true;
	if (g_wanted)
		start_scan();
	else
		g_state = 0;
}

int HAL_BLEScan_Start(int intervalMs, int windowMs)
{
	int err;

	g_param.type = BT_LE_SCAN_TYPE_PASSIVE;
	g_param.filter_dup = 0;
	g_param.interval = intervalMs * 8 / 5; // 0.625 ms units
	g_param.window = windowMs * 8 / 5;
	g_wanted = true;

	if (g_stackReady)
		return g_state == 2 ? 0 : start_scan();
	if (g_stackStarted)
		return g_state < 0 ? g_state : 0;

	// The stack is brought up once and only on demand: a device that never starts the driver never touches BLE
	g_stackStarted = true;
	g_state = 1;
	ADDLOG_INFO(LOG_FEATURE_DRV, "BLE start, free heap %i", (int)xPortGetFreeHeapSize());
	ble_controller_init(configMAX_PRIORITIES - 1);
	err = hci_driver_init();
	if (!err)
		err = bt_enable(ready_cb);
	if (err)
		g_state = err > 0 ? -err : err;
	ADDLOG_INFO(LOG_FEATURE_DRV, "BLE start result %i, free heap %i", err, (int)xPortGetFreeHeapSize());
	return err;
}

void HAL_BLEScan_Stop(void)
{
	g_wanted = false;
	if (g_state == 2) {
		bt_le_scan_stop();
		g_state = 0;
	}
}

float HAL_BLEScan_ReadRawTemperature(void)
{
	return hosal_adc_tsen_value_get_f(hosal_adc_device_get());
}

int HAL_BLEScan_GetState(void)
{
	return g_state;
}

#endif
