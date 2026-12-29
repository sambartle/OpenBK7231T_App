#ifndef __DRV_BLEREMOTE_H__
#define __DRV_BLEREMOTE_H__

#include <stdint.h>
#include "../httpserver/new_http.h"

#define BLEREMOTE_PAYLOAD_LEN 26

typedef struct {
	uint8_t counter;	// increments on every press, and about 4 times a second while held
	uint8_t command;	// button code
	uint8_t held;		// 0 for a press, 1 for the messages sent while a button is held
	uint8_t scrambleOK;	// scrambled copy of MAC/counter/command agrees
} bleRemoteFrame_t;

// Pure decoder, no platform dependencies.
// adv: raw advertising data (AD structures), mac: in display order. Returns 1 if it is a remote frame.
int BLERemote_ParseAdv(const uint8_t *adv, int len, const uint8_t *mac, bleRemoteFrame_t *out);

// Called by the platform BLE scanner (from the BLE task). mac in display order.
void BLERemote_OnAdvertisement(const uint8_t *mac, int rssi, const uint8_t *adv, int len);

// Provided by the platform
int HAL_BLEScan_Start(int intervalMs, int windowMs);
void HAL_BLEScan_Stop(void);
// 0 = off, 1 = stack starting, 2 = scanning, negative = error code
int HAL_BLEScan_GetState(void);
// one unfiltered chip temperature reading
float HAL_BLEScan_ReadRawTemperature(void);

// Replaces a raw chip temperature with the filtered one while the driver is running
void BLERemote_FilterTemperature(float *temp);

void DRV_BLERemote_Init();
void DRV_BLERemote_RunFrame();
void DRV_BLERemote_OnEverySecond();
void DRV_BLERemote_Deinit();
void DRV_BLERemote_AppendInformationToHTTPIndexPage(http_request_t *request, int bPreState);

#endif
