// Driver for "NS-2101-2.4G" style 11-button LED remotes (SurpLife/Magic Home family),
// which are connectionless BLE broadcasters.
//
// A press sends one legacy advertisement repeated for up to about a second. Its 26 payload bytes
// are disguised as a "16-bit service UUID list" (AD type 0x02 or 0x03):
//   0..1   71 5A   header
//   2..3   20 D8   constant in all captures (D8 is the scramble key)
//   4              byte 25 ^ counter ^ 0x18 (0x98 while held)
//   5..7           MAC bytes 2,1,0 ^ D8 ^ counter
//   8..13          constants ^ D8 ^ counter
//   14..17 00
//   18             counter, wraps after 255 and restarts at 0 after some seconds of idle
//   19             00, or roughly the seconds held
//   20..21 D9 73   constant
//   22..23 00
//   24     07      press, 08 while held
//   25             command (button), ^ 0x7F while held
// A held button first sends a normal press. After 2 seconds the held messages follow, and the
// counter then rises about 4 times a second until release.
// Reverse engineered from one remote, so only the header, zero and 07/08 bytes are required to match.
#include "../obk_config.h"

#if ENABLE_DRIVER_BLEREMOTE

#include "../new_common.h"
#include "../new_pins.h"
#include "../new_cfg.h"
#include "../logging/logging.h"
#include "../cmnds/cmd_public.h"
#include "../quicktick.h"
#include "../hal/hal_ota.h"
#include "drv_bleRemote.h"

#if ENABLE_LED_BASIC
void apply_smart_light();
#endif

// Same press repeated within this time is ignored
#define BLEREMOTE_REPEAT_MS 3000
#define BLEREMOTE_QUEUE 8
// No held message for this long means that the button was released
#define BLEREMOTE_HOLD_TIMEOUT_MS 1200
// Most counter steps to make up for when held messages were missed
#define BLEREMOTE_HOLD_MAX_STEPS 6

// WiFi and BLE share one radio and WiFi always comes first, otherwise scanning can keep the
// device off the network and out of reach. Scanning starts only after WiFi has been up for a while.
// With WiFi down, scan in short slots so that the remote still works at times but WiFi can reconnect.
#define BLEREMOTE_WIFI_SETTLE_S 10
#define BLEREMOTE_WIFI_DOWN_GRACE_S 60
#define BLEREMOTE_WIFI_DOWN_CYCLE_S 60
#define BLEREMOTE_WIFI_DOWN_SCAN_S 20

typedef struct {
	uint8_t mac[6];
	int8_t rssi;
	bleRemoteFrame_t frame;
} bleRemoteItem_t;

typedef struct {
	uint8_t code;
	const char *name;
} bleRemoteButton_t;

static const bleRemoteButton_t g_buttons[] = {
	{ 0xC4, "Power" },
	{ 0xCC, "Light" },
	{ 0xCE, "Bright+" },
	{ 0xEB, "Bright-" },
	{ 0xCD, "100%" },
	{ 0xCF, "50%" },
	{ 0xEC, "25%" },
	{ 0xDD, "Speed-" },
	{ 0xD4, "Speed+" },
	{ 0xD1, "Mode+" },
	{ 0xD6, "Mode-" },
};

// single producer (BLE task), single consumer (quick tick)
static bleRemoteItem_t g_queue[BLEREMOTE_QUEUE];
static volatile uint8_t g_queueHead, g_queueTail;
static volatile uint32_t g_advTotal, g_advDropped;
static volatile uint8_t g_running;

static uint8_t g_boundMac[6];
static uint8_t g_bBound;
static uint8_t g_bDefaults = 1;
static int g_step = 10;
static int g_intervalMs = 100, g_windowMs = 30;
static int g_wifiUpSeconds, g_wifiDownSeconds;
static volatile uint8_t g_bParamsChanged;

// The chip temperature sensor is disturbed while the radio listens for BLE. Use the median of a second
// of samples, and if they still disagree pause scanning briefly, at most once a minute, for a clean set.
#define BLEREMOTE_TEMP_SAMPLES 40
#define BLEREMOTE_TEMP_MAX_SPREAD 5.0f
#define BLEREMOTE_TEMP_RETRY_MS 60000
#define BLEREMOTE_TEMP_PAUSE_S 4
static float g_tempSamples[BLEREMOTE_TEMP_SAMPLES];
static int g_tempCount, g_tempBatchState;
static float g_temp;
static uint8_t g_bTempValid;
static unsigned int g_tempLastTry, g_tempLastLog;
static volatile uint8_t g_tempPause; // seconds left

static uint8_t g_bHaveLast;
static uint8_t g_lastMac[6];
static bleRemoteFrame_t g_last;
static int g_lastRssi;
static unsigned int g_lastTime;
static uint32_t g_presses;

static uint8_t g_bHolding;
static uint8_t g_holdCounter, g_holdCommand;
static unsigned int g_holdTime;
static int g_ramp; // brightness percent still to be applied, signed
static uint8_t g_bRampActive, g_rampTick;

static const char *BLERemote_ButtonName(int code) {
	int i;
	for (i = 0; i < (int)(sizeof(g_buttons) / sizeof(g_buttons[0])); i++) {
		if (g_buttons[i].code == code)
			return g_buttons[i].name;
	}
	return "unknown";
}

int BLERemote_ParseAdv(const uint8_t *adv, int len, const uint8_t *mac, bleRemoteFrame_t *out) {
	int i = 0;

	while (i + 1 < len) {
		int l = adv[i];
		const uint8_t *p = adv + i + 2;

		if (l == 0 || i + 1 + l > len)
			return 0;
		if ((adv[i + 1] == 0x02 || adv[i + 1] == 0x03) && l == BLEREMOTE_PAYLOAD_LEN + 1
			&& p[0] == 0x71 && p[1] == 0x5A
			&& !(p[14] | p[15] | p[16] | p[17] | p[22] | p[23]) && (p[24] == 0x07 || p[24] == 0x08)) {
			uint8_t c = p[18];
			uint8_t k = p[3] ^ c;
			out->held = p[24] == 0x08;
			out->counter = c;
			out->command = out->held ? p[25] ^ 0x7F : p[25];
			out->scrambleOK = p[4] == (uint8_t)(p[25] ^ c ^ (out->held ? 0x98 : 0x18))
				&& p[5] == (uint8_t)(mac[2] ^ k)
				&& p[6] == (uint8_t)(mac[1] ^ k)
				&& p[7] == (uint8_t)(mac[0] ^ k);
			return 1;
		}
		i += 1 + l;
	}
	return 0;
}

void BLERemote_OnAdvertisement(const uint8_t *mac, int rssi, const uint8_t *adv, int len) {
	bleRemoteFrame_t f;
	uint8_t next;

	if (!g_running)
		return;
	g_advTotal++;
	if (!BLERemote_ParseAdv(adv, len, mac, &f))
		return;
	next = (g_queueHead + 1) % BLEREMOTE_QUEUE;
	if (next == g_queueTail) {
		g_advDropped++;
		return;
	}
	memcpy(g_queue[g_queueHead].mac, mac, 6);
	g_queue[g_queueHead].rssi = rssi;
	g_queue[g_queueHead].frame = f;
	__sync_synchronize();
	g_queueHead = next;
}

static void BLERemote_DefaultAction(int code) {
#if ENABLE_LED_BASIC
	switch (code) {
	case 0xC4: LED_ToggleEnabled(); break;
	case 0xCE: LED_AddDimmer(g_step, 0, 1); break;
	case 0xEB: LED_AddDimmer(-g_step, 0, 1); break;
	case 0xCD: LED_SetDimmer(100); break;
	case 0xCF: LED_SetDimmer(50); break;
	case 0xEC: LED_SetDimmer(25); break;
	}
#endif
}

// Ends a brightness ramp. Only this publishes the new value, to keep MQTT quiet during the ramp.
static void BLERemote_StopRamp() {
	g_ramp = 0;
#if ENABLE_LED_BASIC
	if (g_bRampActive)
		LED_SetDimmer((int)LED_GetDimmer());
#endif
	g_bRampActive = 0;
}

// Every quick tick (25 ms). Spreads the steps out so that the light changes smoothly.
static void BLERemote_RunRamp() {
	bool bReleased = !g_bHolding || (unsigned int)(g_timeMs - g_holdTime) >= BLEREMOTE_HOLD_TIMEOUT_MS;

	if (bReleased)
		g_bHolding = 0;
#if ENABLE_LED_BASIC
	if (g_ramp) {
		int dir = g_ramp > 0 ? 1 : -1;
		int cur = (int)LED_GetDimmer();

		if (g_ramp * dir <= 8 && (++g_rampTick & 1))
			return;
		if ((dir > 0 && cur >= 100) || (dir < 0 && cur <= 1)) {
			g_ramp = 0;
			return;
		}
		g_ramp -= dir;
		if (g_bRampActive) {
			LED_SetDimmerForDisplayOnly(cur + dir);
			apply_smart_light();
		}
		else {
			// also turns the light on if that is configured
			LED_SetDimmer(cur + dir);
			g_bRampActive = 1;
		}
		return;
	}
#endif
	if (bReleased && g_bRampActive)
		BLERemote_StopRamp();
}

static void BLERemote_ProcessHeld(const bleRemoteItem_t *it) {
	const bleRemoteFrame_t *f = &it->frame;
	int steps = 1;

	if (g_bHolding && g_holdCommand == f->command) {
		steps = (uint8_t)(f->counter - g_holdCounter);
		if (steps > BLEREMOTE_HOLD_MAX_STEPS)
			steps = BLEREMOTE_HOLD_MAX_STEPS;
	}
	else {
		BLERemote_StopRamp();
		ADDLOG_INFO(LOG_FEATURE_DRV, "BLERemote: button 0x%02X (%s) held, rssi %i%s",
			f->command, BLERemote_ButtonName(f->command), it->rssi, f->scrambleOK ? "" : " [check mismatch]");
	}
	g_bHolding = 1;
	g_holdCommand = f->command;
	g_holdCounter = f->counter;
	g_holdTime = g_timeMs;
	if (g_bDefaults && (f->command == 0xCE || f->command == 0xEB)) {
		int step = g_step > 1 ? g_step / 2 : 1;
		g_ramp += (f->command == 0xCE ? step : -step) * steps;
	}
}

static void BLERemote_Process(const bleRemoteItem_t *it) {
	const bleRemoteFrame_t *f = &it->frame;
	bool bRepeat = g_bHaveLast && !memcmp(g_lastMac, it->mac, 6)
		&& g_last.counter == f->counter && g_last.command == f->command
		&& (unsigned int)(g_timeMs - g_lastTime) < BLEREMOTE_REPEAT_MS;
	bool bMine = g_bBound && !memcmp(g_boundMac, it->mac, 6);

	// once bound, other people's remotes must not disturb repeat detection
	if (g_bBound && !bMine)
		return;
	if (f->held) {
		if (bMine)
			BLERemote_ProcessHeld(it);
		return;
	}

	memcpy(g_lastMac, it->mac, 6);
	g_last = *f;
	g_lastRssi = it->rssi;
	g_lastTime = g_timeMs;
	g_bHaveLast = 1;
	if (bRepeat)
		return;

	ADDLOG_INFO(LOG_FEATURE_DRV, "BLERemote: %02X%02X%02X%02X%02X%02X button 0x%02X (%s) press %u rssi %i%s%s",
		it->mac[0], it->mac[1], it->mac[2], it->mac[3], it->mac[4], it->mac[5],
		f->command, BLERemote_ButtonName(f->command), f->counter, it->rssi,
		f->scrambleOK ? "" : " [check mismatch]", bMine ? "" : " - not bound, ignored");
	if (!bMine)
		return;
	g_bHolding = 0;
	BLERemote_StopRamp();
	g_presses++;
	if (g_bDefaults)
		BLERemote_DefaultAction(f->command);
	EventHandlers_FireEvent(CMD_EVENT_BLEREMOTE, f->command);
}

static void BLERemote_SampleTemperature() {
	int st = HAL_BLEScan_GetState();
	float v, spread;
	int i;

	// a batch must not mix scanning and paused samples
	if (st != g_tempBatchState) {
		g_tempBatchState = st;
		g_tempCount = 0;
		return;
	}
	// insertion sort, so the batch is always in order
	v = HAL_BLEScan_ReadRawTemperature();
	for (i = g_tempCount; i > 0 && g_tempSamples[i - 1] > v; i--)
		g_tempSamples[i] = g_tempSamples[i - 1];
	g_tempSamples[i] = v;
	if (++g_tempCount < BLEREMOTE_TEMP_SAMPLES)
		return;
	g_tempCount = 0;

	// range of the middle half
	spread = g_tempSamples[BLEREMOTE_TEMP_SAMPLES * 3 / 4] - g_tempSamples[BLEREMOTE_TEMP_SAMPLES / 4];
	if (g_timeMs - g_tempLastLog >= BLEREMOTE_TEMP_RETRY_MS || (g_tempPause && st != 2)) {
		g_tempLastLog = g_timeMs;
		ADDLOG_INFO(LOG_FEATURE_DRV, "BLERemote: chip temp %.1f, spread %.1f, min %.1f, max %.1f, %s",
			g_tempSamples[BLEREMOTE_TEMP_SAMPLES / 2], spread, g_tempSamples[0],
			g_tempSamples[BLEREMOTE_TEMP_SAMPLES - 1], st == 2 ? "scanning" : "not scanning");
	}
	if (spread <= BLEREMOTE_TEMP_MAX_SPREAD) {
		g_temp = g_tempSamples[BLEREMOTE_TEMP_SAMPLES / 2];
		g_bTempValid = 1;
		g_tempLastTry = g_timeMs;
		g_tempPause = 0;
	}
	else if (st == 2 && !g_tempPause && g_timeMs - g_tempLastTry >= BLEREMOTE_TEMP_RETRY_MS) {
		g_tempLastTry = g_timeMs;
		g_tempPause = BLEREMOTE_TEMP_PAUSE_S;
	}
}

void BLERemote_FilterTemperature(float *temp) {
	if (g_running && g_bTempValid)
		*temp = g_temp;
}

void DRV_BLERemote_RunFrame() {
	BLERemote_SampleTemperature();
	while (g_queueTail != g_queueHead) {
		bleRemoteItem_t it;
		__sync_synchronize();
		it = g_queue[g_queueTail];
		g_queueTail = (g_queueTail + 1) % BLEREMOTE_QUEUE;
		BLERemote_Process(&it);
	}
	BLERemote_RunRamp();
}

static int BLERemote_HexNibble(char c) {
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

static commandResult_t Cmd_BLERemote_Bind(const void *context, const char *cmd, const char *args, int cmdFlags) {
	uint8_t mac[6] = { 0 };
	int n = 0;
	const char *s;

	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 1))
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	for (s = Tokenizer_GetArg(0); *s; s++) {
		int v;
		if (*s == ':' || *s == '-')
			continue;
		v = BLERemote_HexNibble(*s);
		if (v < 0 || n >= 12)
			return CMD_RES_BAD_ARGUMENT;
		mac[n / 2] = (mac[n / 2] << 4) | v;
		n++;
	}
	if (n != 12)
		return CMD_RES_BAD_ARGUMENT;
	g_bBound = 0;
	memcpy(g_boundMac, mac, 6);
	g_bHaveLast = 0;
	g_bBound = 1;
	return CMD_RES_OK;
}

static commandResult_t Cmd_BLERemote_Defaults(const void *context, const char *cmd, const char *args, int cmdFlags) {
	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 1))
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	g_bDefaults = Tokenizer_GetArgInteger(0) != 0;
	if (Tokenizer_GetArgsCount() > 1) {
		int step = Tokenizer_GetArgInteger(1);
		if (step < 1 || step > 100)
			return CMD_RES_BAD_ARGUMENT;
		g_step = step;
	}
	return CMD_RES_OK;
}

static commandResult_t Cmd_BLERemote_Scan(const void *context, const char *cmd, const char *args, int cmdFlags) {
	int interval, window;

	Tokenizer_TokenizeString(args, 0);
	if (Tokenizer_CheckArgsCountAndPrintWarning(cmd, 2))
		return CMD_RES_NOT_ENOUGH_ARGUMENTS;
	interval = Tokenizer_GetArgInteger(0);
	window = Tokenizer_GetArgInteger(1);
	// more than half of the radio time could lock the user out of the device
	if (window < 3 || interval < window * 2 || interval > 10000)
		return CMD_RES_BAD_ARGUMENT;
	g_intervalMs = interval;
	g_windowMs = window;
	g_bParamsChanged = 1; // applied in DRV_BLERemote_OnEverySecond
	return CMD_RES_OK;
}

static bool BLERemote_ShouldScan() {
	if (Main_IsOpenAccessPointMode() || OTA_GetProgress() != -1) {
		g_wifiUpSeconds = g_wifiDownSeconds = 0;
		return false;
	}
	if (Main_HasWiFiConnected()) {
		g_wifiDownSeconds = 0;
		if (g_wifiUpSeconds < BLEREMOTE_WIFI_SETTLE_S)
			g_wifiUpSeconds++;
		return g_wifiUpSeconds >= BLEREMOTE_WIFI_SETTLE_S;
	}
	g_wifiUpSeconds = 0;
	g_wifiDownSeconds++;
	return g_wifiDownSeconds > BLEREMOTE_WIFI_DOWN_GRACE_S
		&& (g_wifiDownSeconds % BLEREMOTE_WIFI_DOWN_CYCLE_S) >= BLEREMOTE_WIFI_DOWN_CYCLE_S - BLEREMOTE_WIFI_DOWN_SCAN_S;
}

void DRV_BLERemote_OnEverySecond() {
	bool bWiFiAllows = BLERemote_ShouldScan();
	bool bWant = bWiFiAllows && !g_tempPause;
	int st = HAL_BLEScan_GetState();

	if (g_tempPause)
		g_tempPause--;
	if (st == 2 && (!bWant || g_bParamsChanged)) {
		HAL_BLEScan_Stop();
		if (!bWiFiAllows)
			ADDLOG_INFO(LOG_FEATURE_DRV, "BLERemote: scan paused, WiFi has priority");
		st = HAL_BLEScan_GetState();
	}
	if (st == 0 && bWant) {
		g_bParamsChanged = 0;
		if (HAL_BLEScan_Start(g_intervalMs, g_windowMs))
			ADDLOG_ERROR(LOG_FEATURE_DRV, "BLERemote: scan start failed (%i)", HAL_BLEScan_GetState());
		else
			ADDLOG_INFO(LOG_FEATURE_DRV, "BLERemote: scanning %i of every %i ms", g_windowMs, g_intervalMs);
	}
}

// startDriver BLERemote
void DRV_BLERemote_Init() {
	g_queueTail = g_queueHead;
	g_bHaveLast = 0;
	g_bHolding = g_bRampActive = 0;
	g_ramp = 0;

	//cmddetail:{"name":"BLERemote_Bind","args":"[MAC]",
	//cmddetail:"descr":"Accept button presses only from the BLE remote with this MAC, e.g. 112233445566. Until bound, presses are only logged.",
	//cmddetail:"fn":"Cmd_BLERemote_Bind","file":"driver/drv_bleRemote.c","requires":"",
	//cmddetail:"examples":"BLERemote_Bind 112233445566"}
	CMD_RegisterCommand("BLERemote_Bind", Cmd_BLERemote_Bind, NULL);
	//cmddetail:{"name":"BLERemote_Defaults","args":"[0or1][OptionalDimmerStep]",
	//cmddetail:"descr":"Enables or disables built-in power and brightness actions. A press changes brightness by the step, holding ramps it by half the step about 4 times a second. The BLERemote event fires either way.",
	//cmddetail:"fn":"Cmd_BLERemote_Defaults","file":"driver/drv_bleRemote.c","requires":"",
	//cmddetail:"examples":"BLERemote_Defaults 1 10"}
	CMD_RegisterCommand("BLERemote_Defaults", Cmd_BLERemote_Defaults, NULL);
	//cmddetail:{"name":"BLERemote_Scan","args":"[IntervalMs][WindowMs]",
	//cmddetail:"descr":"Sets how much radio time BLE scanning takes. A larger window catches more presses but leaves less time for WiFi. The window can be at most half the interval.",
	//cmddetail:"fn":"Cmd_BLERemote_Scan","file":"driver/drv_bleRemote.c","requires":"",
	//cmddetail:"examples":"BLERemote_Scan 100 30"}
	CMD_RegisterCommand("BLERemote_Scan", Cmd_BLERemote_Scan, NULL);

	g_wifiUpSeconds = g_wifiDownSeconds = 0;
	g_tempCount = 0;
	g_tempPause = 0;
	g_bTempValid = 0;
	g_tempLastTry = g_tempLastLog = g_timeMs;
	g_running = 1;
	// scanning itself is started from DRV_BLERemote_OnEverySecond once WiFi is up
}

void DRV_BLERemote_Deinit() {
	g_running = 0;
	HAL_BLEScan_Stop();
}

void DRV_BLERemote_AppendInformationToHTTPIndexPage(http_request_t *request, int bPreState) {
	int st;

	if (bPreState)
		return;
	st = HAL_BLEScan_GetState();
	hprintf255(request, "<h5>BLE remote: %s (%i), %u adverts heard, %u presses</h5>",
		st == 2 ? "scanning" : st == 1 ? "starting" : st == 0 ? (g_tempPause ? "paused for temperature" : "paused for WiFi") : "error", st,
		(unsigned int)g_advTotal, (unsigned int)g_presses);
	if (g_bHaveLast) {
		hprintf255(request, "<h5>Last: %s (0x%02X) from %02X%02X%02X%02X%02X%02X, %i dBm%s</h5>",
			BLERemote_ButtonName(g_last.command), g_last.command,
			g_lastMac[0], g_lastMac[1], g_lastMac[2], g_lastMac[3], g_lastMac[4], g_lastMac[5],
			g_lastRssi, g_bBound ? "" : " - not bound");
	}
}

#endif
