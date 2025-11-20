/**
 * @file RAK4630_BME680_OTAA_TX.ino
 * @brief Reads BME680 and sends data periodically over LoRaWAN using OTAA
 */

#include <Arduino.h>
#include <LoRaWan-RAK4630.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME680.h>

// ---------- Board LED ----------
#ifndef LED_BUILTIN
#define LED_BUILTIN 35
#endif
#ifndef LED_BUILTIN2
#define LED_BUILTIN2 36
#endif

// ---------- LoRa Parameters ----------
bool doOTAA = true;
#define SCHED_MAX_EVENT_DATA_SIZE APP_TIMER_SCHED_EVENT_DATA_SIZE
#define SCHED_QUEUE_SIZE 60
#define LORAWAN_DATERATE DR_0
#define LORAWAN_TX_POWER TX_POWER_5
#define JOINREQ_NBTRIALS 3
#define LORAWAN_APP_INTERVAL 30000 // 30s interval

DeviceClass_t g_CurrentClass = CLASS_A;
LoRaMacRegion_t g_CurrentRegion = LORAMAC_REGION_EU868;
lmh_confirm g_CurrentConfirm = LMH_UNCONFIRMED_MSG;
uint8_t gAppPort = 10;

static lmh_param_t g_lora_param_init = {
  LORAWAN_ADR_ON,
  LORAWAN_DATERATE,
  LORAWAN_PUBLIC_NETWORK,
  JOINREQ_NBTRIALS,
  LORAWAN_TX_POWER,
  LORAWAN_DUTYCYCLE_OFF
};

// ---------- OTAA Keys (MSB) ----------
uint8_t nodeDeviceEUI[8] = {0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x42, 0xCA};
uint8_t nodeAppEUI[8]    = {0xD2, 0xBE, 0x81, 0xCF, 0xA5, 0xE9, 0xA1, 0x21};
uint8_t nodeAppKey[16]   = {0x7F, 0x15, 0x8C, 0x53, 0x2E, 0x28, 0x97, 0xC6, 0x40, 0xD4, 0x44, 0x23, 0x7A, 0xA9, 0xC2, 0xAA};

// ---------- Data Buffers ----------
#define LORAWAN_APP_DATA_BUFF_SIZE 64
static uint8_t m_lora_app_data_buffer[LORAWAN_APP_DATA_BUFF_SIZE];
static lmh_app_data_t m_lora_app_data = {m_lora_app_data_buffer, 0, 0, 0, 0};

TimerEvent_t appTimer;
static uint32_t count = 0;
static uint32_t count_fail = 0;

// ---------- BME680 ----------
Adafruit_BME680 bme;
#define SEALEVELPRESSURE_HPA (1010.0)

// ---------- Forward Declarations ----------
static void lorawan_has_joined_handler(void);
static void lorawan_join_failed_handler(void);
static void lorawan_rx_handler(lmh_app_data_t *app_data);
static void lorawan_confirm_class_handler(DeviceClass_t Class);
static void tx_lora_periodic_handler(void);
static void send_lora_frame(void);
static uint32_t timers_init(void);

static lmh_callback_t g_lora_callbacks = {
  BoardGetBatteryLevel,
  BoardGetUniqueId,
  BoardGetRandomSeed,
  lorawan_rx_handler,
  lorawan_has_joined_handler,
  lorawan_confirm_class_handler,
  lorawan_join_failed_handler
};

// ---------- Payload Builder ----------
void buildPayload(float tempC, float hum, float press, float gas) {
  uint8_t i = 0;
  int16_t temp = (int16_t)(tempC * 100);
  int16_t humi = (int16_t)(hum * 100);
  uint32_t pres = (uint32_t)(press);
  uint32_t gasr = (uint32_t)(gas);

  m_lora_app_data.buffer[i++] = 0x01; // temp
  m_lora_app_data.buffer[i++] = temp >> 8;
  m_lora_app_data.buffer[i++] = temp;

  m_lora_app_data.buffer[i++] = 0x02; // hum
  m_lora_app_data.buffer[i++] = humi >> 8;
  m_lora_app_data.buffer[i++] = humi;

  m_lora_app_data.buffer[i++] = 0x03; // press
  m_lora_app_data.buffer[i++] = (pres >> 16) & 0xFF;
  m_lora_app_data.buffer[i++] = (pres >> 8) & 0xFF;
  m_lora_app_data.buffer[i++] = pres & 0xFF;

  m_lora_app_data.buffer[i++] = 0x04; // gas
  m_lora_app_data.buffer[i++] = (gasr >> 16) & 0xFF;
  m_lora_app_data.buffer[i++] = (gasr >> 8) & 0xFF;
  m_lora_app_data.buffer[i++] = gasr & 0xFF;

  m_lora_app_data.buffsize = i;
  m_lora_app_data.port = gAppPort;
}

// ---------- Setup ----------
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  time_t timeout = millis();
  while (!Serial && (millis() - timeout < 5000)) delay(100);

  Serial.println("=====================================");
  Serial.println("RAK4630 LoRaWAN BME680 OTAA Sender");
  Serial.println("Region: EU868");
  Serial.println("=====================================");

  // Initialize LoRa
  lora_rak4630_init();

  // Initialize sensor
  Wire.begin();
  if (!bme.begin(0x76)) {
    Serial.println("BME680 not found!");
    while (1) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(300);
    }
  }
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);

  // Timer init
  if (timers_init() != 0) {
    Serial.println("Timer init failed!");
    return;
  }

  // OTAA setup
  lmh_setDevEui(nodeDeviceEUI);
  lmh_setAppEui(nodeAppEUI);
  lmh_setAppKey(nodeAppKey);

  // LoRaWAN init
  uint32_t err_code = lmh_init(&g_lora_callbacks, g_lora_param_init, doOTAA, g_CurrentClass, g_CurrentRegion);
  if (err_code != 0) {
    Serial.printf("lmh_init failed - %d\n", err_code);
    return;
  }

  // Join
  Serial.println("[LoRaWAN] Joining...");
  lmh_join();
}

// ---------- Main Loop ----------
void loop() {
  // Nothing here — everything runs on timer
}

// ---------- LoRa Handlers ----------
void lorawan_has_joined_handler(void) {
  Serial.println("[LoRaWAN] OTAA joined!");
  lmh_class_request(g_CurrentClass);
  delay(1000);
  TimerSetValue(&appTimer, LORAWAN_APP_INTERVAL);
  TimerStart(&appTimer);
}

void lorawan_join_failed_handler(void) {
  Serial.println("OTAA join failed! Check keys or gateway range.");
}

void lorawan_confirm_class_handler(DeviceClass_t Class) {
  Serial.printf("Switched to class %c\n", "ABC"[Class]);
}

void lorawan_rx_handler(lmh_app_data_t *app_data) {
  Serial.printf("[LoRaWAN RX] Port %d, Size %d, RSSI %d, SNR %d\n",
                app_data->port, app_data->buffsize, app_data->rssi, app_data->snr);
}

// ---------- TX Cycle ----------
void tx_lora_periodic_handler(void) {
  TimerSetValue(&appTimer, LORAWAN_APP_INTERVAL);
  TimerStart(&appTimer);
  send_lora_frame();
}

void send_lora_frame(void) {
  if (lmh_join_status_get() != LMH_SET) return;

  if (!bme.performReading()) {
    Serial.println("BME680 read failed!");
    return;
  }

  buildPayload(bme.temperature, bme.humidity, bme.pressure, bme.gas_resistance);

  lmh_error_status error = lmh_send(&m_lora_app_data, g_CurrentConfirm);
  if (error == LMH_SUCCESS) {
    count++;
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    Serial.printf("[LoRaWAN] TX OK (%d)\n", count);
  } else {
    count_fail++;
    Serial.printf("[LoRaWAN] TX FAIL (%d)\n", count_fail);
  }
}

// ---------- Timer Init ----------
uint32_t timers_init(void) {
  TimerInit(&appTimer, tx_lora_periodic_handler);
  return 0;
}
