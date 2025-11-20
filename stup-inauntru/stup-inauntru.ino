/**
   @file RAK11300_LoRaWAN_RAK12033_IIM42652_GPS.ino
   @brief  Read IMU (RAK12033) + GPS (RAK12500) data and transmit via LoRaWAN (RAK11300)
   @version 1.1
   @date 2025-11-06
**/

#include <Arduino.h>
#include "LoRaWan-Arduino.h"
#include <SPI.h>
#include "mbed.h"
#include "rtos.h"
#include "RAK12033-IIM42652.h"
#include <Wire.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>  // GPS

using namespace std::chrono_literals;
using namespace std::chrono;

// ========== LoRa Configuration ==========
bool doOTAA = true;
#define LORAWAN_DATERATE DR_0
#define LORAWAN_TX_POWER TX_POWER_5
#define JOINREQ_NBTRIALS 3
#define LORAWAN_APP_DATA_BUFF_SIZE 64
#define LORAWAN_APP_INTERVAL 10000  // 10 seconds

DeviceClass_t g_CurrentClass = CLASS_A;
LoRaMacRegion_t g_CurrentRegion = LORAMAC_REGION_EU868;
lmh_confirm g_CurrentConfirm = LMH_UNCONFIRMED_MSG;
uint8_t gAppPort = 20;

// ========== OTAA Keys ==========
uint8_t nodeDeviceEUI[8] = {0x70, 0xB3, 0xD5, 0x7E, 0xD0, 0x07, 0x42, 0xCF};
uint8_t nodeAppEUI[8]    = {0xAC, 0x1F, 0x09, 0xFF, 0xFE, 0x06, 0xF7, 0xAB};
uint8_t nodeAppKey[16]   = {0x01, 0x52, 0x89, 0x5D, 0x24, 0x14, 0x4B, 0xA3, 0x3A, 0x95, 0x0F, 0x64, 0x98, 0x8B, 0x14, 0x47};

// ========== ABP Keys (optional) ==========
uint32_t nodeDevAddr = 0x260116F8;
uint8_t nodeNwsKey[16]  = {0x7E,0xAC,0xE2,0x55,0xB8,0xA5,0xE2,0x69,0x91,0x51,0x96,0x06,0x47,0x56,0x9D,0x23};
uint8_t nodeAppsKey[16] = {0xFB,0xAC,0xB6,0x47,0xF3,0x58,0x45,0xC7,0x50,0x7D,0xBF,0x16,0x8B,0xA8,0xC1,0x7C};

static lmh_param_t g_lora_param_init = {
  LORAWAN_ADR_ON, LORAWAN_DATERATE, LORAWAN_PUBLIC_NETWORK,
  JOINREQ_NBTRIALS, LORAWAN_TX_POWER, LORAWAN_DUTYCYCLE_OFF
};

// Forward declarations
static void lorawan_has_joined_handler(void);
static void lorawan_join_failed_handler(void);
static void lorawan_rx_handler(lmh_app_data_t *app_data);
static void lorawan_confirm_class_handler(DeviceClass_t Class);
void lorawan_unconf_finished(void);
void lorawan_conf_finished(bool result);
void send_lora_frame(void);
void tx_lora_periodic_handler(void);

// Callback structure
static lmh_callback_t g_lora_callbacks = {
  BoardGetBatteryLevel, BoardGetUniqueId, BoardGetRandomSeed,
  lorawan_rx_handler, lorawan_has_joined_handler,
  lorawan_confirm_class_handler, lorawan_join_failed_handler,
  lorawan_unconf_finished, lorawan_conf_finished
};

// Buffers and timers
static uint8_t m_lora_app_data_buffer[LORAWAN_APP_DATA_BUFF_SIZE];
static lmh_app_data_t m_lora_app_data = {m_lora_app_data_buffer, 0, 0, 0, 0};
mbed::Ticker appTimer;
bool send_now = false;
static uint32_t count = 0;
static uint32_t count_fail = 0;

// ========== Sensors ==========
IIM42652 IMU;
SFE_UBLOX_GNSS g_myGNSS;
long g_lastTime = 0;

// ========== Setup ==========
void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  while (!Serial && millis() < 5000) delay(100);

  Serial.println("=====================================");
  Serial.println("RAK11300 + RAK12033 IMU + RAK12500 GPS");
  Serial.println("=====================================");

  Wire.begin();

  // --- IMU init ---
  if (!IMU.begin()) {
    Serial.println("IIM-42652 not connected!");
    while (1) delay(1000);
  }
  Serial.println("IIM-42652 connected successfully.");

  // --- GPS init ---
  pinMode(WB_IO2, OUTPUT);
  digitalWrite(WB_IO2, 0);
  delay(1000);
  digitalWrite(WB_IO2, 1);
  delay(1000);

  if (g_myGNSS.begin() == false) {
    Serial.println(F("u-blox GNSS not detected. Check wiring."));
    while (1) delay(1000);
  }

  g_myGNSS.setI2COutput(COM_TYPE_UBX);
  g_myGNSS.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT);
  Serial.println("GPS ZOE-M8Q initialized.");

  // --- LoRa ---
  lora_rak11300_init();

  if (doOTAA) {
    Serial.println("LoRa Mode: OTAA");
    lmh_setDevEui(nodeDeviceEUI);
    lmh_setAppEui(nodeAppEUI);
    lmh_setAppKey(nodeAppKey);
  } else {
    Serial.println("LoRa Mode: ABP");
    lmh_setNwkSKey(nodeNwsKey);
    lmh_setAppSKey(nodeAppsKey);
    lmh_setDevAddr(nodeDevAddr);
  }

  uint32_t err_code = lmh_init(&g_lora_callbacks, g_lora_param_init, doOTAA, g_CurrentClass, g_CurrentRegion);
  if (err_code != 0) {
    Serial.printf("lmh_init failed - %d\n", err_code);
    return;
  }

  lmh_join();
}

// ========== Loop ==========
void loop()
{
  if (send_now) {
    send_now = false;
    send_lora_frame();
  }
}

// ========== LoRa Handlers ==========
void lorawan_has_joined_handler(void)
{
  Serial.println("Network Joined!");
  lmh_class_request(g_CurrentClass);
  delay(1000);
  appTimer.attach(tx_lora_periodic_handler, (std::chrono::microseconds)(LORAWAN_APP_INTERVAL * 1000));
}

static void lorawan_join_failed_handler(void)
{
  Serial.println("OTAA join failed. Check EUIs/Keys and gateway coverage.");
}

void lorawan_rx_handler(lmh_app_data_t *app_data)
{
  Serial.printf("Received LoRa Packet on port %d, size:%d, rssi:%d, snr:%d\n",
                app_data->port, app_data->buffsize, app_data->rssi, app_data->snr);
}

void lorawan_confirm_class_handler(DeviceClass_t Class)
{
  Serial.printf("Switched to class %c\n", "ABC"[Class]);
}

void lorawan_unconf_finished(void)
{
  Serial.println("TX finished (unconfirmed).");
}

void lorawan_conf_finished(bool result)
{
  Serial.printf("Confirmed TX %s\n", result ? "success" : "failed");
}

// ========== Sensor + LoRa TX ==========
void send_lora_frame(void)
{
  if (lmh_join_status_get() != LMH_SET) return;

  // --- IMU ---
  IIM42652_axis_t accel_data, gyro_data;
  float temp;
  IMU.ex_idle();
  IMU.accelerometer_enable();
  IMU.gyroscope_enable();
  IMU.temperature_enable();
  delay(100);
  IMU.get_accel_data(&accel_data);
  IMU.get_gyro_data(&gyro_data);
  IMU.get_temperature(&temp);
  IMU.accelerometer_disable();
  IMU.gyroscope_disable();
  IMU.temperature_disable();
  IMU.idle();

  float acc_x = accel_data.x / 2048.0;
  float acc_y = accel_data.y / 2048.0;
  float acc_z = accel_data.z / 2048.0;
  float gyro_x = gyro_data.x / 16.4;
  float gyro_y = gyro_data.y / 16.4;
  float gyro_z = gyro_data.z / 16.4;

  Serial.println("---- IMU ----");
  Serial.printf("Accel[g]: X=%.3f Y=%.3f Z=%.3f\n", acc_x, acc_y, acc_z);
  Serial.printf("Gyro[dps]: X=%.3f Y=%.3f Z=%.3f\n", gyro_x, gyro_y, gyro_z);
  Serial.printf("Temp: %.2f°C\n", temp);

  // --- GPS ---
  long latitude = g_myGNSS.getLatitude();
  long longitude = g_myGNSS.getLongitude();
  long altitude = g_myGNSS.getAltitude();
  long speed = g_myGNSS.getGroundSpeed();
  long heading = g_myGNSS.getHeading();
  byte SIV = g_myGNSS.getSIV();

  Serial.println("---- GPS ----");
  Serial.printf("Lat: %ld Long: %ld Alt: %ld Spd: %ld Head: %ld SIV: %d\n",
                latitude, longitude, altitude, speed, heading, SIV);
  Serial.print("Google Maps: https://www.google.com/maps?q=");
  Serial.print(latitude / 10000000.0, 7);
  Serial.print(",");
  Serial.println(longitude / 10000000.0, 7);

  // --- Pack LoRa Payload ---
  uint8_t i = 0;
  int16_t ax = acc_x * 1000 + 5000;
  int16_t ay = acc_y * 1000 + 5000;
  int16_t az = acc_z * 1000 + 5000;
  int16_t gx = gyro_x * 1000 + 5000;
  int16_t gy = gyro_y * 1000 + 5000;
  int16_t gz = gyro_z * 1000 + 5000;
  uint16_t t = (uint16_t)(temp * 100 + 0.5 + 2500);

  m_lora_app_data.buffer[i++] = ax >> 8; m_lora_app_data.buffer[i++] = ax;
  m_lora_app_data.buffer[i++] = ay >> 8; m_lora_app_data.buffer[i++] = ay;
  m_lora_app_data.buffer[i++] = az >> 8; m_lora_app_data.buffer[i++] = az;
  m_lora_app_data.buffer[i++] = gx >> 8; m_lora_app_data.buffer[i++] = gx;
  m_lora_app_data.buffer[i++] = gy >> 8; m_lora_app_data.buffer[i++] = gy;
  m_lora_app_data.buffer[i++] = gz >> 8; m_lora_app_data.buffer[i++] = gz;
  m_lora_app_data.buffer[i++] = t >> 8;  m_lora_app_data.buffer[i++] = t;

  // GPS – scaled down to fit within remaining payload bytes
  int32_t lat_enc = latitude / 100;    // reduce precision
  int32_t lon_enc = longitude / 100;
  m_lora_app_data.buffer[i++] = (lat_enc >> 24) & 0xFF;
  m_lora_app_data.buffer[i++] = (lat_enc >> 16) & 0xFF;
  m_lora_app_data.buffer[i++] = (lat_enc >> 8) & 0xFF;
  m_lora_app_data.buffer[i++] = lat_enc & 0xFF;
  m_lora_app_data.buffer[i++] = (lon_enc >> 24) & 0xFF;
  m_lora_app_data.buffer[i++] = (lon_enc >> 16) & 0xFF;
  m_lora_app_data.buffer[i++] = (lon_enc >> 8) & 0xFF;
  m_lora_app_data.buffer[i++] = lon_enc & 0xFF;

  m_lora_app_data.buffsize = i;
  m_lora_app_data.port = gAppPort;

  lmh_error_status error = lmh_send(&m_lora_app_data, g_CurrentConfirm);
  if (error == LMH_SUCCESS) {
    count++;
    Serial.printf("LoRa frame sent successfully (%lu)\n\n", count);
  } else {
    count_fail++;
    Serial.printf("LoRa send failed (%lu)\n\n", count_fail);
  }
}

// ========== Timer ==========
void tx_lora_periodic_handler(void)
{
  appTimer.attach(tx_lora_periodic_handler, (std::chrono::microseconds)(LORAWAN_APP_INTERVAL * 1000));
  send_now = true;
}
