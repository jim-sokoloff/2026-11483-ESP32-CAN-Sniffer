#include <Arduino.h>
#include <driver/twai.h>
#include "CAN-utilization.h"

#define CAN_TX GPIO_NUM_22
#define CAN_RX GPIO_NUM_21

CanUtil g_canUtil;

void setup() {
  Serial.begin(115200);

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX, CAN_RX, TWAI_MODE_NORMAL);

  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("Driver install failed");
    while (1);
  }

  if (twai_start() != ESP_OK) {
    Serial.println("Driver start failed");
    while (1);
  }

  Serial.println("CAN sniffer started");
}

static uint32_t frcTeamArbId(uint8_t deviceNumber, uint16_t apiId) {
  const uint32_t deviceType   = 10; // Miscellaneous  :contentReference[oaicite:4]{index=4}
  const uint32_t manufacturer = 8;  // Team Use       :contentReference[oaicite:5]{index=5}
  return (deviceType << 24) |
         (manufacturer << 16) |
         ((uint32_t)(apiId & 0x3FF) << 6) |
         (deviceNumber & 0x3F);
}

void send_CAN_data() {
  static int sizeIndex = 0;
  // Cycle through 5,6,7,8 bytes
  int lengths[] = {5, 6, 7, 8};
  int len = lengths[sizeIndex];
  sizeIndex = (sizeIndex + 1) % 4;

  twai_message_t message = {};
  message.identifier = frcTeamArbId(61, 11);
  message.extd = 1;   // standard 11-bit ID
  message.rtr = 0;    // data frame
  message.data_length_code = len;

  // Fill with simple incrementing test pattern
  for (int i = 0; i < len; i++) {
    message.data[i] = i + 1;
  }

  if (twai_transmit(&message, pdMS_TO_TICKS(100)) == ESP_OK) {
    Serial.printf("Sent frame with %d bytes\n", len);
  } else {
    Serial.println("Transmit failed");
  }
}

void loop() {
  twai_message_t message;
  static uint32_t lastSend = 0;

  if (millis() - lastSend >= 1000) {
    lastSend = millis();
    send_CAN_data();
  }
  if (twai_receive(&message, pdMS_TO_TICKS(1000)) == ESP_OK) {
    uint8_t FRC_ID = message.identifier & 0x3f;
    if ((FRC_ID != 0) && (FRC_ID != 23) && (FRC_ID != 55) && (FRC_ID != 10) && (FRC_ID != 11)) {
      Serial.print("FRC_ID: ");
      Serial.print(FRC_ID);
      Serial.print(" ID: 0x");
      Serial.print(message.identifier, HEX);
      Serial.print(message.extd ? " EXT " : " STD ");
      Serial.print("DLC: ");
      Serial.print(message.data_length_code);
      Serial.print(" Data: ");

      for (int i = 0; i < message.data_length_code; i++) {
        if (message.data[i] < 0x10) Serial.print("0");
        Serial.print(message.data[i], HEX);
        Serial.print(" ");
      }
      Serial.println();
    }
    g_canUtil.on_frame(message);
  }
  float util;
  if (g_canUtil.poll(util)) {
    Serial.printf("CAN util (est): %.1f%%\n", util);
  }
}
