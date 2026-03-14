#include <Arduino.h>
#include <driver/twai.h>

struct CanUtil {
  // Configuration
  uint32_t bitrate_bps = 1000000;     // FRC CAN is 1,000,000 bps
  uint32_t window_ms   = 500;         // utilization window
  float stuffing_factor = 1.20f;      // typical average; tune 1.15–1.25

  // Accumulators
  uint64_t window_bits = 0;
  uint32_t window_start_ms = 0;

  void begin(uint32_t bitrate, uint32_t window, float stuff = 1.20f) {
    bitrate_bps = bitrate;
    window_ms = window;
    stuffing_factor = stuff;
    window_bits = 0;
    window_start_ms = millis();
  }

  // Estimate bits for a classic CAN 2.0 frame on the wire (incl. IFS).
  // This is base bits (no stuffing) * stuffing_factor.
  uint32_t estimate_bits(const twai_message_t &m) const {
    const bool ext = m.extd;
    const bool rtr = m.rtr;
    const uint8_t dlc = m.data_length_code; // 0..8 for classic CAN

    // ---- Base (unstuffed) frame bits ----
    // These counts are for CAN 2.0A (11-bit) and 2.0B (29-bit).
    //
    // Start of Frame: 1
    // Arbitration + control differs between std/ext and RTR, but RTR bit exists in arbitration.
    //
    // We'll use commonly accepted base lengths (excluding data field) and then add data bits.
    //
    // Base (SOF..EOF) without data:
    //   Standard (11-bit): 47 bits (SOF+arb+ctrl+DLC+CRC+ACK+EOF) excluding data
    //   Extended (29-bit): 67 bits excluding data
    //
    // Then add data: 8*dlc bits if not RTR, else 0 bits.
    // Then add Intermission (IFS): 3 bits (always).
    //
    // Note: exact breakdown varies in how you count control fields, but these base constants
    // give a good utilization estimate when combined with stuffing_factor.
    uint32_t base_no_data = ext ? 67 : 47;
    uint32_t data_bits = (rtr ? 0 : (uint32_t)dlc * 8U);
    uint32_t ifs_bits = 3;

    uint32_t unstuffed = base_no_data + data_bits + ifs_bits;

    // Apply average stuffing factor (CAN stuffs from SOF through CRC sequence)
    uint32_t stuffed_est = (uint32_t)lroundf(unstuffed * stuffing_factor);
    return stuffed_est;
  }

  // Call this for every received message
  void on_frame(const twai_message_t &m) {
    window_bits += estimate_bits(m);
  }

  // Call periodically; returns true when a new utilization value is computed
  bool poll(float &util_percent_out) {
    uint32_t now = millis();
    uint32_t elapsed_ms = now - window_start_ms;
    if (elapsed_ms < window_ms) return false;

    double window_s = (double)elapsed_ms / 1000.0;
    double capacity_bits = (double)bitrate_bps * window_s;

    double util = (capacity_bits > 0.0) ? (100.0 * (double)window_bits / capacity_bits) : 0.0;
    if (util > 100.0) util = 100.0; // clamp; estimates can overshoot slightly

    util_percent_out = (float)util;

    // reset for next window
    window_bits = 0;
    window_start_ms = now;
    return true;
  }
};
