#pragma once

#include <stdint.h>
#include <stdbool.h>

namespace esphome {
namespace rinnai {

enum RinnaiPacketSource {
  SOURCE_INVALID,   // bad checksum, wrong size, etc.
  SOURCE_UNKNOWN,   // valid packet but unrecognised sender
  SOURCE_HEATER,    // the Rinnai heater unit
  SOURCE_CONTROL,   // a wall-panel control unit
};

struct RinnaiHeaterPacket {
  uint8_t active_id;           // which control panel is active
  bool on;                     // heater is switched on
  bool in_use;                 // burner is currently firing
  uint8_t temperature_celsius; // current set-point reported by heater
  uint8_t startup_state;       // raw startup/status byte (for diagnostics)
};

struct RinnaiControlPacket {
  uint8_t my_id;
  bool on_off_pressed;
  bool priority_pressed;
  bool temperature_up_pressed;
  bool temperature_down_pressed;
};

class RinnaiProtocolDecoder {
 public:
  static const int BYTES_IN_PACKET = 6;
  static const uint8_t TEMP_C_MIN = 37;
  static const uint8_t TEMP_C_MAX = 48;  // full range is 37-60 but sync is capped at 48

  static RinnaiPacketSource get_packet_source(const uint8_t *data, int length);
  static bool decode_heater_packet(const uint8_t *data, RinnaiHeaterPacket &pkt);
  static bool decode_control_packet(const uint8_t *data, RinnaiControlPacket &pkt);

  // Writes "XX,XX,XX,XX,XX" (5 bytes stripped of parity) into buf (must be >=15 chars)
  static void render_packet(const uint8_t *data, char *buf, size_t buf_len);

  static void set_on_off_pressed(uint8_t *data);
  static void set_priority_pressed(uint8_t *data);
  static void set_temperature_up_pressed(uint8_t *data);
  static void set_temperature_down_pressed(uint8_t *data);

 private:
  static bool temperature_code_to_celsius(uint8_t code, uint8_t &out);
  static void calc_and_set_checksum(uint8_t *data);
  static bool is_odd_parity(uint8_t b);
};

}  // namespace rinnai
}  // namespace esphome
