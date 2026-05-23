#include "rinnai_protocol_decoder.h"
#include <stdio.h>
#include <string.h>

namespace esphome {
namespace rinnai {

// Temperature code 0–14 maps to these Celsius values (non-linear above 48)
static const uint8_t TEMP_CODE_MAX = 0x0e;
static const uint8_t TEMP_CODES[] = {37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 50, 55, 60};

bool RinnaiProtocolDecoder::is_odd_parity(uint8_t b) {
  b ^= b >> 4;
  b ^= b >> 2;
  b ^= b >> 1;
  return b & 1;
}

RinnaiPacketSource RinnaiProtocolDecoder::get_packet_source(const uint8_t *data, int length) {
  if (length != BYTES_IN_PACKET) return SOURCE_INVALID;

  uint8_t checksum = 0;
  for (int i = 0; i < BYTES_IN_PACKET; i++) {
    if (!is_odd_parity(data[i])) return SOURCE_INVALID;
    checksum ^= data[i];
  }
  if (checksum != 0) return SOURCE_INVALID;

  if ((data[0] & 0x0f) == 0x07 && data[4] == 0x20) return SOURCE_HEATER;
  if ((data[0] & 0x0f) < 0x07 && data[4] == 0xbf) return SOURCE_CONTROL;
  return SOURCE_UNKNOWN;
}

bool RinnaiProtocolDecoder::decode_heater_packet(const uint8_t *data, RinnaiHeaterPacket &pkt) {
  pkt.active_id = (data[0] >> 4) & 0x07;
  pkt.in_use = data[2] & 0x10;
  pkt.on = data[1] & 0x40;
  pkt.startup_state = data[3] & 0x7f;
  return temperature_code_to_celsius(data[2] & 0x0f, pkt.temperature_celsius);
}

bool RinnaiProtocolDecoder::decode_control_packet(const uint8_t *data, RinnaiControlPacket &pkt) {
  pkt.my_id = data[0] & 0x0f;
  pkt.on_off_pressed = data[1] & 0x01;
  pkt.priority_pressed = data[1] & 0x04;
  pkt.temperature_up_pressed = data[2] & 0x01;
  pkt.temperature_down_pressed = data[2] & 0x02;
  return true;
}

bool RinnaiProtocolDecoder::temperature_code_to_celsius(uint8_t code, uint8_t &out) {
  if (code > TEMP_CODE_MAX) { out = 0; return false; }
  out = TEMP_CODES[code];
  return true;
}

void RinnaiProtocolDecoder::render_packet(const uint8_t *data, char *buf, size_t buf_len) {
  snprintf(buf, buf_len, "%02x,%02x,%02x,%02x,%02x",
           data[0] & 0x7f, data[1] & 0x7f, data[2] & 0x7f,
           data[3] & 0x7f, data[4] & 0x7f);
}

void RinnaiProtocolDecoder::calc_and_set_checksum(uint8_t *data) {
  uint8_t checksum = 0;
  for (int i = 0; i < BYTES_IN_PACKET - 1; i++) {
    data[i] &= 0x7f;
    data[i] |= is_odd_parity(data[i]) ? 0x00 : 0x80;
    checksum ^= data[i];
  }
  data[BYTES_IN_PACKET - 1] = checksum;
}

void RinnaiProtocolDecoder::set_on_off_pressed(uint8_t *data) {
  data[1] |= 0x01;
  calc_and_set_checksum(data);
}

void RinnaiProtocolDecoder::set_priority_pressed(uint8_t *data) {
  data[1] |= 0x04;
  calc_and_set_checksum(data);
}

void RinnaiProtocolDecoder::set_temperature_up_pressed(uint8_t *data) {
  data[2] |= 0x01;
  calc_and_set_checksum(data);
}

void RinnaiProtocolDecoder::set_temperature_down_pressed(uint8_t *data) {
  data[2] |= 0x02;
  calc_and_set_checksum(data);
}

}  // namespace rinnai
}  // namespace esphome
