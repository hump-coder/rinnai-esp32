#include "rinnai.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <string.h>

namespace esphome {
namespace rinnai {

static const char *const TAG = "rinnai";

// ── setup ─────────────────────────────────────────────────────────────────────

void RinnaiClimate::setup() {
  // RX decoder: bus signal from heater / remote panels → passive listen only
  rx_decoder_ = new RinnaiSignalDecoder(rx_pin_, INVALID_PIN, rx_invert_);

  // TX decoder: intercepts local panel output; optionally injects overrides
  uint8_t tx_proxy = (tx_out_pin_ >= 0) ? (uint8_t) tx_out_pin_ : INVALID_PIN;
  tx_decoder_ = new RinnaiSignalDecoder(tx_in_pin_, tx_proxy,
                                        tx_in_invert_, tx_out_invert_);

  if (!rx_decoder_->setup() || !tx_decoder_->setup()) {
    ESP_LOGE(TAG, "Signal decoder setup failed — check pin assignments");
    mark_failed();
    return;
  }
  ESP_LOGI(TAG, "Rinnai component ready (rx=%d tx_in=%d tx_out=%d)",
           rx_pin_, tx_in_pin_, tx_out_pin_);
}

// ── traits ────────────────────────────────────────────────────────────────────

climate::ClimateTraits RinnaiClimate::traits() {
  auto traits = climate::ClimateTraits();
  traits.set_supports_current_temperature(true);
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT});
  traits.set_supports_action(true);
  traits.set_visual_min_temperature(RinnaiProtocolDecoder::TEMP_C_MIN);
  traits.set_visual_max_temperature(RinnaiProtocolDecoder::TEMP_C_MAX);
  traits.set_visual_temperature_step(1.0f);
  return traits;
}

// ── control (called by HA when the user changes mode/temperature) ─────────────

void RinnaiClimate::control(const climate::ClimateCall &call) {
  if (call.get_mode().has_value()) {
    bool want_on = (*call.get_mode() != climate::CLIMATE_MODE_OFF);
    if (want_on != last_heater_pkt_.on) {
      if (!send_override_(CMD_ON_OFF)) {
        ESP_LOGW(TAG, "on/off override failed — no fresh local panel packet");
      }
    }
  }

  if (call.get_target_temperature().has_value()) {
    int temp = (int) *call.get_target_temperature();
    temp = std::max((int) RinnaiProtocolDecoder::TEMP_C_MIN,
                    std::min((int) RinnaiProtocolDecoder::TEMP_C_MAX, temp));
    target_temperature_celsius_ = temp;
    this->target_temperature = (float) temp;
    ESP_LOGI(TAG, "Target temperature → %d°C", temp);
    this->publish_state();
  }
}

// ── loop ──────────────────────────────────────────────────────────────────────

void RinnaiClimate::loop() {
  bool state_changed = false;

  // Drain bus-side queue (heater → panels; we sniff passively)
  while (uxQueueMessagesWaiting(rx_decoder_->get_packet_queue())) {
    PacketQueueItem item;
    if (xQueueReceive(rx_decoder_->get_packet_queue(), &item, 0) == pdTRUE) {
      if (handle_packet_(item, true)) state_changed = true;
    }
  }

  // Drain panel-side queue (local panel → heater; we can override)
  while (uxQueueMessagesWaiting(tx_decoder_->get_packet_queue())) {
    PacketQueueItem item;
    if (xQueueReceive(tx_decoder_->get_packet_queue(), &item, 0) == pdTRUE) {
      handle_packet_(item, false);
    }
  }

  if (state_changed && heater_pkt_count_ > 0) {
    this->current_temperature = (float) last_heater_pkt_.temperature_celsius;
    this->mode = last_heater_pkt_.on ? climate::CLIMATE_MODE_HEAT
                                     : climate::CLIMATE_MODE_OFF;
    if (last_heater_pkt_.in_use) {
      this->action = climate::CLIMATE_ACTION_HEATING;
    } else if (last_heater_pkt_.on) {
      this->action = climate::CLIMATE_ACTION_IDLE;
    } else {
      this->action = climate::CLIMATE_ACTION_OFF;
    }
    if (target_temperature_celsius_ > 0) {
      this->target_temperature = (float) target_temperature_celsius_;
    }
    this->publish_state();
  }
}

// ── packet handler ────────────────────────────────────────────────────────────

bool RinnaiClimate::handle_packet_(const PacketQueueItem &item, bool from_bus) {
  if (!item.valid_pre || !item.valid_parity || !item.valid_checksum) return false;

  RinnaiPacketSource src = RinnaiProtocolDecoder::get_packet_source(
      item.data, RinnaiSignalDecoder::BYTES_IN_PACKET);
  if (src == SOURCE_INVALID) return false;

  if (src == SOURCE_HEATER && from_bus) {
    RinnaiHeaterPacket pkt;
    if (!RinnaiProtocolDecoder::decode_heater_packet(item.data, pkt)) return false;
    memcpy(&last_heater_pkt_, &pkt, sizeof(pkt));
    memcpy(last_heater_bytes_, item.data, RinnaiProtocolDecoder::BYTES_IN_PACKET);
    last_heater_ms_ = item.start_millis;
    heater_pkt_count_++;

    // Seed target from heater's current set-point on first packet
    if (target_temperature_celsius_ < 0)
      target_temperature_celsius_ = pkt.temperature_celsius;

    handle_temperature_sync_();

    ESP_LOGV(TAG, "Heater: on=%d inUse=%d temp=%d°C activeId=%d",
             pkt.on, pkt.in_use, pkt.temperature_celsius, pkt.active_id);
    return true;
  }

  if (src == SOURCE_CONTROL && !from_bus) {
    RinnaiControlPacket pkt;
    if (!RinnaiProtocolDecoder::decode_control_packet(item.data, pkt)) return false;
    memcpy(&last_local_ctrl_pkt_, &pkt, sizeof(pkt));
    memcpy(last_local_ctrl_bytes_, item.data, RinnaiProtocolDecoder::BYTES_IN_PACKET);
    last_local_ctrl_ms_ = item.start_millis;
    local_ctrl_pkt_count_++;

    ESP_LOGV(TAG, "Local ctrl: id=%d on=%d prio=%d up=%d dn=%d",
             pkt.my_id, pkt.on_off_pressed, pkt.priority_pressed,
             pkt.temperature_up_pressed, pkt.temperature_down_pressed);
    return true;
  }

  return true;  // UNKNOWN or cross-channel HEATER — not an error
}

// ── temperature sync ──────────────────────────────────────────────────────────

void RinnaiClimate::handle_temperature_sync_() {
  if (!temperature_sync_) return;
  if (!heater_pkt_count_ || !local_ctrl_pkt_count_ || target_temperature_celsius_ < 0)
    return;
  if (last_heater_pkt_.temperature_celsius == (uint8_t) target_temperature_celsius_)
    return;
  if ((uint32_t)(millis() - last_heater_ms_) > MAX_OVERRIDE_AGE_MS) return;

  OverrideCommand cmd = (last_heater_pkt_.temperature_celsius < (uint8_t) target_temperature_celsius_)
                        ? CMD_TEMPERATURE_UP : CMD_TEMPERATURE_DOWN;
  send_override_(cmd);
}

// ── override helper ───────────────────────────────────────────────────────────

bool RinnaiClimate::send_override_(OverrideCommand command) {
  if (!local_ctrl_pkt_count_) {
    ESP_LOGW(TAG, "No local panel packet seen yet — cannot override");
    return false;
  }
  uint32_t age = (uint32_t)(millis() - last_local_ctrl_ms_);
  if (age > MAX_OVERRIDE_AGE_MS) {
    ESP_LOGW(TAG, "Local panel packet too old (%u ms) for override", age);
    return false;
  }

  uint8_t buf[RinnaiSignalDecoder::BYTES_IN_PACKET];
  memcpy(buf, last_local_ctrl_bytes_, sizeof(buf));

  switch (command) {
    case CMD_ON_OFF:           RinnaiProtocolDecoder::set_on_off_pressed(buf); break;
    case CMD_PRIORITY:         RinnaiProtocolDecoder::set_priority_pressed(buf); break;
    case CMD_TEMPERATURE_UP:   RinnaiProtocolDecoder::set_temperature_up_pressed(buf); break;
    case CMD_TEMPERATURE_DOWN: RinnaiProtocolDecoder::set_temperature_down_pressed(buf); break;
    default: return false;
  }

  bool ok = tx_decoder_->set_override_packet(buf, RinnaiSignalDecoder::BYTES_IN_PACKET);
  if (!ok) ESP_LOGW(TAG, "set_override_packet refused (already pending?)");
  return ok;
}

}  // namespace rinnai
}  // namespace esphome
