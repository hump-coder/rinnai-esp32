#pragma once

#include "esphome/core/component.h"
#include "esphome/core/log.h"
#include "esphome/components/climate/climate.h"
#include "rinnai_signal_decoder.h"
#include "rinnai_protocol_decoder.h"

namespace esphome {
namespace rinnai {

enum OverrideCommand {
  CMD_ON_OFF,
  CMD_PRIORITY,
  CMD_TEMPERATURE_UP,
  CMD_TEMPERATURE_DOWN,
};

class RinnaiClimate : public climate::Climate, public Component {
 public:
  // ── configuration setters (called from climate.py generated code) ──────────
  void set_rx_pin(uint8_t pin) { rx_pin_ = pin; }
  void set_tx_in_pin(uint8_t pin) { tx_in_pin_ = pin; }
  void set_tx_out_pin(int pin) { tx_out_pin_ = pin; }
  void set_rx_invert(bool v) { rx_invert_ = v; }
  void set_tx_in_invert(bool v) { tx_in_invert_ = v; }
  void set_tx_out_invert(bool v) { tx_out_invert_ = v; }
  void set_temperature_sync(bool v) { temperature_sync_ = v; }

  // ── ESPHome component lifecycle ────────────────────────────────────────────
  void setup() override;
  void loop() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  // ── ESPHome climate interface ──────────────────────────────────────────────
  climate::ClimateTraits traits() override;

 protected:
  void control(const climate::ClimateCall &call) override;

 private:
  bool handle_packet_(const PacketQueueItem &item, bool from_bus);
  void handle_temperature_sync_();
  bool send_override_(OverrideCommand command);

  // GPIO configuration
  uint8_t rx_pin_{0};
  uint8_t tx_in_pin_{0};
  int tx_out_pin_{-1};
  bool rx_invert_{false};
  bool tx_in_invert_{false};
  bool tx_out_invert_{false};
  bool temperature_sync_{true};

  // Signal decoders
  RinnaiSignalDecoder *rx_decoder_{nullptr};
  RinnaiSignalDecoder *tx_decoder_{nullptr};

  // Protocol state
  RinnaiHeaterPacket last_heater_pkt_{};
  uint8_t last_heater_bytes_[RinnaiProtocolDecoder::BYTES_IN_PACKET]{};
  RinnaiControlPacket last_local_ctrl_pkt_{};
  uint8_t last_local_ctrl_bytes_[RinnaiProtocolDecoder::BYTES_IN_PACKET]{};

  int heater_pkt_count_{0};
  int local_ctrl_pkt_count_{0};
  uint32_t last_heater_ms_{0};
  uint32_t last_local_ctrl_ms_{0};

  // -1 until first heater packet initialises it from the heater's current temp
  int target_temperature_celsius_{-1};

  static const int MAX_OVERRIDE_AGE_MS = 500;
};

}  // namespace rinnai
}  // namespace esphome
