#pragma once

#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace esphome {
namespace rinnai {

static const uint8_t INVALID_PIN = 255;

// Decoded bit types from the Rinnai pulse-length encoding
enum BitType {
  BIT_SYM0 = 0,  // logic "0": long-low then short-high
  BIT_SYM1,      // logic "1": short-low then long-high
  BIT_PRE,       // preamble pulse (start-of-packet marker)
  BIT_ERROR,     // unrecognised pulse timing
};

struct PulseQueueItem {
  uint8_t new_level;  // 1 = rising, 0 = falling
  uint32_t cycle;     // xthal_get_ccount() at edge
};

struct BitQueueItem {
  BitType bit;
  uint32_t start_cycle;
  int misc;  // diagnostic: low-phase duration in µs
};

struct PacketQueueItem {
  uint8_t data[6];
  uint32_t start_cycle;
  uint32_t start_micros;
  uint32_t start_millis;
  uint8_t bits_present;
  bool valid_pre;
  bool valid_checksum;
  bool valid_parity;
};

// Decodes Rinnai pulse-length-encoded serial bus on a single GPIO.
// Optionally proxies (mirrors or overrides) the signal to an output GPIO.
// Uses FreeRTOS tasks and queues internally; ISR-driven.
class RinnaiSignalDecoder {
 public:
  static const int BYTES_IN_PACKET = 6;

  RinnaiSignalDecoder(uint8_t pin, uint8_t proxy_out_pin = INVALID_PIN,
                      bool invert_in = false, bool invert_out = false);
  bool setup();

  QueueHandle_t get_pulse_queue() { return pulse_queue_; }
  QueueHandle_t get_bit_queue() { return bit_queue_; }
  QueueHandle_t get_packet_queue() { return packet_queue_; }

  uint32_t get_pulse_error_count() { return pulse_handler_error_counter_; }
  uint32_t get_bit_error_count() { return bit_task_error_counter_; }
  uint32_t get_packet_error_count() { return packet_task_error_counter_; }

  // Queue a packet to be sent on the next TX window, overriding the original.
  bool set_override_packet(const uint8_t *data, int length);

 private:
  void pulse_isr_handler_();
  static void pulse_isr_handler_(void *arg);
  void bit_task_handler_();
  void packet_task_handler_();
  void override_task_handler_();
  void write_override_packet_();
  static void write_packet_(uint8_t pin, const uint8_t *data, uint8_t len, bool invert);
  static bool is_odd_parity_(uint8_t b);

  uint8_t pin_;
  uint8_t proxy_out_pin_;
  bool invert_in_;
  bool invert_out_;

  QueueHandle_t pulse_queue_{nullptr};
  QueueHandle_t bit_queue_{nullptr};
  QueueHandle_t packet_queue_{nullptr};

  TaskHandle_t bit_task_{nullptr};
  TaskHandle_t packet_task_{nullptr};
  TaskHandle_t override_task_{nullptr};

  uint8_t override_packet_[BYTES_IN_PACKET]{};
  volatile bool override_packet_set_{false};
  volatile uint32_t last_pulse_cycle_{0};
  volatile bool is_overriding_{false};

  volatile uint32_t pulse_handler_error_counter_{0};
  volatile uint32_t bit_task_error_counter_{0};
  volatile uint32_t packet_task_error_counter_{0};
};

}  // namespace rinnai
}  // namespace esphome
