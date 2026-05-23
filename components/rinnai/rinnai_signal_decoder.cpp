#include "rinnai_signal_decoder.h"
#include "esphome/core/log.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <xtensa/core-macros.h>  // xthal_get_ccount()

namespace esphome {
namespace rinnai {

static const char *const TAG = "rinnai.decoder";

// Rinnai protocol timing constants (all in µs)
static const int PULSES_PER_BIT = 2;
static const int BITS_IN_PACKET = RinnaiSignalDecoder::BYTES_IN_PACKET * 8;
static const int MAX_PACKETS_IN_QUEUE = 3;

static const int TASK_STACK_DEPTH = 2000;
static const int BIT_TASK_PRIORITY = 1;
static const int PACKET_TASK_PRIORITY = 1;
static const int OVERRIDE_TASK_PRIORITY = 4;  // must preempt others during bit-bang

static const int SYMBOL_DURATION_US = 600;
static const int INIT_PULSE_US = 850;
static const int SHORT_PULSE_US = 150;
static const int LONG_PULSE_US = 450;

static const int SYM_SHORT_MIN = SYMBOL_DURATION_US * 15 / 100;
static const int SYM_SHORT_MAX = SYMBOL_DURATION_US * 35 / 100;
static const int SYM_LONG_MIN = SYMBOL_DURATION_US * 65 / 100;
static const int SYM_LONG_MAX = SYMBOL_DURATION_US * 85 / 100;

// TX packets repeat every 200–250 ms; a single packet is ~30 ms long
static const int TX_PERIOD_MARGIN_US = 10000;
static const int TX_PERIOD_MIN_US = 200000 - 30000 - TX_PERIOD_MARGIN_US;
static const int TX_PERIOD_MAX_US = 250000 - 30000 + TX_PERIOD_MARGIN_US;

// ── fast GPIO helpers (IRAM-safe) ────────────────────────────────────────────

static int IRAM_ATTR gpio_read_fast(int pin) {
  return pin < 32 ? (GPIO.in >> pin) & 1 : (GPIO.in1.data >> (pin - 32)) & 1;
}

static void IRAM_ATTR gpio_write_fast(int pin, int level) {
  if (pin < 32) {
    if (level)
      GPIO.out_w1ts = 1u << pin;
    else
      GPIO.out_w1tc = 1u << pin;
  } else {
    if (level)
      GPIO.out1_w1ts.data = 1u << (pin - 32);
    else
      GPIO.out1_w1tc.data = 1u << (pin - 32);
  }
}

// ── constructor ──────────────────────────────────────────────────────────────

RinnaiSignalDecoder::RinnaiSignalDecoder(uint8_t pin, uint8_t proxy_out_pin,
                                         bool invert_in, bool invert_out)
    : pin_(pin), proxy_out_pin_(proxy_out_pin),
      invert_in_(invert_in), invert_out_(invert_out) {}

// ── setup ────────────────────────────────────────────────────────────────────

bool RinnaiSignalDecoder::setup() {
  // Configure input GPIO
  gpio_reset_pin((gpio_num_t) pin_);
  gpio_set_direction((gpio_num_t) pin_, GPIO_MODE_INPUT);
  gpio_set_pull_mode((gpio_num_t) pin_, GPIO_PULLUP_ONLY);
  gpio_set_intr_type((gpio_num_t) pin_, GPIO_INTR_ANYEDGE);
  gpio_intr_enable((gpio_num_t) pin_);

  // Configure proxy output GPIO
  if (proxy_out_pin_ != INVALID_PIN) {
    pinMode(proxy_out_pin_, OUTPUT);
    digitalWrite(proxy_out_pin_,
                 digitalRead(pin_) ^ invert_in_ ^ invert_out_);
  }

  // Install ISR service (idempotent: ESP_ERR_INVALID_STATE = already done)
  esp_err_t err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(TAG, "gpio_install_isr_service failed: %d", err);
    return false;
  }
  err = gpio_isr_handler_add((gpio_num_t) pin_,
                             &RinnaiSignalDecoder::pulse_isr_handler_,
                             this);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "gpio_isr_handler_add failed: %d", err);
    return false;
  }

  // Pulse queue: up to 3 full packets worth of edges
  pulse_queue_ = xQueueCreate(MAX_PACKETS_IN_QUEUE * BITS_IN_PACKET * PULSES_PER_BIT,
                              sizeof(PulseQueueItem));
  bit_queue_ = xQueueCreate(MAX_PACKETS_IN_QUEUE * BITS_IN_PACKET,
                            sizeof(BitQueueItem));
  packet_queue_ = xQueueCreate(MAX_PACKETS_IN_QUEUE, sizeof(PacketQueueItem));
  if (!pulse_queue_ || !bit_queue_ || !packet_queue_) {
    ESP_LOGE(TAG, "Queue creation failed");
    return false;
  }

  ESP_LOGI(TAG, "Queues created, starting tasks (pin=%d proxy=%d)",
           pin_, proxy_out_pin_);

  BaseType_t ret;
  ret = xTaskCreate([](void *o) { static_cast<RinnaiSignalDecoder *>(o)->bit_task_handler_(); },
                    "rinnai_bit", TASK_STACK_DEPTH, this, BIT_TASK_PRIORITY, &bit_task_);
  if (ret != pdPASS) { ESP_LOGE(TAG, "bit task create failed: %d", ret); return false; }

  ret = xTaskCreate([](void *o) { static_cast<RinnaiSignalDecoder *>(o)->packet_task_handler_(); },
                    "rinnai_pkt", TASK_STACK_DEPTH, this, PACKET_TASK_PRIORITY, &packet_task_);
  if (ret != pdPASS) { ESP_LOGE(TAG, "packet task create failed: %d", ret); return false; }

  ret = xTaskCreate([](void *o) { static_cast<RinnaiSignalDecoder *>(o)->override_task_handler_(); },
                    "rinnai_ovr", TASK_STACK_DEPTH, this, OVERRIDE_TASK_PRIORITY, &override_task_);
  if (ret != pdPASS) { ESP_LOGE(TAG, "override task create failed: %d", ret); return false; }

  return true;
}

// ── ISR ──────────────────────────────────────────────────────────────────────

void IRAM_ATTR RinnaiSignalDecoder::pulse_isr_handler_(void *arg) {
  static_cast<RinnaiSignalDecoder *>(arg)->pulse_isr_handler_();
}

void IRAM_ATTR RinnaiSignalDecoder::pulse_isr_handler_() {
  BaseType_t higher_prio_woken = pdFALSE;

  PulseQueueItem item;
  item.cycle = xthal_get_ccount();
  item.new_level = (uint8_t)(gpio_read_fast(pin_) ^ invert_in_);

  if (proxy_out_pin_ != INVALID_PIN && !is_overriding_) {
    if (override_packet_set_ && item.new_level) {
      // Rising edge: check if timing matches a TX window
      uint32_t delta = clockCyclesToMicroseconds(item.cycle - last_pulse_cycle_);
      if (delta > (uint32_t)TX_PERIOD_MIN_US && delta < (uint32_t)TX_PERIOD_MAX_US) {
        is_overriding_ = true;
        vTaskNotifyGiveFromISR(override_task_, &higher_prio_woken);
      }
    }
    if (!is_overriding_) {
      gpio_write_fast(proxy_out_pin_, item.new_level ^ invert_out_);
    }
  }
  last_pulse_cycle_ = item.cycle;

  BaseType_t ret = xQueueSendToBackFromISR(pulse_queue_, &item, &higher_prio_woken);
  if (ret != pdTRUE) pulse_handler_error_counter_++;

  if (higher_prio_woken) portYIELD_FROM_ISR();
}

// ── bit task: pulses → bits ──────────────────────────────────────────────────

void RinnaiSignalDecoder::bit_task_handler_() {
  ESP_LOGI(TAG, "bit task started (pin=%d)", pin_);
  PulseQueueItem pulse;
  uint32_t last_end_cycle = 0;

  for (;;) {
    // Expect a rising edge
    if (xQueueReceive(pulse_queue_, &pulse, portMAX_DELAY) != pdTRUE ||
        pulse.new_level != 1) {
      bit_task_error_counter_++;
      continue;
    }
    uint32_t rising_cycle = pulse.cycle;

    // Then a falling edge
    if (xQueueReceive(pulse_queue_, &pulse, portMAX_DELAY) != pdTRUE ||
        pulse.new_level != 0) {
      bit_task_error_counter_++;
      last_end_cycle = pulse.cycle;
      continue;
    }
    uint32_t falling_cycle = pulse.cycle;

    uint32_t low_us = clockCyclesToMicroseconds(rising_cycle - last_end_cycle);
    uint32_t high_us = clockCyclesToMicroseconds(falling_cycle - rising_cycle);

    BitQueueItem value;
    if (high_us > (uint32_t)SYMBOL_DURATION_US && high_us < (uint32_t)(SYMBOL_DURATION_US * 2)) {
      value.bit = BIT_PRE;
      value.start_cycle = rising_cycle;
      value.misc = (int)high_us;
    } else if (low_us > (uint32_t)SYM_SHORT_MIN && low_us < (uint32_t)SYM_SHORT_MAX &&
               high_us > (uint32_t)SYM_LONG_MIN && high_us < (uint32_t)SYM_LONG_MAX) {
      value.bit = BIT_SYM1;
      value.start_cycle = last_end_cycle;
      value.misc = (int)low_us;
    } else if (low_us > (uint32_t)SYM_LONG_MIN && low_us < (uint32_t)SYM_LONG_MAX &&
               high_us > (uint32_t)SYM_SHORT_MIN && high_us < (uint32_t)SYM_SHORT_MAX) {
      value.bit = BIT_SYM0;
      value.start_cycle = last_end_cycle;
      value.misc = (int)low_us;
    } else {
      value.bit = BIT_ERROR;
      value.start_cycle = last_end_cycle;
      value.misc = (int)low_us;
    }

    if (xQueueSendToBack(bit_queue_, &value, 0) != pdTRUE) bit_task_error_counter_++;
    last_end_cycle = pulse.cycle;
  }
}

// ── packet task: bits → packets ──────────────────────────────────────────────

bool RinnaiSignalDecoder::is_odd_parity_(uint8_t b) {
  b ^= b >> 4;
  b ^= b >> 2;
  b ^= b >> 1;
  return b & 1;
}

void RinnaiSignalDecoder::packet_task_handler_() {
  ESP_LOGI(TAG, "packet task started (pin=%d)", pin_);
  BitQueueItem bit;

  PacketQueueItem packet{};
  packet.bits_present = 0;
  packet.valid_pre = false;
  packet.valid_checksum = false;
  packet.valid_parity = false;

  for (;;) {
    if (xQueueReceive(bit_queue_, &bit, portMAX_DELAY) != pdTRUE) {
      packet_task_error_counter_++;
      continue;
    }

    switch (bit.bit) {
      case BIT_SYM0:
        packet.bits_present++;
        break;
      case BIT_SYM1:
        if (packet.bits_present < BITS_IN_PACKET) {
          packet.data[packet.bits_present / 8] |= (1 << (packet.bits_present % 8));
        }
        packet.bits_present++;
        break;
      case BIT_ERROR:
        packet_task_error_counter_++;
        // fall through to reset on error
        [[fallthrough]];
      case BIT_PRE:
      default:
        packet.bits_present = 0;
        packet.start_cycle = bit.start_cycle;
        packet.start_micros = (uint32_t)micros();
        packet.start_millis = (uint32_t)millis();
        packet.valid_pre = (bit.bit == BIT_PRE);
        packet.valid_checksum = false;
        packet.valid_parity = false;
        memset(packet.data, 0, sizeof(packet.data));
        break;
    }

    if (packet.bits_present == BITS_IN_PACKET) {
      // Check odd parity on every data byte
      packet.valid_parity = true;
      for (int i = 0; i < BYTES_IN_PACKET - 1; i++) {
        if (!is_odd_parity_(packet.data[i])) {
          packet.valid_parity = false;
          break;
        }
      }
      // Last byte is XOR checksum of all bytes
      uint8_t checksum = 0;
      for (int i = 0; i < BYTES_IN_PACKET; i++) checksum ^= packet.data[i];
      packet.valid_checksum = (checksum == 0);

      if (xQueueSendToBack(packet_queue_, &packet, 0) != pdTRUE)
        packet_task_error_counter_++;

      // Reset so that stray continuation bytes produce invalid packets
      packet.bits_present = 0;
      packet.valid_pre = false;
      packet.valid_checksum = false;
      packet.valid_parity = false;
      memset(packet.data, 0, sizeof(packet.data));
    }
  }
}

// ── override task: inject a replacement TX packet ────────────────────────────

void RinnaiSignalDecoder::override_task_handler_() {
  ESP_LOGI(TAG, "override task started (pin=%d)", pin_);
  for (;;) {
    uint32_t notified = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (notified == 1) {
      write_override_packet_();
      // Hold the line for a bit to cover the original packet window
      delayMicroseconds(TX_PERIOD_MARGIN_US * 2);
      override_packet_set_ = false;
      is_overriding_ = false;
    }
  }
}

void RinnaiSignalDecoder::write_override_packet_() {
  write_packet_(proxy_out_pin_, override_packet_, BYTES_IN_PACKET, invert_out_);
}

// Bit-bang a Rinnai packet on the given output pin (blocking ~30 ms)
void RinnaiSignalDecoder::write_packet_(uint8_t pin, const uint8_t *data,
                                        uint8_t len, bool invert) {
  gpio_write_fast(pin, HIGH ^ invert);
  delayMicroseconds(INIT_PULSE_US);
  gpio_write_fast(pin, LOW ^ invert);

  for (uint8_t i = 0; i < len; i++) {
    for (uint8_t b = 0; b < 8; b++) {
      if (data[i] & (1 << b)) {
        delayMicroseconds(SHORT_PULSE_US);
        gpio_write_fast(pin, HIGH ^ invert);
        delayMicroseconds(LONG_PULSE_US);
        gpio_write_fast(pin, LOW ^ invert);
      } else {
        delayMicroseconds(LONG_PULSE_US);
        gpio_write_fast(pin, HIGH ^ invert);
        delayMicroseconds(SHORT_PULSE_US);
        gpio_write_fast(pin, LOW ^ invert);
      }
    }
  }
}

bool RinnaiSignalDecoder::set_override_packet(const uint8_t *data, int length) {
  if (length != BYTES_IN_PACKET) return false;
  // Wait for any in-progress override to complete before writing new data
  while (is_overriding_) {}
  if (override_packet_set_) return false;  // previous packet not yet consumed
  memcpy(override_packet_, data, length);
  override_packet_set_ = true;
  return true;
}

}  // namespace rinnai
}  // namespace esphome
