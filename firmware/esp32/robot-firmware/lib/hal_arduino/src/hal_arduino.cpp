#include "hal_arduino/hal_arduino.hpp"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_rom_sys.h>
#include <soc/gpio_struct.h>

#include <algorithm>
#include <cmath>

namespace robot::hal_arduino {

// --- SoftI2cBus --------------------------------------------------------------------------------

namespace {
// Open drain: a line is either pulled low or released and pulled up by the resistors.
void pullLow(std::uint32_t mask) { GPIO.out_w1tc = mask; }
void release(std::uint32_t mask) { GPIO.out_w1ts = mask; }
bool isHigh(std::uint32_t mask) { return (GPIO.in & mask) != 0; }
void waitOneUs() { esp_rom_delay_us(1); }

/// Releases the clock and waits until it is high, at most 20 us.
bool clockHigh(std::uint32_t scl) {
  release(scl);
  for (int i = 0; i < 20; ++i) {
    if (isHigh(scl)) {
      return true;
    }
    waitOneUs();
  }
  return false;
}
}  // namespace

void SoftI2cBus::begin() {
  release(sda_ | scl_);
  gpio_config_t config{};
  config.pin_bit_mask = sda_ | scl_;
  config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  config.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&config);
}

bool SoftI2cBus::clock(bool& bit) {
  if (bit) {
    release(sda_);
  } else {
    pullLow(sda_);
  }
  waitOneUs();
  if (!clockHigh(scl_)) {
    return false;
  }
  waitOneUs();
  bit = isHigh(sda_);
  pullLow(scl_);
  waitOneUs();
  return true;
}

bool SoftI2cBus::start() {
  release(sda_);
  waitOneUs();
  // A device that lost count of the clock may hold SDA low: clock it out of its byte.
  for (int i = 0; i < 9 && !isHigh(sda_); ++i) {
    bool released = true;
    clock(released);
  }
  if (!clockHigh(scl_) || !isHigh(sda_)) {
    return false;
  }
  waitOneUs();
  pullLow(sda_);
  waitOneUs();
  pullLow(scl_);
  waitOneUs();
  return true;
}

void SoftI2cBus::stop() {
  pullLow(sda_);
  waitOneUs();
  clockHigh(scl_);
  waitOneUs();
  release(sda_);
  waitOneUs();
}

bool SoftI2cBus::writeByte(std::uint8_t value) {
  for (int i = 7; i >= 0; --i) {
    bool bit = ((value >> i) & 1) != 0;
    if (!clock(bit)) {
      return false;
    }
  }
  bool nack = true;
  return clock(nack) && !nack;
}

bool SoftI2cBus::readByte(std::uint8_t& value, bool more) {
  value = 0;
  for (int i = 0; i < 8; ++i) {
    bool bit = true;
    if (!clock(bit)) {
      return false;
    }
    value = static_cast<std::uint8_t>((value << 1) | (bit ? 1 : 0));
  }
  bool nack = !more;
  return clock(nack);
}

bool SoftI2cBus::probe(std::uint8_t address) { return writeRegisters(address, 0, nullptr, 0); }

bool SoftI2cBus::writeRegisters(std::uint8_t address, std::uint8_t reg, const std::uint8_t* data,
                                std::size_t size) {
  bool ok = start() && writeByte(address << 1) && writeByte(reg);
  for (std::size_t i = 0; ok && i < size; ++i) {
    ok = writeByte(data[i]);
  }
  stop();
  return ok;
}

bool SoftI2cBus::readRegisters(std::uint8_t address, std::uint8_t reg, std::uint8_t* data,
                               std::size_t size) {
  bool ok = start() && writeByte(address << 1) && writeByte(reg) && start() &&
            writeByte(static_cast<std::uint8_t>((address << 1) | 1));
  for (std::size_t i = 0; ok && i < size; ++i) {
    ok = readByte(data[i], i + 1 < size);
  }
  stop();
  return ok;
}

// --- LedcPwmOutput -----------------------------------------------------------------------------

void LedcPwmOutput::begin() {
  ledcSetup(channel_, frequency_hz_, kResolutionBits);
  ledcAttachPin(pin_, channel_);
  ledcWrite(channel_, 0);
}

void LedcPwmOutput::setDuty(float duty) {
  constexpr auto kMaxCount = static_cast<float>((1U << kResolutionBits) - 1U);
  const float clamped = std::isfinite(duty) ? std::clamp(duty, 0.0F, 1.0F) : 0.0F;
  ledcWrite(channel_, static_cast<std::uint32_t>(std::lround(clamped * kMaxCount)));
}

// --- GpioOutput --------------------------------------------------------------------------------

void GpioOutput::begin() {
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
}

void GpioOutput::write(bool high) { digitalWrite(pin_, high ? HIGH : LOW); }

// --- PcntQuadratureCounter ---------------------------------------------------------------------

bool PcntQuadratureCounter::begin() {
  // Two channels on one unit count every edge of both phases (x4 decoding). Configuration from
  // the ESP-IDF rotary encoder example: each channel counts its own phase and uses the other
  // phase to decide the direction.
  pcnt_config_t config{};
  config.unit = unit_;
  config.counter_h_lim = kLimit;
  config.counter_l_lim = static_cast<std::int16_t>(-kLimit);

  config.channel = PCNT_CHANNEL_0;
  config.pulse_gpio_num = pin_a_;
  config.ctrl_gpio_num = pin_b_;
  config.pos_mode = PCNT_COUNT_DEC;
  config.neg_mode = PCNT_COUNT_INC;
  config.lctrl_mode = PCNT_MODE_REVERSE;
  config.hctrl_mode = PCNT_MODE_KEEP;
  if (pcnt_unit_config(&config) != ESP_OK) {
    return false;
  }

  config.channel = PCNT_CHANNEL_1;
  config.pulse_gpio_num = pin_b_;
  config.ctrl_gpio_num = pin_a_;
  config.pos_mode = PCNT_COUNT_INC;
  config.neg_mode = PCNT_COUNT_DEC;
  if (pcnt_unit_config(&config) != ESP_OK) {
    return false;
  }

  return pcnt_set_filter_value(unit_, kFilterCycles) == ESP_OK &&
         pcnt_filter_enable(unit_) == ESP_OK && pcnt_counter_pause(unit_) == ESP_OK &&
         pcnt_counter_clear(unit_) == ESP_OK && pcnt_counter_resume(unit_) == ESP_OK;
}

std::int16_t PcntQuadratureCounter::rawCount() {
  std::int16_t count = 0;
  pcnt_get_counter_value(unit_, &count);
  return count;
}

// --- SerialByteStream --------------------------------------------------------------------------

void SerialByteStream::begin(std::uint32_t baud) { serial_.begin(baud); }

std::size_t SerialByteStream::read(std::uint8_t* data, std::size_t capacity) {
  const int available = serial_.available();
  if (available <= 0) {
    return 0;
  }
  const auto count = std::min(capacity, static_cast<std::size_t>(available));
  return serial_.readBytes(data, count);
}

std::size_t SerialByteStream::write(const std::uint8_t* data, std::size_t size) {
  return serial_.write(data, size);
}

// --- ArduinoClock ------------------------------------------------------------------------------

std::uint32_t ArduinoClock::micros() { return ::micros(); }

void ArduinoClock::delayMs(std::uint32_t milliseconds) { ::delay(milliseconds); }

}  // namespace robot::hal_arduino
