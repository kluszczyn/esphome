// This component was developed using knowledge gathered by a number
// of people who reverse-engineered the Shelly 3EM:
//
// @AndreKR on GitHub
// Axel (@Axel830 on GitHub)
// Marko (@goodkiller on GitHub)
// Michaël Piron (@michaelpiron on GitHub)
// Theo Arends (@arendst on GitHub)

#include "ade7880.h"
#include "ade7880_registers.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cinttypes>

namespace esphome::ade7880 {

ESPHOME_LOG_TAG(TAG, "ade7880");

static constexpr float CURRENT_LSB_PER_AMP = 100000.0f;
static constexpr float VOLTAGE_LSB_PER_VOLT = 10000.0f;
static constexpr float POWER_LSB_PER_WATT = 100.0f;
static constexpr float FUNDAMENTAL_POWER_FACTOR = 4.0f;
static constexpr float ENERGY_LSB_PER_WH = 14400.0f;
static constexpr float PERIOD_CLOCK_HZ = 256000.0f;
static constexpr float HARMONIC_RATIO_ONE = 2097152.0f;  // 1.0 in the 3.21 signed format
static constexpr uint16_t HARMONIC_BLOCK_SIZE = 8;
static constexpr uint16_t HARMONIC_VHD_OFFSET = 6;
static constexpr uint16_t HARMONIC_IHD_OFFSET = 7;
static constexpr uint16_t HCONFIG_DEFAULT = 0x0008;
static constexpr uint8_t HCONFIG_HPHASE_SHIFT = 1;
static constexpr uint16_t HCONFIG_HRATE_DISABLED = 0x00E0;  // HRATE = 111: harmonic calculations off
static constexpr uint8_t HARMONICS_NEUTRAL = 3;
static constexpr uint32_t OVERVOLTAGE_ID_BASE = 0;  // 0 to 2, one per phase
static constexpr uint32_t ALERT_LEVELS_ID = 3;
static constexpr uint32_t SEQUENCE_ERROR_ID = 4;
static constexpr uint32_t PHASE_LOSS_CHECK_ID = 5;
static constexpr uint32_t SAG_ID_BASE = 6;  // 6 to 8, one per phase
static constexpr uint32_t PHASE_LOSS_CHECK_MS = 500;
// The chip finds no zero crossings in a voltage below a tenth of full scale; its RMS reading is then below this
static constexpr int32_t PHASE_PRESENT_RMS = 375972;
static constexpr uint32_t OVERVOLTAGE_HOLD_MS = 2000;
static constexpr uint16_t VRMS_REGISTERS[3] = {AVRMS, BVRMS, CVRMS};
static constexpr float SQRT_TWO = 1.41421356f;
static constexpr float VOLTAGE_GAIN_ONE = 8388608.0f;  // 2^23: the voltage gain registers add this fraction of 1
static constexpr float LEVEL_FULL_SCALE = 5326737.0f;  // the largest value the ADC output reaches
static constexpr uint16_t GAIN_PGA2_SHIFT = 3;
static constexpr uint16_t GAIN_PGA3_SHIFT = 6;

static void publish_if_set(sensor::Sensor *sens, float value) {
  if (sens != nullptr) {
    sens->publish_state(value);
  }
}

void IRAM_ATTR ADE7880Store::gpio_intr(ADE7880Store *arg) { arg->reset_done = true; }
void IRAM_ATTR ADE7880Store::gpio_intr0(ADE7880Store *arg) { arg->irq0_fired = true; }

void ADE7880::setup() {
  if (this->energy_interval_ != 0) {
    this->set_interval(this->energy_interval_, [this]() { this->poll_energy_(); });
  }
  if (this->irq0_pin_ != nullptr) {
    this->irq0_pin_->setup();
    this->irq0_pin_->attach_interrupt(ADE7880Store::gpio_intr0, &this->store_, gpio::INTERRUPT_FALLING_EDGE);
  }
  this->irq1_pin_->setup();
  if (this->reset_pin_ != nullptr) {
    this->reset_pin_->setup();
  }
  this->store_.irq1_pin = this->irq1_pin_->to_isr();
  this->irq1_pin_->attach_interrupt(ADE7880Store::gpio_intr, &this->store_, gpio::INTERRUPT_FALLING_EDGE);

  // if IRQ1 is already asserted, the cause must be determined
  if (this->irq1_pin_->digital_read() == 0) {
    ESP_LOGD(TAG, "IRQ1 found asserted during setup()");
    auto status1 = read_u32_register16_(STATUS1);
    if ((status1 & ~STATUS1_RSTDONE) != 0) {
      // not safe to proceed, must initiate reset
      ESP_LOGD(TAG, "IRQ1 asserted for !RSTDONE, resetting device");
      this->reset_device_();
      return;
    }
    if ((status1 & STATUS1_RSTDONE) == STATUS1_RSTDONE) {
      // safe to proceed, device has just completed reset cycle
      ESP_LOGD(TAG, "Acknowledging RSTDONE");
      this->write_u32_register16_(STATUS0, 0xFFFF);
      this->write_u32_register16_(STATUS1, 0xFFFF);
      this->init_device_();
      return;
    }
  }

  this->reset_device_();
}

void ADE7880::loop() {
  if (this->store_.reset_pending) {
    // check for completion of a reset cycle
    if (!this->store_.reset_done) {
      return;
    }
    ESP_LOGD(TAG, "Acknowledging RSTDONE");
    this->write_u32_register16_(STATUS0, 0xFFFFFFFF);
    this->write_u32_register16_(STATUS1, 0xFFFFFFFF);
    this->init_device_();
    this->store_.reset_done = false;
    this->store_.irq0_fired = false;
    this->store_.reset_pending = false;
    return;
  }

  const bool irq1 = this->store_.reset_done;
  const bool irq0 = this->store_.irq0_fired;
  if (!irq0 && !irq1) {
    return;
  }
  this->store_.reset_done = false;
  this->store_.irq0_fired = false;
  if ((this->mask0_ | this->mask1_) != 0) {
    this->handle_interrupts_();
  }
}

void ADE7880::handle_interrupts_() {
  const uint32_t status0 = this->read_u32_register16_(STATUS0) & this->mask0_;
  const uint32_t status1 = this->read_u32_register16_(STATUS1) & this->mask1_;
  // The phase of an event is only readable until the event is acknowledged, so read it first
  const uint16_t phstatus = this->read_u16_register16_(PHSTATUS);
  const uint16_t phsign = this->read_u16_register16_(PHSIGN);
  if (status0 != 0) {
    this->write_u32_register16_(STATUS0, status0);
  }
  if (status1 != 0) {
    this->write_u32_register16_(STATUS1, status1);
  }

  this->update_alert_levels_(phsign);
#ifdef USE_BINARY_SENSOR
  // The chip reports only the moment a level is crossed, so each event holds the sensor on for a while. At the
  // end of the hold the voltage is checked, which keeps the sensor on for as long as the condition lasts.
  for (uint8_t i = 0; i < 3; i++) {
    auto *channel = this->phase_channel_(i);
    if (channel == nullptr) {
      continue;
    }
    if ((status1 & STATUS1_OV) != 0 && channel->overvoltage != nullptr &&
        (phstatus & (1 << (PHSTATUS_OVPHASE_SHIFT + i))) != 0) {
      channel->overvoltage->publish_state(true);
      this->set_timeout(OVERVOLTAGE_ID_BASE + i, OVERVOLTAGE_HOLD_MS, [this, i]() { this->release_overvoltage_(i); });
    }
    if ((status1 & STATUS1_SAG) != 0 && channel->sag != nullptr &&
        (phstatus & (1 << (PHSTATUS_VSPHASE_SHIFT + i))) != 0) {
      channel->sag->publish_state(true);
      this->set_timeout(SAG_ID_BASE + i, OVERVOLTAGE_HOLD_MS, [this, i]() { this->release_sag_(i); });
    }
  }
  if ((status1 & STATUS1_SAG) != 0 && (phstatus & (7 << PHSTATUS_VSPHASE_SHIFT)) == 0) {
    ESP_LOGD(TAG, "Sag event ended before its phase could be read");
  }
#endif

#ifdef USE_BINARY_SENSOR
  if ((status1 & STATUS1_SEQERR) != 0 && this->phase_sequence_error_ != nullptr) {
    // The chip raises this at every zero crossing while the order is wrong, so each event extends the hold
    this->phase_sequence_error_->publish_state(true);
    this->set_timeout(SEQUENCE_ERROR_ID, OVERVOLTAGE_HOLD_MS,
                      [this]() { this->phase_sequence_error_->publish_state(false); });
  }
  for (uint8_t i = 0; i < 3; i++) {
    auto *channel = this->phase_channel_(i);
    if (channel != nullptr && channel->phase_loss != nullptr && (status1 & (1u << (STATUS1_ZXTOV_SHIFT + i))) != 0) {
      channel->phase_loss->publish_state(true);
      this->lost_phases_ |= 1 << i;
      // The chip does not say when the voltage is back, so look at the voltage until it is
      this->set_interval(PHASE_LOSS_CHECK_ID, PHASE_LOSS_CHECK_MS, [this]() { this->check_phase_loss_(); });
    }
  }
#endif

  // A new event during the handling above keeps the pin low without a new edge
  if ((status0 | status1) != 0) {
    if (this->irq0_pin_ != nullptr && !this->irq0_pin_->digital_read()) {
      this->store_.irq0_fired = true;
    }
    if (!this->irq1_pin_->digital_read()) {
      this->store_.reset_done = true;
    }
  }
}

void ADE7880::check_phase_loss_() {
  if (this->store_.reset_pending) {
    return;
  }
#ifdef USE_BINARY_SENSOR
  for (uint8_t i = 0; i < 3; i++) {
    if ((this->lost_phases_ & (1 << i)) != 0 && this->read_s24zp_register16_(VRMS_REGISTERS[i]) >= PHASE_PRESENT_RMS) {
      this->lost_phases_ &= ~(1 << i);
      this->phase_channel_(i)->phase_loss->publish_state(false);
    }
  }
#endif
  if (this->lost_phases_ == 0) {
    this->cancel_interval(PHASE_LOSS_CHECK_ID);
  }
}

PowerChannel *ADE7880::phase_channel_(uint8_t phase) const {
  PowerChannel *channels[] = {this->channel_a_, this->channel_b_, this->channel_c_};
  return channels[phase];
}

float ADE7880::read_phase_voltage_(uint8_t phase) {
  return this->read_s24zp_register16_(VRMS_REGISTERS[phase]) / this->voltage_scale_;
}

// The sag flag in PHSTATUS is only readable until the event is acknowledged, so the sensor is not driven from it
// after that. When the hold ends, a voltage that is still below the level keeps the sensor on.
void ADE7880::release_sag_(uint8_t phase) {
#ifdef USE_BINARY_SENSOR
  if (this->store_.reset_pending || this->read_phase_voltage_(phase) < this->sag_voltage_) {
    this->set_timeout(SAG_ID_BASE + phase, OVERVOLTAGE_HOLD_MS, [this, phase]() { this->release_sag_(phase); });
    return;
  }
  this->phase_channel_(phase)->sag->publish_state(false);
#endif
}

void ADE7880::release_overvoltage_(uint8_t phase) {
#ifdef USE_BINARY_SENSOR
  if (this->store_.reset_pending || this->read_phase_voltage_(phase) > this->overvoltage_voltage_) {
    this->set_timeout(OVERVOLTAGE_ID_BASE + phase, OVERVOLTAGE_HOLD_MS,
                      [this, phase]() { this->release_overvoltage_(phase); });
    return;
  }
  this->phase_channel_(phase)->overvoltage->publish_state(false);
#endif
}

void ADE7880::update_alert_levels_(uint16_t phsign) {
#ifdef USE_BINARY_SENSOR
  for (uint8_t i = 0; i < 3; i++) {
    auto *channel = this->phase_channel_(i);
    if (channel != nullptr && channel->exporting != nullptr) {
      channel->exporting->publish_state((phsign & (1 << i)) != 0);
    }
  }
#endif
}

void ADE7880::poll_alert_levels_() {
  if (this->store_.reset_pending || (this->mask0_ | this->mask1_) == 0) {
    return;
  }
  this->update_alert_levels_(this->read_u16_register16_(PHSIGN));
}

// Runs once the chip has measured for a while after every initialization. It gives the event sensors a state
// and settles phase loss from the measured voltage, which a restart (new gains, harmonics) may have changed.
void ADE7880::init_alert_states_() {
  if (this->store_.reset_pending) {
    return;
  }
#ifdef USE_BINARY_SENSOR
  // An event that arrived before this point has already set its sensor, so leave those alone
  auto publish_initial_off = [](binary_sensor::BinarySensor *sens) {
    if (sens != nullptr && !sens->has_state()) {
      sens->publish_state(false);
    }
  };
  for (uint8_t i = 0; i < 3; i++) {
    auto *channel = this->phase_channel_(i);
    if (channel == nullptr) {
      continue;
    }
    publish_initial_off(channel->overvoltage);
    publish_initial_off(channel->sag);
    if (channel->phase_loss == nullptr || (this->lost_phases_ & (1 << i)) != 0) {
      continue;
    }
    if (this->read_s24zp_register16_(VRMS_REGISTERS[i]) < PHASE_PRESENT_RMS) {
      this->lost_phases_ |= 1 << i;
      channel->phase_loss->publish_state(true);
      this->set_interval(PHASE_LOSS_CHECK_ID, PHASE_LOSS_CHECK_MS, [this]() { this->check_phase_loss_(); });
    } else {
      channel->phase_loss->publish_state(false);
    }
  }
  publish_initial_off(this->phase_sequence_error_);
#endif
  this->poll_alert_levels_();
}

// Level register value for a voltage. The sag and overvoltage comparators work on the peak of the signal
// before the voltage gain calibration, so undo the gain of the configured phases (their average)
uint32_t ADE7880::level_for_volts_(float volts) const {
  float gain_sum = 0;
  uint8_t count = 0;
  for (auto *channel : {this->channel_a_, this->channel_b_, this->channel_c_}) {
    if (channel != nullptr) {
      gain_sum += 1.0f + channel->voltage_gain_calibration / VOLTAGE_GAIN_ONE;
      count++;
    }
  }
  const float gain = count != 0 ? gain_sum / count : 1.0f;
  const float level = volts * this->voltage_scale_ * SQRT_TWO / gain;
  return static_cast<uint32_t>(std::min(level, LEVEL_FULL_SCALE));
}

template<typename F>
void ADE7880::update_sensor_from_s24zp_register16_(sensor::Sensor *sensor, uint16_t a_register, F &&f) {
  if (sensor == nullptr) {
    return;
  }

  float val = this->read_s24zp_register16_(a_register);
  sensor->publish_state(f(val));
}

template<typename F>
void ADE7880::update_sensor_from_s16_register16_(sensor::Sensor *sensor, uint16_t a_register, F &&f) {
  if (sensor == nullptr) {
    return;
  }

  float val = this->read_s16_register16_(a_register);
  sensor->publish_state(f(val));
}

void ADE7880::set_gains(uint8_t current_pga, uint8_t neutral_pga, uint8_t voltage_pga) {
  this->pga_[0] = current_pga;
  this->pga_[1] = neutral_pga;
  this->pga_[2] = voltage_pga;
  this->gain_register_ = current_pga | (neutral_pga << GAIN_PGA2_SHIFT) | (voltage_pga << GAIN_PGA3_SHIFT);
  // Each PGA setting n multiplies the signal by 2^n, which scales the readings by the same factor
  const float current_gain = 1 << current_pga;
  const float voltage_gain = 1 << voltage_pga;
  this->current_scale_ = CURRENT_LSB_PER_AMP * current_gain;
  this->neutral_scale_ = CURRENT_LSB_PER_AMP * (1 << neutral_pga);
  this->voltage_scale_ = VOLTAGE_LSB_PER_VOLT * voltage_gain;
  this->power_scale_ = POWER_LSB_PER_WATT * current_gain * voltage_gain;
  this->energy_scale_ = ENERGY_LSB_PER_WH * current_gain * voltage_gain;
}

void ADE7880::set_gain(uint8_t index, uint8_t gain) {
  if (gain != 1 && gain != 2 && gain != 4) {
    ESP_LOGW(TAG, "Gain %u is not 1, 2 or 4", gain);
    return;
  }
  // Energy still in the chip was measured with the old gain, so add it before the scale changes
  this->poll_energy_();
  // Gain 1, 2 or 4 is the register field value 0, 1 or 2
  this->set_gains(index == 0 ? gain >> 1 : this->pga_[0], index == 1 ? gain >> 1 : this->pga_[1],
                  index == 2 ? gain >> 1 : this->pga_[2]);
  this->settings_changed_ = true;
}

void ADE7880::set_harmonics_phase(uint8_t phase) {
  if (this->harmonics_ == nullptr || phase > HARMONICS_NEUTRAL) {
    ESP_LOGW(TAG, "Cannot select harmonics phase %u", phase);
    return;
  }
  this->harmonics_->phase = phase;
  this->settings_changed_ = true;
}

void ADE7880::set_harmonics_enabled(bool enabled) {
  auto *chan = this->harmonics_;
  if (chan == nullptr || chan->enabled == enabled) {
    return;
  }
  chan->enabled = enabled;
  this->settings_changed_ = true;
  if (!enabled) {
    // Nothing is read any more, so show that the old values are not current
    for (auto *sens :
         {chan->fundamental_voltage, chan->fundamental_current, chan->fundamental_active_power,
          chan->fundamental_reactive_power, chan->fundamental_apparent_power, chan->voltage_thd, chan->current_thd}) {
      if (sens != nullptr) {
        sens->publish_state(NAN);
      }
    }
    for (auto *harmonic : chan->harmonics) {
      if (harmonic == nullptr) {
        continue;
      }
      for (auto *sens :
           {harmonic->voltage_rms, harmonic->current_rms, harmonic->voltage_distortion, harmonic->current_distortion}) {
        if (sens != nullptr) {
          sens->publish_state(NAN);
        }
      }
    }
  }
}

void ADE7880::set_harmonic_order(uint8_t index, uint8_t order) {
  if (this->harmonics_ == nullptr || this->harmonics_->harmonics[index] == nullptr || order < 2 || order > 63) {
    ESP_LOGW(TAG, "Cannot set harmonic %u to order %u", index + 1, order);
    return;
  }
  for (uint8_t i = 0; i < HarmonicsChannel::MAX_HARMONICS; i++) {
    auto *other = this->harmonics_->harmonics[i];
    if (i != index && other != nullptr && other->order == order) {
      ESP_LOGW(TAG, "Harmonic order %u is already used", order);
      return;
    }
  }
  this->harmonics_->harmonics[index]->order = order;
  this->settings_changed_ = true;
}

void ADE7880::apply_settings() {
  if (!this->settings_changed_) {
    return;
  }
  this->settings_changed_ = false;
  // The reset clears the energy registers, so keep what they hold
  this->poll_energy_();
  // The chip is configured only after a reset, so restart it with the new values
  this->reset_device_();
}

void ADE7880::add_energy_(PowerChannel *channel, const EnergyRegisters &regs) {
  auto *total = this->total_;
  if (channel->forward_active_energy != nullptr || channel->reverse_active_energy != nullptr || total != nullptr) {
    // The ADE7880 has no separate forward/reverse active energy accumulators. The xWATTHR registers
    // accumulate signed energy since the last read (positive = imported/forward, negative = exported/
    // reverse), so split the value by sign into the forward and reverse running totals.
    const double val = this->read_s32_register16_(regs.watthr) / static_cast<double>(this->energy_scale_);
    if (val >= 0.0) {
      channel->forward_active_energy_total += val;
    } else {
      channel->reverse_active_energy_total -= val;
    }
    if (total != nullptr) {
      total->active_energy_total += val;
      // Imports and exports of different phases are kept apart, so they do not cancel each other
      if (val >= 0.0) {
        total->forward_active_energy_total += val;
      } else {
        total->reverse_active_energy_total -= val;
      }
    }
  }

  // Apparent and reactive energy registers are signed and reset when read, like the active energy ones
  if (channel->apparent_energy != nullptr || total != nullptr) {
    const double val = this->read_s32_register16_(regs.vahr) / static_cast<double>(this->energy_scale_);
    channel->apparent_energy_total += val;
    if (total != nullptr) {
      total->apparent_energy_total += val;
    }
  }
  if (channel->reactive_energy != nullptr || total != nullptr) {
    const double val = this->read_s32_register16_(regs.varhr) / static_cast<double>(this->energy_scale_);
    channel->reactive_energy_total += val;
    if (total != nullptr) {
      total->reactive_energy_total += val;
    }
  }
}

void ADE7880::poll_energy_() {
  if (this->store_.reset_pending) {
    return;
  }
  if (this->channel_a_ != nullptr) {
    this->add_energy_(this->channel_a_, {AWATTHR, AVAHR, AFVARHR});
  }
  if (this->channel_b_ != nullptr) {
    this->add_energy_(this->channel_b_, {BWATTHR, BVAHR, BFVARHR});
  }
  if (this->channel_c_ != nullptr) {
    this->add_energy_(this->channel_c_, {CWATTHR, CVAHR, CFVARHR});
  }
}

void ADE7880::publish_energy_(PowerChannel *channel) {
  publish_if_set(channel->forward_active_energy, channel->forward_active_energy_total);
  publish_if_set(channel->reverse_active_energy, channel->reverse_active_energy_total);
  publish_if_set(channel->apparent_energy, channel->apparent_energy_total);
  publish_if_set(channel->reactive_energy, channel->reactive_energy_total);
}

void ADE7880::update_active_power_(PowerChannel *channel, uint16_t a_register) {
  if (channel->active_power == nullptr && this->total_ == nullptr) {
    return;
  }
  const float power = this->read_s24zp_register16_(a_register) / this->power_scale_;
  this->sums_.active_power += power;
  if (channel->active_power != nullptr) {
    channel->active_power->publish_state(power);
  }
}

void ADE7880::update_apparent_power_(PowerChannel *channel, uint16_t a_register) {
  if (channel->apparent_power == nullptr && this->total_ == nullptr) {
    return;
  }
  const float power = this->read_s24zp_register16_(a_register) / this->power_scale_;
  this->sums_.apparent_power += power;
  if (channel->apparent_power != nullptr) {
    channel->apparent_power->publish_state(power);
  }
}

void ADE7880::update_totals_() {
  auto *total = this->total_;
  if (total->active_power != nullptr) {
    total->active_power->publish_state(this->sums_.active_power);
  }
  if (total->apparent_power != nullptr) {
    total->apparent_power->publish_state(this->sums_.apparent_power);
  }
  publish_if_set(total->active_energy, total->active_energy_total);
  publish_if_set(total->forward_active_energy, total->forward_active_energy_total);
  publish_if_set(total->reverse_active_energy, total->reverse_active_energy_total);
  publish_if_set(total->apparent_energy, total->apparent_energy_total);
  publish_if_set(total->reactive_energy, total->reactive_energy_total);
}

void ADE7880::update_phase_extras_(PowerChannel *channel, const PhaseRegisters &regs) {
  if (channel->frequency != nullptr) {
    // The period register counts in units of 1/256000 s, minus one
    channel->frequency->publish_state(PERIOD_CLOCK_HZ / (this->read_u16_register16_(regs.period) + 1.0f));
  }

  if (channel->voltage_current_angle != nullptr) {
    // The angle register counts in units of 1/256000 s; convert to degrees at the configured line frequency
    float angle = this->read_u16_register16_(regs.angle) * 360.0f * this->frequency_ / PERIOD_CLOCK_HZ;
    // The register holds how long the current lags the voltage; report a current that leads as negative
    if (angle > 180.0f) {
      angle -= 360.0f;
    }
    channel->voltage_current_angle->publish_state(angle);
  }
}

void ADE7880::update_harmonics_() {
  auto *chan = this->harmonics_;
  // Distortion registers are signed 3.21 fixed point ratios
  auto to_percent = [](float val) { return val * 100.0f / HARMONIC_RATIO_ONE; };
  const bool neutral = chan->phase == HARMONICS_NEUTRAL;
  const float harmonic_current_scale = neutral ? this->neutral_scale_ : this->current_scale_;
  // The neutral has no voltage, so everything that needs one has no value
  auto no_value = [](sensor::Sensor *sens) {
    if (sens != nullptr) {
      sens->publish_state(NAN);
    }
  };

  if (neutral) {
    no_value(chan->fundamental_voltage);
    no_value(chan->fundamental_current);
    no_value(chan->fundamental_active_power);
    no_value(chan->fundamental_reactive_power);
    no_value(chan->fundamental_apparent_power);
    no_value(chan->voltage_thd);
    no_value(chan->current_thd);
  } else {
    this->update_sensor_from_s24zp_register16_(chan->fundamental_voltage, FVRMS,
                                               [scale = this->voltage_scale_](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->fundamental_current, FIRMS,
                                               [scale = this->current_scale_](float val) { return val / scale; });
    // The fundamental power registers count four times as many steps per watt as the total power ones
    const float fundamental_power_scale = this->power_scale_ * FUNDAMENTAL_POWER_FACTOR;
    this->update_sensor_from_s24zp_register16_(chan->fundamental_active_power, FWATT,
                                               [scale = fundamental_power_scale](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->fundamental_reactive_power, FVAR,
                                               [scale = fundamental_power_scale](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->fundamental_apparent_power, FVA,
                                               [scale = fundamental_power_scale](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->voltage_thd, VTHDN, to_percent);
    this->update_sensor_from_s24zp_register16_(chan->current_thd, ITHDN, to_percent);
  }

  for (uint8_t i = 0; i < HarmonicsChannel::MAX_HARMONICS; i++) {
    auto *harmonic = chan->harmonics[i];
    if (harmonic == nullptr) {
      continue;
    }
    // The X, Y and Z register blocks are laid out one after another
    const uint16_t base = HXVRMS + i * HARMONIC_BLOCK_SIZE;
    if (neutral) {
      no_value(harmonic->voltage_rms);
      no_value(harmonic->voltage_distortion);
    } else {
      this->update_sensor_from_s24zp_register16_(harmonic->voltage_rms, base,
                                                 [scale = this->voltage_scale_](float val) { return val / scale; });
      this->update_sensor_from_s24zp_register16_(harmonic->voltage_distortion, base + HARMONIC_VHD_OFFSET, to_percent);
    }
    this->update_sensor_from_s24zp_register16_(harmonic->current_rms, base + 1,
                                               [scale = harmonic_current_scale](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(harmonic->current_distortion, base + HARMONIC_IHD_OFFSET, to_percent);
  }
}

void ADE7880::update() {
  if (this->store_.reset_pending) {
    return;
  }

  auto start = millis();
  this->sums_ = {};
  if (this->energy_interval_ == 0) {
    this->poll_energy_();
  }

  if (this->channel_n_ != nullptr) {
    auto *chan = this->channel_n_;
    this->update_sensor_from_s24zp_register16_(chan->current, NIRMS,
                                               [scale = this->neutral_scale_](float val) { return val / scale; });
  }

  if (this->channel_a_ != nullptr) {
    auto *chan = this->channel_a_;
    this->update_sensor_from_s24zp_register16_(chan->current, AIRMS,
                                               [scale = this->current_scale_](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->voltage, AVRMS,
                                               [scale = this->voltage_scale_](float val) { return val / scale; });
    this->update_active_power_(chan, AWATT);
    this->update_apparent_power_(chan, AVA);
    this->update_sensor_from_s16_register16_(chan->power_factor, APF,
                                             [](float val) { return std::abs(val / -327.68f); });
    this->publish_energy_(chan);
    this->update_phase_extras_(chan, {APERIOD, ANGLE0});
  }

  if (this->channel_b_ != nullptr) {
    auto *chan = this->channel_b_;
    this->update_sensor_from_s24zp_register16_(chan->current, BIRMS,
                                               [scale = this->current_scale_](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->voltage, BVRMS,
                                               [scale = this->voltage_scale_](float val) { return val / scale; });
    this->update_active_power_(chan, BWATT);
    this->update_apparent_power_(chan, BVA);
    this->update_sensor_from_s16_register16_(chan->power_factor, BPF,
                                             [](float val) { return std::abs(val / -327.68f); });
    this->publish_energy_(chan);
    this->update_phase_extras_(chan, {BPERIOD, ANGLE1});
  }

  if (this->channel_c_ != nullptr) {
    auto *chan = this->channel_c_;
    this->update_sensor_from_s24zp_register16_(chan->current, CIRMS,
                                               [scale = this->current_scale_](float val) { return val / scale; });
    this->update_sensor_from_s24zp_register16_(chan->voltage, CVRMS,
                                               [scale = this->voltage_scale_](float val) { return val / scale; });
    this->update_active_power_(chan, CWATT);
    this->update_apparent_power_(chan, CVA);
    this->update_sensor_from_s16_register16_(chan->power_factor, CPF,
                                             [](float val) { return std::abs(val / -327.68f); });
    this->publish_energy_(chan);
    this->update_phase_extras_(chan, {CPERIOD, ANGLE2});
  }

  this->poll_alert_levels_();

  if (this->total_ != nullptr) {
    this->update_totals_();
  }

  if (this->harmonics_ != nullptr && this->harmonics_->enabled) {
    this->update_harmonics_();
  }

  ESP_LOGD(TAG, "update took %" PRIu32 " ms", millis() - start);
}

void ADE7880::dump_config() {
  ESP_LOGCONFIG(TAG,
                "ADE7880:\n"
                "  Frequency: %.0f Hz\n"
                "  Gain register: 0x%04X\n"
                "  Energy update interval: %" PRIu32 " ms (0 = with every update)\n"
                "  Die version: %u",
                this->frequency_, this->gain_register_, this->energy_interval_, this->version_);
  if (this->sag_voltage_ > 0.0f) {
    ESP_LOGCONFIG(TAG, "  Sag below %.0f V for %u half cycles", this->sag_voltage_, this->sag_cycles_);
  }
  if (this->overvoltage_voltage_ > 0.0f) {
    ESP_LOGCONFIG(TAG, "  Overvoltage above %.0f V", this->overvoltage_voltage_);
  }
#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "Phase Sequence Error", this->phase_sequence_error_);
#endif
  LOG_PIN("  IRQ0  Pin: ", this->irq0_pin_);
  LOG_PIN("  IRQ1  Pin: ", this->irq1_pin_);
  LOG_PIN("  RESET Pin: ", this->reset_pin_);

  if (this->total_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Total:");
    LOG_SENSOR("    ", "Active Power", this->total_->active_power);
    LOG_SENSOR("    ", "Apparent Power", this->total_->apparent_power);
    LOG_SENSOR("    ", "Active Energy", this->total_->active_energy);
    LOG_SENSOR("    ", "Forward Active Energy", this->total_->forward_active_energy);
    LOG_SENSOR("    ", "Reverse Active Energy", this->total_->reverse_active_energy);
    LOG_SENSOR("    ", "Apparent Energy", this->total_->apparent_energy);
    LOG_SENSOR("    ", "Reactive Energy", this->total_->reactive_energy);
  }

  if (this->channel_a_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Phase A:");
    LOG_SENSOR("    ", "Current", this->channel_a_->current);
    LOG_SENSOR("    ", "Voltage", this->channel_a_->voltage);
    LOG_SENSOR("    ", "Active Power", this->channel_a_->active_power);
#ifdef USE_BINARY_SENSOR
    LOG_BINARY_SENSOR("    ", "Sag", this->channel_a_->sag);
    LOG_BINARY_SENSOR("    ", "Overvoltage", this->channel_a_->overvoltage);
    LOG_BINARY_SENSOR("    ", "Exporting", this->channel_a_->exporting);
    LOG_BINARY_SENSOR("    ", "Phase Loss", this->channel_a_->phase_loss);
#endif
    LOG_SENSOR("    ", "Apparent Power", this->channel_a_->apparent_power);
    LOG_SENSOR("    ", "Power Factor", this->channel_a_->power_factor);
    LOG_SENSOR("    ", "Forward Active Energy", this->channel_a_->forward_active_energy);
    LOG_SENSOR("    ", "Reverse Active Energy", this->channel_a_->reverse_active_energy);
    LOG_SENSOR("    ", "Frequency", this->channel_a_->frequency);
    LOG_SENSOR("    ", "Voltage Current Angle", this->channel_a_->voltage_current_angle);
    LOG_SENSOR("    ", "Apparent Energy", this->channel_a_->apparent_energy);
    LOG_SENSOR("    ", "Reactive Energy", this->channel_a_->reactive_energy);
    ESP_LOGCONFIG(TAG,
                  "    Calibration:\n"
                  "     Current: %" PRId32 "\n"
                  "     Voltage: %" PRId32 "\n"
                  "     Power: %" PRId32 "\n"
                  "     Phase Angle: %u",
                  this->channel_a_->current_gain_calibration, this->channel_a_->voltage_gain_calibration,
                  this->channel_a_->power_gain_calibration, this->channel_a_->phase_angle_calibration);
  }

  if (this->channel_b_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Phase B:");
    LOG_SENSOR("    ", "Current", this->channel_b_->current);
    LOG_SENSOR("    ", "Voltage", this->channel_b_->voltage);
    LOG_SENSOR("    ", "Active Power", this->channel_b_->active_power);
#ifdef USE_BINARY_SENSOR
    LOG_BINARY_SENSOR("    ", "Sag", this->channel_b_->sag);
    LOG_BINARY_SENSOR("    ", "Overvoltage", this->channel_b_->overvoltage);
    LOG_BINARY_SENSOR("    ", "Exporting", this->channel_b_->exporting);
    LOG_BINARY_SENSOR("    ", "Phase Loss", this->channel_b_->phase_loss);
#endif
    LOG_SENSOR("    ", "Apparent Power", this->channel_b_->apparent_power);
    LOG_SENSOR("    ", "Power Factor", this->channel_b_->power_factor);
    LOG_SENSOR("    ", "Forward Active Energy", this->channel_b_->forward_active_energy);
    LOG_SENSOR("    ", "Reverse Active Energy", this->channel_b_->reverse_active_energy);
    LOG_SENSOR("    ", "Frequency", this->channel_b_->frequency);
    LOG_SENSOR("    ", "Voltage Current Angle", this->channel_b_->voltage_current_angle);
    LOG_SENSOR("    ", "Apparent Energy", this->channel_b_->apparent_energy);
    LOG_SENSOR("    ", "Reactive Energy", this->channel_b_->reactive_energy);
    ESP_LOGCONFIG(TAG,
                  "    Calibration:\n"
                  "     Current: %" PRId32 "\n"
                  "     Voltage: %" PRId32 "\n"
                  "     Power: %" PRId32 "\n"
                  "     Phase Angle: %u",
                  this->channel_b_->current_gain_calibration, this->channel_b_->voltage_gain_calibration,
                  this->channel_b_->power_gain_calibration, this->channel_b_->phase_angle_calibration);
  }

  if (this->channel_c_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Phase C:");
    LOG_SENSOR("    ", "Current", this->channel_c_->current);
    LOG_SENSOR("    ", "Voltage", this->channel_c_->voltage);
    LOG_SENSOR("    ", "Active Power", this->channel_c_->active_power);
#ifdef USE_BINARY_SENSOR
    LOG_BINARY_SENSOR("    ", "Sag", this->channel_c_->sag);
    LOG_BINARY_SENSOR("    ", "Overvoltage", this->channel_c_->overvoltage);
    LOG_BINARY_SENSOR("    ", "Exporting", this->channel_c_->exporting);
    LOG_BINARY_SENSOR("    ", "Phase Loss", this->channel_c_->phase_loss);
#endif
    LOG_SENSOR("    ", "Apparent Power", this->channel_c_->apparent_power);
    LOG_SENSOR("    ", "Power Factor", this->channel_c_->power_factor);
    LOG_SENSOR("    ", "Forward Active Energy", this->channel_c_->forward_active_energy);
    LOG_SENSOR("    ", "Reverse Active Energy", this->channel_c_->reverse_active_energy);
    LOG_SENSOR("    ", "Frequency", this->channel_c_->frequency);
    LOG_SENSOR("    ", "Voltage Current Angle", this->channel_c_->voltage_current_angle);
    LOG_SENSOR("    ", "Apparent Energy", this->channel_c_->apparent_energy);
    LOG_SENSOR("    ", "Reactive Energy", this->channel_c_->reactive_energy);
    ESP_LOGCONFIG(TAG,
                  "    Calibration:\n"
                  "     Current: %" PRId32 "\n"
                  "     Voltage: %" PRId32 "\n"
                  "     Power: %" PRId32 "\n"
                  "     Phase Angle: %u",
                  this->channel_c_->current_gain_calibration, this->channel_c_->voltage_gain_calibration,
                  this->channel_c_->power_gain_calibration, this->channel_c_->phase_angle_calibration);
  }

  if (this->channel_n_ != nullptr) {
    ESP_LOGCONFIG(TAG, "  Neutral:");
    LOG_SENSOR("    ", "Current", this->channel_n_->current);
    ESP_LOGCONFIG(TAG,
                  "    Calibration:\n"
                  "     Current: %" PRId32,
                  this->channel_n_->current_gain_calibration);
  }

  if (auto *chan = this->harmonics_; chan != nullptr) {
    static constexpr const char *PHASES[] = {"A", "B", "C", "Neutral"};
    ESP_LOGCONFIG(TAG, "  Harmonics (analyzing %s, %s):", PHASES[chan->phase],
                  chan->enabled ? LOG_STR_LITERAL("on") : LOG_STR_LITERAL("off"));
    LOG_SENSOR("    ", "Fundamental Voltage", chan->fundamental_voltage);
    LOG_SENSOR("    ", "Fundamental Current", chan->fundamental_current);
    LOG_SENSOR("    ", "Fundamental Active Power", chan->fundamental_active_power);
    LOG_SENSOR("    ", "Fundamental Reactive Power", chan->fundamental_reactive_power);
    LOG_SENSOR("    ", "Fundamental Apparent Power", chan->fundamental_apparent_power);
    LOG_SENSOR("    ", "Voltage THD", chan->voltage_thd);
    LOG_SENSOR("    ", "Current THD", chan->current_thd);
    for (auto *harmonic : chan->harmonics) {
      if (harmonic == nullptr) {
        continue;
      }
      ESP_LOGCONFIG(TAG, "    Harmonic %u:", harmonic->order);
      LOG_SENSOR("      ", "Voltage RMS", harmonic->voltage_rms);
      LOG_SENSOR("      ", "Current RMS", harmonic->current_rms);
      LOG_SENSOR("      ", "Voltage Distortion", harmonic->voltage_distortion);
      LOG_SENSOR("      ", "Current Distortion", harmonic->current_distortion);
    }
  }

  LOG_I2C_DEVICE(this);
  LOG_UPDATE_INTERVAL(this);
}

void ADE7880::calibrate_s10zp_reading_(uint16_t a_register, int16_t calibration) {
  if (calibration == 0) {
    return;
  }

  this->write_s10zp_register16_(a_register, calibration);
}

void ADE7880::calibrate_s24zpse_reading_(uint16_t a_register, int32_t calibration) {
  if (calibration == 0) {
    return;
  }

  this->write_s24zpse_register16_(a_register, calibration);
}

void ADE7880::init_device_() {
  // The chip has no ID register, only the die version; version 1 is the one the datasheet's silicon anomaly list covers
  this->version_ = this->read_u8_register16_(VERSION);
  ESP_LOGD(TAG, "Die version: %u", this->version_);

  this->write_u8_register16_(CONFIG2, CONFIG2_I2C_LOCK);

  this->write_u16_register16_(GAIN, this->gain_register_);

  if (this->frequency_ > 55) {
    this->write_u16_register16_(COMPMODE, COMPMODE_DEFAULT | COMPMODE_SELFREQ);
  }

  if (this->channel_n_ != nullptr) {
    this->calibrate_s24zpse_reading_(NIGAIN, this->channel_n_->current_gain_calibration);
  }

  if (this->channel_a_ != nullptr) {
    this->calibrate_s24zpse_reading_(AIGAIN, this->channel_a_->current_gain_calibration);
    this->calibrate_s24zpse_reading_(AVGAIN, this->channel_a_->voltage_gain_calibration);
    this->calibrate_s24zpse_reading_(APGAIN, this->channel_a_->power_gain_calibration);
    this->calibrate_s10zp_reading_(APHCAL, this->channel_a_->phase_angle_calibration);
  }

  if (this->channel_b_ != nullptr) {
    this->calibrate_s24zpse_reading_(BIGAIN, this->channel_b_->current_gain_calibration);
    this->calibrate_s24zpse_reading_(BVGAIN, this->channel_b_->voltage_gain_calibration);
    this->calibrate_s24zpse_reading_(BPGAIN, this->channel_b_->power_gain_calibration);
    this->calibrate_s10zp_reading_(BPHCAL, this->channel_b_->phase_angle_calibration);
  }

  if (this->channel_c_ != nullptr) {
    this->calibrate_s24zpse_reading_(CIGAIN, this->channel_c_->current_gain_calibration);
    this->calibrate_s24zpse_reading_(CVGAIN, this->channel_c_->voltage_gain_calibration);
    this->calibrate_s24zpse_reading_(CPGAIN, this->channel_c_->power_gain_calibration);
    this->calibrate_s10zp_reading_(CPHCAL, this->channel_c_->phase_angle_calibration);
  }

  if (this->harmonics_ != nullptr) {
    static constexpr uint16_t INDEX_REGISTERS[HarmonicsChannel::MAX_HARMONICS] = {HX_REG, HY_REG, HZ_REG};
    for (uint8_t i = 0; i < HarmonicsChannel::MAX_HARMONICS; i++) {
      if (auto *harmonic = this->harmonics_->harmonics[i]; harmonic != nullptr) {
        this->write_u8_register16_(INDEX_REGISTERS[i], harmonic->order);
      }
    }
    uint16_t hconfig = HCONFIG_DEFAULT | (this->harmonics_->phase << HCONFIG_HPHASE_SHIFT);
    if (!this->harmonics_->enabled) {
      hconfig |= HCONFIG_HRATE_DISABLED;
    }
    this->write_u16_register16_(HCONFIG, hconfig);
  }

  this->mask0_ = 0;
  this->mask1_ = 0;
#ifdef USE_BINARY_SENSOR
  for (auto *channel : {this->channel_a_, this->channel_b_, this->channel_c_}) {
    if (channel == nullptr) {
      continue;
    }
    if (channel->sag != nullptr) {
      this->mask1_ |= STATUS1_SAG;
    }
    if (channel->overvoltage != nullptr) {
      this->mask1_ |= STATUS1_OV;
    }
    if (channel->exporting != nullptr) {
      this->mask0_ |= STATUS0_REVAP_ALL;
    }
  }
  if (this->phase_sequence_error_ != nullptr) {
    this->mask1_ |= STATUS1_SEQERR;
  }
  this->lost_phases_ = 0;
  bool phase_loss = false;
  PowerChannel *phase_channels[] = {this->channel_a_, this->channel_b_, this->channel_c_};
  for (uint8_t i = 0; i < 3; i++) {
    if (phase_channels[i] != nullptr && phase_channels[i]->phase_loss != nullptr) {
      this->mask1_ |= 1u << (STATUS1_ZXTOV_SHIFT + i);
      phase_loss = true;
    }
  }
  if (phase_loss) {
    this->write_u16_register16_(ZXTOUT, this->phase_loss_ticks_);
  }
#endif
  if ((this->mask1_ & STATUS1_SAG) != 0) {
    // Writing the cycle count after the level makes the first result cover a full count
    this->write_u32_register16_(SAGLVL, this->level_for_volts_(this->sag_voltage_));
    this->write_u8_register16_(SAGCYC, this->sag_cycles_);
  }
  if ((this->mask1_ & STATUS1_OV) != 0) {
    this->write_u32_register16_(OVLVL, this->level_for_volts_(this->overvoltage_voltage_));
  }

  // write three default values to data memory RAM to flush the I2C write queue
  this->write_s32_register16_(VLEVEL, 0);
  this->write_s32_register16_(VLEVEL, 0);
  this->write_s32_register16_(VLEVEL, 0);

  this->write_u8_register16_(DSPWP_SEL, DSPWP_SEL_SET);
  this->write_u8_register16_(DSPWP_SET, DSPWP_SET_RO);
  this->write_u16_register16_(RUN, RUN_ENABLE);

  // Interrupts are enabled only now, so nothing from the start-up reaches the pins
  if (this->mask0_ != 0) {
    this->write_u32_register16_(MASK0, this->mask0_);
  }
  if (this->mask1_ != 0) {
    this->write_u32_register16_(MASK1, this->mask1_);
  }
  // The levels are known once the DSP has run for a while
  this->set_timeout(ALERT_LEVELS_ID, 1000, [this]() { this->init_alert_states_(); });
}

void ADE7880::reset_device_() {
  this->store_.reset_done = false;
  if (this->reset_pin_ != nullptr) {
    ESP_LOGD(TAG, "Reset device using RESET pin");
    pulse_reset(this->reset_pin_, {.low_ms = 1});
  } else {
    ESP_LOGD(TAG, "Reset device using SWRST command");
    this->write_u16_register16_(CONFIG, CONFIG_SWRST);
  }
  this->store_.reset_pending = true;
}

}  // namespace esphome::ade7880
