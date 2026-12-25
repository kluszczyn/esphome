#pragma once

// This component was developed using knowledge gathered by a number
// of people who reverse-engineered the Shelly 3EM:
//
// @AndreKR on GitHub
// Axel (@Axel830 on GitHub)
// Marko (@goodkiller on GitHub)
// Michaël Piron (@michaelpiron on GitHub)
// Theo Arends (@arendst on GitHub)

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif

#include "ade7880_registers.h"

namespace esphome::ade7880 {

struct NeutralChannel {
  void set_current(sensor::Sensor *sens) { this->current = sens; }

  void set_current_gain_calibration(int32_t val) { this->current_gain_calibration = val; }

  sensor::Sensor *current{nullptr};
  int32_t current_gain_calibration{0};
};

// Energy totals are double: a float stops adding small steps once the total is large (a step is lost below 28 W
// at 65 kWh and below 112 W at 262 kWh when added every 500 ms)
struct PowerChannel {
  void set_current(sensor::Sensor *sens) { this->current = sens; }
  void set_voltage(sensor::Sensor *sens) { this->voltage = sens; }
  void set_active_power(sensor::Sensor *sens) { this->active_power = sens; }
  void set_apparent_power(sensor::Sensor *sens) { this->apparent_power = sens; }
  void set_power_factor(sensor::Sensor *sens) { this->power_factor = sens; }
  void set_frequency(sensor::Sensor *sens) { this->frequency = sens; }
  void set_voltage_current_angle(sensor::Sensor *sens) { this->voltage_current_angle = sens; }
  void set_apparent_energy(sensor::Sensor *sens) { this->apparent_energy = sens; }
  void set_reactive_energy(sensor::Sensor *sens) { this->reactive_energy = sens; }
#ifdef USE_BINARY_SENSOR
  void set_sag(binary_sensor::BinarySensor *sens) { this->sag = sens; }
  void set_overvoltage(binary_sensor::BinarySensor *sens) { this->overvoltage = sens; }
  void set_exporting(binary_sensor::BinarySensor *sens) { this->exporting = sens; }
  void set_phase_loss(binary_sensor::BinarySensor *sens) { this->phase_loss = sens; }
#endif
  void set_forward_active_energy(sensor::Sensor *sens) { this->forward_active_energy = sens; }
  void set_reverse_active_energy(sensor::Sensor *sens) { this->reverse_active_energy = sens; }

  void set_current_gain_calibration(int32_t val) { this->current_gain_calibration = val; }
  void set_voltage_gain_calibration(int32_t val) { this->voltage_gain_calibration = val; }
  void set_power_gain_calibration(int32_t val) { this->power_gain_calibration = val; }
  void set_phase_angle_calibration(int32_t val) { this->phase_angle_calibration = val; }

  sensor::Sensor *current{nullptr};
  sensor::Sensor *voltage{nullptr};
  sensor::Sensor *active_power{nullptr};
  sensor::Sensor *apparent_power{nullptr};
  sensor::Sensor *power_factor{nullptr};
  sensor::Sensor *frequency{nullptr};
  sensor::Sensor *voltage_current_angle{nullptr};
  sensor::Sensor *apparent_energy{nullptr};
  sensor::Sensor *reactive_energy{nullptr};
  sensor::Sensor *forward_active_energy{nullptr};
  sensor::Sensor *reverse_active_energy{nullptr};
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *sag{nullptr};
  binary_sensor::BinarySensor *overvoltage{nullptr};
  binary_sensor::BinarySensor *exporting{nullptr};
  binary_sensor::BinarySensor *phase_loss{nullptr};
#endif
  int32_t current_gain_calibration{0};
  int32_t voltage_gain_calibration{0};
  int32_t power_gain_calibration{0};
  uint16_t phase_angle_calibration{0};
  double forward_active_energy_total{0};
  double reverse_active_energy_total{0};
  double apparent_energy_total{0};
  double reactive_energy_total{0};
};

// Sums over the configured phases. The energy values are net: a phase that exports subtracts from the total.
struct TotalChannel {
  void set_active_power(sensor::Sensor *sens) { this->active_power = sens; }
  void set_apparent_power(sensor::Sensor *sens) { this->apparent_power = sens; }
  void set_active_energy(sensor::Sensor *sens) { this->active_energy = sens; }
  void set_forward_active_energy(sensor::Sensor *sens) { this->forward_active_energy = sens; }
  void set_reverse_active_energy(sensor::Sensor *sens) { this->reverse_active_energy = sens; }
  void set_apparent_energy(sensor::Sensor *sens) { this->apparent_energy = sens; }
  void set_reactive_energy(sensor::Sensor *sens) { this->reactive_energy = sens; }

  sensor::Sensor *active_power{nullptr};
  sensor::Sensor *apparent_power{nullptr};
  sensor::Sensor *active_energy{nullptr};
  sensor::Sensor *forward_active_energy{nullptr};
  sensor::Sensor *reverse_active_energy{nullptr};
  sensor::Sensor *apparent_energy{nullptr};
  sensor::Sensor *reactive_energy{nullptr};
  double active_energy_total{0};
  double forward_active_energy_total{0};
  double reverse_active_energy_total{0};
  double apparent_energy_total{0};
  double reactive_energy_total{0};
};

// What the phases added up to during one update (power only; energy is added up in the channels)
struct PhaseSums {
  float active_power{0};
  float apparent_power{0};
};

struct Harmonic {
  void set_order(uint8_t val) { this->order = val; }
  void set_voltage_rms(sensor::Sensor *sens) { this->voltage_rms = sens; }
  void set_current_rms(sensor::Sensor *sens) { this->current_rms = sens; }
  void set_voltage_distortion(sensor::Sensor *sens) { this->voltage_distortion = sens; }
  void set_current_distortion(sensor::Sensor *sens) { this->current_distortion = sens; }

  sensor::Sensor *voltage_rms{nullptr};
  sensor::Sensor *current_rms{nullptr};
  sensor::Sensor *voltage_distortion{nullptr};
  sensor::Sensor *current_distortion{nullptr};
  uint8_t order{0};
};

// The harmonic engine analyzes one phase (or the neutral) at a time and tracks up to three harmonics
struct HarmonicsChannel {
  static constexpr uint8_t MAX_HARMONICS = 3;

  void set_phase(uint8_t val) { this->phase = val; }
  void set_enabled(bool val) { this->enabled = val; }
  void set_fundamental_voltage(sensor::Sensor *sens) { this->fundamental_voltage = sens; }
  void set_fundamental_current(sensor::Sensor *sens) { this->fundamental_current = sens; }
  void set_fundamental_active_power(sensor::Sensor *sens) { this->fundamental_active_power = sens; }
  void set_fundamental_reactive_power(sensor::Sensor *sens) { this->fundamental_reactive_power = sens; }
  void set_fundamental_apparent_power(sensor::Sensor *sens) { this->fundamental_apparent_power = sens; }
  void set_voltage_thd(sensor::Sensor *sens) { this->voltage_thd = sens; }
  void set_current_thd(sensor::Sensor *sens) { this->current_thd = sens; }
  void set_harmonic(uint8_t index, Harmonic *harmonic) { this->harmonics[index] = harmonic; }

  Harmonic *harmonics[MAX_HARMONICS]{};
  sensor::Sensor *fundamental_voltage{nullptr};
  sensor::Sensor *fundamental_current{nullptr};
  sensor::Sensor *fundamental_active_power{nullptr};
  sensor::Sensor *fundamental_reactive_power{nullptr};
  sensor::Sensor *fundamental_apparent_power{nullptr};
  sensor::Sensor *voltage_thd{nullptr};
  sensor::Sensor *current_thd{nullptr};
  uint8_t phase{0};  // HCONFIG HPHASE: 0 = A, 1 = B, 2 = C, 3 = neutral
  bool enabled{true};
};

// Store data in a class that doesn't use multiple-inheritance (no vtables in flash!)
struct ADE7880Store {
  volatile bool reset_done{false};  // IRQ1 went low: a finished reset, or an enabled event
  volatile bool irq0_fired{false};  // IRQ0 went low: an enabled event
  bool reset_pending{false};
  ISRInternalGPIOPin irq1_pin;

  static void gpio_intr(ADE7880Store *arg);
  static void gpio_intr0(ADE7880Store *arg);
};

// Registers read for the optional per-phase sensors added on top of the basic set
struct PhaseRegisters {
  uint16_t period;
  uint16_t angle;
};

// Energy registers of one phase; reading one clears it
struct EnergyRegisters {
  uint16_t watthr;
  uint16_t vahr;
  uint16_t varhr;
};

class ADE7880 final : public i2c::I2CDevice, public PollingComponent {
 public:
  void set_irq0_pin(InternalGPIOPin *pin) { this->irq0_pin_ = pin; }
  void set_irq1_pin(InternalGPIOPin *pin) { this->irq1_pin_ = pin; }
  void set_reset_pin(InternalGPIOPin *pin) { this->reset_pin_ = pin; }
  void set_frequency(float frequency) { this->frequency_ = frequency; }
  // Each argument is the PGA setting 0, 1 or 2 for a gain of 1, 2 or 4
  void set_gains(uint8_t current_pga, uint8_t neutral_pga, uint8_t voltage_pga);
  // Runtime changes, used by the actions. Nothing reaches the chip until apply_settings() restarts it.
  // Index 0 = phase currents, 1 = neutral current, 2 = voltages; the gain is 1, 2 or 4.
  void set_gain(uint8_t index, uint8_t gain);
  void set_harmonics_phase(uint8_t phase);
  void set_harmonics_enabled(bool enabled);
  void set_harmonic_order(uint8_t index, uint8_t order);
  void apply_settings();
  // Read the energy registers on their own schedule; 0 reads them with every update
  void set_energy_update_interval(uint32_t interval_ms) { this->energy_interval_ = interval_ms; }
  void set_channel_n(NeutralChannel *channel) { this->channel_n_ = channel; }
  void set_channel_a(PowerChannel *channel) { this->channel_a_ = channel; }
  void set_channel_b(PowerChannel *channel) { this->channel_b_ = channel; }
  void set_channel_c(PowerChannel *channel) { this->channel_c_ = channel; }
  void set_harmonics(HarmonicsChannel *channel) { this->harmonics_ = channel; }
  void set_total(TotalChannel *channel) { this->total_ = channel; }
  // Voltage in volts (RMS) below which a phase counts as sagging for the given number of half line cycles
  void set_sag(float volts, uint8_t half_cycles) {
    this->sag_voltage_ = volts;
    this->sag_cycles_ = half_cycles;
  }
  // Voltage in volts (RMS equivalent of the peak) above which an overvoltage event is raised
  void set_overvoltage_threshold(float volts) { this->overvoltage_voltage_ = volts; }
  // Time without a voltage zero crossing before a phase counts as lost, in 62.5 microsecond steps
  void set_phase_loss_timeout(uint16_t ticks) { this->phase_loss_ticks_ = ticks; }
#ifdef USE_BINARY_SENSOR
  void set_phase_sequence_error(binary_sensor::BinarySensor *sens) { this->phase_sequence_error_ = sens; }
#endif

  void setup() override;

  void loop() override;

  void update() override;

  void dump_config() override;

 protected:
  ADE7880Store store_{};
  InternalGPIOPin *irq0_pin_{nullptr};
  InternalGPIOPin *irq1_pin_{nullptr};
  InternalGPIOPin *reset_pin_{nullptr};
  float frequency_;
  float current_scale_{100000.0f};
  float neutral_scale_{100000.0f};
  float voltage_scale_{10000.0f};
  float power_scale_{100.0f};
  float energy_scale_{14400.0f};
  uint16_t gain_register_{0};
  uint8_t pga_[3]{};
  uint8_t version_{0};
  bool settings_changed_{false};
  NeutralChannel *channel_n_{nullptr};
  PowerChannel *channel_a_{nullptr};
  PowerChannel *channel_b_{nullptr};
  PowerChannel *channel_c_{nullptr};
  HarmonicsChannel *harmonics_{nullptr};
  TotalChannel *total_{nullptr};
  PhaseSums sums_{};
  uint32_t energy_interval_{0};
  float sag_voltage_{0};
  float overvoltage_voltage_{0};
  uint32_t mask0_{0};
  uint32_t mask1_{0};
  uint16_t phase_loss_ticks_{0xFFFF};
  uint8_t sag_cycles_{4};
  uint8_t lost_phases_{0};  // one bit per phase
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *phase_sequence_error_{nullptr};
#endif

  void calibrate_s10zp_reading_(uint16_t a_register, int16_t calibration);
  void calibrate_s24zpse_reading_(uint16_t a_register, int32_t calibration);

  void init_device_();

  // each of these functions allow the caller to pass in a lambda (or any other callable)
  // which modifies the value read from the register before it is passed to the sensor
  // the callable will be passed a 'float' value and is expected to return a 'float'
  template<typename F> void update_sensor_from_s24zp_register16_(sensor::Sensor *sensor, uint16_t a_register, F &&f);
  template<typename F> void update_sensor_from_s16_register16_(sensor::Sensor *sensor, uint16_t a_register, F &&f);

  void poll_energy_();
  void add_energy_(PowerChannel *channel, const EnergyRegisters &regs);
  void publish_energy_(PowerChannel *channel);
  void update_active_power_(PowerChannel *channel, uint16_t a_register);
  void update_apparent_power_(PowerChannel *channel, uint16_t a_register);
  void update_totals_();
  void update_phase_extras_(PowerChannel *channel, const PhaseRegisters &regs);

  void update_harmonics_();
  void handle_interrupts_();
  void update_alert_levels_(uint16_t phsign);
  void poll_alert_levels_();
  void check_phase_loss_();
  void init_alert_states_();
  void release_sag_(uint8_t phase);
  void release_overvoltage_(uint8_t phase);
  PowerChannel *phase_channel_(uint8_t phase) const;
  float read_phase_voltage_(uint8_t phase);
  uint32_t level_for_volts_(float volts) const;

  void reset_device_();

  uint8_t read_u8_register16_(uint16_t a_register);
  int16_t read_s16_register16_(uint16_t a_register);
  uint16_t read_u16_register16_(uint16_t a_register);
  int32_t read_s24zp_register16_(uint16_t a_register);
  int32_t read_s32_register16_(uint16_t a_register);
  uint32_t read_u32_register16_(uint16_t a_register);

  void write_u8_register16_(uint16_t a_register, uint8_t value);
  void write_s10zp_register16_(uint16_t a_register, int16_t value);
  void write_u16_register16_(uint16_t a_register, uint16_t value);
  void write_s24zpse_register16_(uint16_t a_register, int32_t value);
  void write_s32_register16_(uint16_t a_register, int32_t value);
  void write_u32_register16_(uint16_t a_register, uint32_t value);
};

}  // namespace esphome::ade7880
