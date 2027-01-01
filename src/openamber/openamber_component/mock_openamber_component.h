/*
 * Open Amber - Itho Daalderop Amber heat pump controller for ESPHome
 * Mock OpenAmberComponent for host SDL simulation.
 */

#pragma once

#ifdef USE_OPENAMBER_MOCK_COMPONENT

#include "esphome/core/component.h"
#include <string>

namespace esphome {
namespace openamber {

class OpenAmberComponent : public PollingComponent {
 public:
  OpenAmberComponent() = default;

  void setup() override {}
  void loop() override {}
  void update() override {}

  void write_heat_pid_value(float value) {}
  void write_cool_pid_value(float value) {}
  void write_pump_p0_pid_value(float value) {}
  void write_mixing_valve_zone1_pid_value(float value) {}
  void write_mixing_valve_zone2_pid_value(float value) {}
  float get_mixing_valve_zone1_position() const { return 0.0f; }
  float get_mixing_valve_zone2_position() const { return 0.0f; }
  uint32_t get_dhw_boost_remaining_s() const { return 0; }
  void reset_pump_interval() {}
  void request_custom_defrost() {}

  bool is_maintenance_state() const { return false; }
  bool is_standby() const { return false; }
  bool is_leaving_maintenance() const { return false; }
  uint32_t get_ota_failure_count() const { return 0; }
  void start_deaeration_routine(bool extended) {}
  void stop_deaeration_routine() {}
  bool is_deaeration_running() const { return false; }
  bool is_deaeration_extended() const { return false; }
  int get_deaeration_state() const { return 0; }
  bool is_deaeration_dhw_circuit() const { return false; }
  int get_deaeration_current_cycle() const { return 0; }
  int get_deaeration_cycle_count() const { return 0; }
  int get_deaeration_progress_percent() const { return 0; }
  uint32_t get_deaeration_remaining_seconds() const { return 0; }
  std::string get_deaeration_phase_text() const { return "Idle"; }
  uint32_t get_deaeration_duration_seconds(bool extended) const { return 0; }
  void start_flow_calibration_routine() {}
  void stop_flow_calibration_routine() {}
  bool is_flow_calibration_running() const { return false; }
  uint32_t get_flow_calibration_remaining_seconds() const { return 0; }
  int get_flow_calibration_progress_percent() const { return 0; }
  std::string get_flow_calibration_phase_text(const char *(*tr)(const char *) = nullptr) const { return "Idle"; }
  uint32_t get_flow_calibration_duration_seconds() const { return 0; }
};

}  // namespace openamber
}  // namespace esphome

#endif

