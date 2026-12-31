/*
 * Open Amber - Itho Daalderop Amber heat pump controller for ESPHome
 *
 * Copyright (C) 2025 Jordi Epema
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include "esphome/core/component.h"


// Forward declarations
class DHWController;
class HeatCoolController;
class PumpController;
class CompressorController;
class DeaerationRoutine;
class FlowCalibrationRoutine;
class CustomDefrostController;
class MixingValveActuator;
enum ThreeWayValvePosition
{
  HEATING_COOLING,
  DHW,
};
enum State {
  UNKNOWN,
  WAIT_MODBUS_CONNECTION,
  WAIT_INITIALIZATION,
  INITIALIZING,
  DHW_HEAT,
  HEAT_COOL,
  MAINTENANCE,
  STANDBY,
  WAIT_FOR_STATE_SWITCH,
  WAIT_THREE_WAY_VALVE,
  RESUME_CHECK,
};
namespace esphome {
namespace openamber {

/**
 * ESPHome Component wrapper for Open Amber heat pump controller.
 */
class OpenAmberComponent : public PollingComponent {
private:
  DHWController* dhw_controller_;
  HeatCoolController* heat_cool_controller_;
  PumpController *pump_controller_;
  CompressorController *compressor_controller_;
  DeaerationRoutine *deaeration_routine_;
  FlowCalibrationRoutine *flow_calibration_routine_;
  CustomDefrostController *custom_defrost_controller_;
  MixingValveActuator *mixing_valve_zone1_;
  MixingValveActuator *mixing_valve_zone2_;
  State deferred_machine_state_;
  uint32_t defer_state_change_started_ms_ = 0;
  uint32_t defer_state_change_duration_ms_ = 0;
  uint32_t modbus_disconnected_since_ms_ = 0;
  bool modbus_disconnected_error_occurred_ = false;
  State state_ = State::WAIT_MODBUS_CONNECTION;
  ThreeWayValvePosition valve_target_position_ = ThreeWayValvePosition::HEATING_COOLING;
  State valve_target_state_ = State::UNKNOWN;
  uint32_t valve_switch_started_ms_ = 0;
  // Start of a hot switch valve move, 0 when no relay feedback check is pending.
  uint32_t hot_switch_valve_started_ms_ = 0;
  // True while the 3-way valve is held on DHW for a defrost on water from the DHW tank.
  bool defrost_on_dhw_tank_ = false;
  // Maximum DHW duration: start of the current DHW run (dhw_active) and of the heating priority after an
  // interrupted run. A flag marks the run, not a start time of now | 1: that lies 1 ms after now when now is even,
  // so the elapsed time in the same update wraps around and the maximum counts as reached at once.
  bool dhw_run_active_ = false;
  uint32_t dhw_run_started_ms_ = 0;
  uint32_t dhw_heating_priority_started_ms_ = 0;
  // Live update: hold the state machine while an OTA update is being written.
  bool ota_in_progress_ = false;
  uint32_t ota_last_activity_ms_ = 0;
  // Failed or aborted OTA updates since boot; the display compares it to see whether an update attempt failed.
  uint32_t ota_failure_count_ = 0;
  uint32_t resume_check_started_ms_ = 0;
  uint32_t standby_started_ms_ = 0;
  void StopFlowCalibrationForOta();
  // Set when maintenance mode ends: the heat pump re-initializes before it returns to standby.
  bool leaving_maintenance_ = false;
  void EnterStandby();
  void SetThreeWayValve(ThreeWayValvePosition position);
  ThreeWayValvePosition GetThreeWayValvePosition();
  ThreeWayValvePosition GetDesiredThreeWayValvePosition();
  void UpdateDhwMaxDuration();
  uint32_t GetDhwRunRemainingMs() const;
  bool IsDhwRunAlmostDone() const;
  void SwitchThreeWayValveAndWait(ThreeWayValvePosition position, State next_state);
  bool IsThreeWayValveFeedbackConfirmed(ThreeWayValvePosition position);

  void SetNextState(State state);
  void LeaveStateAndSetNextStateAfterWaitTime(State new_state, uint32_t defer_ms);
  const char* StateToString(State state);
  void WriteHeatingFrequencyTable();
  void WriteCoolingFrequencyTable();
  void CheckModbusConnectionTimeout();
  void StopControllers();
  void WriteEEPROMConfiguration();
  bool HasSafetyStopCondition();
  bool AreResumeReadbacksAvailable();
  bool CanResumeRunningUnits();
  void ResumeRunningUnits();
public:
  OpenAmberComponent();
  ~OpenAmberComponent();
  
  void setup() override;
  void loop() override;
  void update() override;
  
  void write_heat_pid_value(float value);
  void write_cool_pid_value(float value);
  void write_pump_p0_pid_value(float value);
  void write_mixing_valve_zone1_pid_value(float value);
  void write_mixing_valve_zone2_pid_value(float value);
  float get_mixing_valve_zone1_position() const;
  float get_mixing_valve_zone2_position() const;
  void reset_pump_interval();
  void request_custom_defrost();
  bool is_maintenance_state() const;
  void start_deaeration_routine(bool extended);
  void stop_deaeration_routine();
  bool is_deaeration_running() const;
  bool is_deaeration_extended() const;
  int get_deaeration_state() const;
  bool is_deaeration_dhw_circuit() const;
  int get_deaeration_current_cycle() const;
  int get_deaeration_cycle_count() const;
  int get_deaeration_progress_percent() const;
  uint32_t get_deaeration_remaining_seconds() const;
  std::string get_deaeration_phase_text() const;
  uint32_t get_deaeration_duration_seconds(bool extended) const;
  void start_flow_calibration_routine();
  void stop_flow_calibration_routine();
  bool is_flow_calibration_running() const;
  uint32_t get_flow_calibration_remaining_seconds() const;
  int get_flow_calibration_progress_percent() const;
  std::string get_flow_calibration_phase_text(const char *(*tr)(const char *) = nullptr) const;
  uint32_t get_flow_calibration_duration_seconds() const;

  // Live update support
  void on_ota_started();
  void on_ota_progress();
  void on_ota_finished(bool success);
  bool is_ota_in_progress() const { return ota_in_progress_; }
  uint32_t get_ota_failure_count() const { return ota_failure_count_; }
  bool is_standby() const { return state_ == State::STANDBY; }
  /// True from the end of maintenance mode until the heat pump is back in standby (re-initialization, about 1.5 min).
  bool is_leaving_maintenance() const;
#ifdef USE_HOST
  // Simulator only: drop all controller state as if the ESP restarted, while the units keep their state.
  void simulate_restart();
#endif
};

}  // namespace openamber
}  // namespace esphome
