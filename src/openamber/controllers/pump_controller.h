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

#include <algorithm>
#include <cmath>

#include "esphome.h"
#include "constants.h"

using namespace esphome;

class PumpController
{
private:
  // The pump run and interval timers use 64-bit millis_64() timestamps, which never wrap.
  // Both can span arbitrarily long periods: a heat run can keep the pump on for weeks without
  // restarting its run cycle, and the interval keeps waiting while there is no pump demand,
  // so nothing checks it until demand returns. A 32-bit elapsed time would wrap after ~49.7
  // days and make an already finished run or interval look unfinished again.
  uint64_t pump_start_time_ms_ = 0;
  uint64_t pump_interval_start_time_ms_ = 0;
  uint32_t pump_interval_ms_ = 0;
  uint32_t start_wait_started_ms_ = 0;
  uint32_t stop_wait_started_ms_ = 0;
  float pump_p0_pid_output_ = 0.0f;

  float CalculateHeatingPidPumpSpeed()
  {
    float min_pwm = id(pump_p0_pid_min_pwm).state;
    float max_pwm = id(pump_p0_pid_max_pwm).state;
    if (min_pwm > max_pwm)
    {
      ESP_LOGW("amber", "Pump P0 PID min PWM (%.0f) is greater than max PWM (%.0f), falling back to 100%% PWM instead.", min_pwm, max_pwm);
      min_pwm = 100.0f;
      max_pwm = 100.0f;
    }

    const float normalized_output = 1.0f - pump_p0_pid_output_;
    const float requested_pwm = min_pwm + ((max_pwm - min_pwm) * normalized_output);
    ESP_LOGD("amber", "P0 climate PID output=%.2f -> %.0f%% PWM", pump_p0_pid_output_, requested_pwm);
    return std::max(min_pwm, std::min(max_pwm, requested_pwm));
  }

  bool IsCoolingDemand()
  {
    return id(cool_demand_active_sensor).state;
  }

  float GetPreferredPumpSpeed() {
    if(id(dhw_active).state)
    {
      return id(pump_speed_dhw_number).state;
    }

    if (IsCoolingDemand())
    {
      return id(pump_speed_cooling_number).state;
    }

    if (id(pump_p0_pid_enabled).state)
    {
      return id(pump_p0_pid_min_pwm).state;
    }

    return id(pump_speed_heating_number).state;
  }

public:
  PumpController() {}

  bool ShouldStartNextPumpCycle()
  {
    return millis_64() - pump_interval_start_time_ms_ >= pump_interval_ms_;
  }

  bool IsPumpSettled()
  {
    return millis_64() - pump_start_time_ms_ >= COMPRESSOR_MIN_TIME_PUMP_ON * 1000ULL;
  }

  void SetPwmDutyCycle(float duty_cycle)
  {
    const uint32_t now = App.get_loop_component_start_time();

    const float control_speed = ((duty_cycle * 10.0f) * -1.0f) + 1000.0f;
    if (id(pump_p0_current_pwm_sensor).get_raw_state() != control_speed)
    {
      ESP_LOGI("amber", "Applying pump speed change to %.0f (Duty cycle: %.0f%%)", control_speed, duty_cycle);
      auto pump_call = id(pump_control_pwm_number).make_call();
      pump_call.set_value(control_speed);
      pump_call.perform();
    }
  }

  void ApplySpeedChangeIfNeeded(bool compressor_settled)
  {
    if (!id(internal_pump_active).state)
    {
      return;
    }

    if (id(pump_p0_pid_enabled).state && id(defrost_running_sensor).state)
    {
      SetPwmDutyCycle(id(pump_p0_pid_defrost_pwm).state);
      return;
    }

    if(id(pump_p0_pid_enabled).state && compressor_settled && !id(dhw_active).state && !IsCoolingDemand())
    {
      SetPwmDutyCycle(CalculateHeatingPidPumpSpeed());
    }
    else
    {
      SetPwmDutyCycle(GetPreferredPumpSpeed());
    }
  }

  void SetPumpP0PidOutput(float output)
  {
    pump_p0_pid_output_ = std::max(0.0f, std::min(1.0f, output));
  }

  void ResetHeatingPidState()
  {
    pump_p0_pid_output_ = 0.0f;
    id(pump_p0_pid_temperature_control).reset_integral_term();
  }

  void Start()
  {
    ESP_LOGI("amber", "Starting pump (interval cycle)");

    pump_start_time_ms_ = millis_64();
    start_wait_started_ms_ = App.get_loop_component_start_time();
    ResetHeatingPidState();
    SetPwmDutyCycle(GetPreferredPumpSpeed());
    ClearStopWaitTimer();
  }

  void Stop()
  {
    ClearStartWaitTimer();
    stop_wait_started_ms_ = App.get_loop_component_start_time();
    ResetHeatingPidState();
    SetPwmDutyCycle(0);

    RestartPumpInterval();
  }

  void ClearStartWaitTimer()
  {
    start_wait_started_ms_ = 0;
  }

  uint32_t GetStartWaitStartedTime()
  {
    return start_wait_started_ms_;
  }

  void ClearStopWaitTimer()
  {
    stop_wait_started_ms_ = 0;
  }

  uint32_t GetStopWaitStartedTime()
  {
    return stop_wait_started_ms_;
  }

  /// @brief The pump stop wait timed out while the flow switch (1212) still reports flow. The pump is already
  /// commanded off and the compressor has stopped, so this is a warning (TO03), not an error: the controller
  /// goes to idle and may start again. The warning clears itself once the flow switch drops out.
  void RaiseSlowFlowSwitchDropOutWarning(const char *controller)
  {
    ESP_LOGW("amber", "%s: flow switch still reports flow %lu s after the pump stop, going idle (TO03 warning).",
             controller, (unsigned long) PUMP_STOP_TIMEOUT_S);
    id(error_pump_stop_timeout).publish_state(true);
  }

  /// @brief Clears the TO03 warning once the flow switch has dropped out. Called every update.
  void UpdateSlowFlowSwitchDropOutWarning()
  {
    if (id(error_pump_stop_timeout).state && id(internal_pump_active).has_state() && !id(internal_pump_active).state)
    {
      ESP_LOGI("amber", "Flow switch dropped out, clearing the TO03 warning.");
      id(error_pump_stop_timeout).publish_state(false);
    }
  }

  /// @brief At a pump start the flow switch is the only flow check (pump start, flow missing). When it has not
  /// dropped out since the last stop (TO03 warning still active), a high reading does not prove flow.
  void LogIfFlowUnverifiedAtStart(const char *controller)
  {
    if (id(error_pump_stop_timeout).state)
    {
      ESP_LOGW("amber", "%s: flow switch did not drop out since the last pump stop, flow at this start is not verified.",
               controller);
    }
  }

  bool IsIntervalCycleFinished()
  {
    uint32_t duration_ms = (uint32_t)id(pump_duration).state * 60000UL;
    return millis_64() - pump_start_time_ms_ >= duration_ms;
  }

  void ResetInterval()
  {
    pump_interval_ms_ = 0;
  }

  void RestartPumpInterval()
  {
    pump_interval_ms_ = (uint32_t)id(pump_interval).state * 60000UL;
    pump_interval_start_time_ms_ = millis_64();
  }

  void RestartPumpRunCycle()
  {
    pump_start_time_ms_ = millis_64();
  }

  /// @brief Takes over a pump that is already running (after a restart of the ESP): starts a new run cycle
  /// without sending a new speed, the next speed update sets the speed for the resumed state.
  void AdoptRunningPump()
  {
    pump_start_time_ms_ = millis_64();
    ClearStartWaitTimer();
    ClearStopWaitTimer();
    ResetHeatingPidState();
  }

  bool IsRunning()
  {
    return id(internal_pump_active).state;
  }
};
