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
#include "base_controller.h"

enum class DHWState
{
  UNKNOWN,
  IDLE,
  WAIT_PUMP_RUNNING,
  PUMP_RUNNING,
  WAIT_COMPRESSOR_RUNNING,
  COMPRESSOR_RUNNING,
  DEFROSTING,
  WAIT_DHW_PUMP_RUNNING,
  DHW_PUMP_SETTLED,
  WAIT_BACKUP_HEATER_RUNNING,
  BACKUP_HEATER_RUNNING,
  WAIT_COMPRESSOR_STOP,
  WAIT_PUMP_STOP,
  WAIT_FOR_STATE_SWITCH,
};

class DHWController : public BaseController<DHWState>
{
private:
  bool rate_window_active_ = false;
  // Start time of the active DHW boost, 0 when no boost runs.
  uint32_t boost_started_ms_ = 0;
  uint32_t last_rate_measured_time_ = 0;
  uint32_t heating_rate_below_min_since_ms_ = 0;
  float last_temperature_rate_ = 0.0f;
  float last_measured_temperature_ = 0.0f;
  // Return temperature (Tui) at the start of the rate window and its rate over the last window. A tank with a
  // loading module is heated from the cold side up: Tw stays flat for a long time while Tui rises all along.
  float last_measured_return_temperature_ = 0.0f;
  float return_temperature_rate_ = NAN;
  uint32_t dhw_pump_settled_time_ = 0;
  uint32_t valve_safety_condition_since_ms_ = 0;
  // 3-way valve check limit for a run that started with Tc above the maximum (start Tc + margin), NAN otherwise.
  float valve_check_start_limit_ = NAN;
  bool valve_check_started_ = false;

  /// @brief A new DHW run: the 3-way valve check takes a new Tc start value.
  void ResetThreeWayValveCheck()
  {
    valve_safety_condition_since_ms_ = 0;
    valve_check_start_limit_ = NAN;
    valve_check_started_ = false;
  }

  /// @brief Highest Tc that space heating may reach. Without a mixing valve on zone 1, Tc is the zone 1 supply and
  /// the heating limit holds it at the zone 1 maximum, also when zone 2 has a mixing valve. With mixing valves on
  /// both zones, Tc heats for the hottest zone and each valve mixes down to its own maximum, so Tc may reach the
  /// higher of the two maximums.
  static float GetHeatingCircuitMaximum()
  {
    const float zone1 = id(max_supply_temperature_zone1).state;
    if (id(mixing_valve_zone1_enabled).state && id(mixing_valve_zone2_enabled).state)
      return std::max(zone1, id(max_supply_temperature_zone2).state);
    return zone1;
  }

  /// @brief Tc limit of the 3-way valve check: the highest Tc of space heating (GetHeatingCircuitMaximum). When Tc
  /// was already above it as the run started (water left from heating at a higher supply temperature, e.g. after a
  /// hot switch), that water only cools down with the valve on DHW, so for that run Tc must rise
  /// THREE_WAY_VALVE_PROTECTION_START_MARGIN_C above its start value.
  float GetThreeWayValveCheckLimit() const
  {
    return std::isnan(valve_check_start_limit_) ? GetHeatingCircuitMaximum() : valve_check_start_limit_;
  }

  const char* StateToString(DHWState state) const override
  {
    switch (state)
    {
      case DHWState::IDLE:
        return "Idle";
      case DHWState::WAIT_PUMP_RUNNING:
        return "Wait pump running";
      case DHWState::PUMP_RUNNING:
        return "Pump running";
      case DHWState::WAIT_COMPRESSOR_RUNNING:
        return "Wait compressor running";
      case DHWState::WAIT_DHW_PUMP_RUNNING:
        return "Wait DHW pump running";
      case DHWState::COMPRESSOR_RUNNING:
        return "Compressor running";
      case DHWState::WAIT_BACKUP_HEATER_RUNNING:
        return "Wait backup heater running";
      case DHWState::BACKUP_HEATER_RUNNING:
        return "Backup heater running";
      case DHWState::WAIT_COMPRESSOR_STOP:
        return "Wait compressor stop";
      case DHWState::WAIT_PUMP_STOP:
        return "Wait pump stop";
      case DHWState::WAIT_FOR_STATE_SWITCH:
        return "Wait for state switch";
      case DHWState::DEFROSTING:
        return "Defrosting";
      case DHWState::DHW_PUMP_SETTLED:
        return "DHW pump settled";
      default:
        return "Unknown";
    }
  }

  void PublishState(const char* state_text) override
  {
    id(state_machine_state_dhw).publish_state(state_text);
  }

  const char* LogTag() const override
  {
    return "DHW";
  }

  float GetPreferredPumpSpeed() {
    return id(pump_speed_dhw_number).state;
  }

  int DetermineCompressorMode()
  {
    float temperature_ta = id(temperature_outside_ta).state;
    float ta_threshold = id(dhw_temperature_threshold_max_compressor_mode).state;
    
    auto &dhw_mode_select = temperature_ta <= ta_threshold ? id(dhw_compressor_mode_max) : id(dhw_compressor_mode);
    int selected_dhw_compressor_mode = CompressorController::MapPowerSelectToMode(dhw_mode_select, CompressorController::PowerScale::HIGH);
    // DHW boost: its own power, never below the power DHW would run at without the boost (e.g. the winter power).
    // A boost is an explicit request for hot water now, so silent mode does not limit it.
    if (id(dhw_boost_switch).state)
    {
      const int boost_mode = CompressorController::MapPowerSelectToMode(id(dhw_boost_compressor_mode), CompressorController::PowerScale::HIGH);
      return std::max(selected_dhw_compressor_mode, boost_mode);
    }
    return CompressorController::ApplySilentModeLimit(selected_dhw_compressor_mode);
  }

  void StopDhwPump()
  {
    ESP_LOGI("amber", "Stopping DHW pump.");
    id(dhw_pump_relay_switch).turn_off();
    dhw_pump_settled_time_ = 0;
    heating_rate_below_min_since_ms_ = 0;
    rate_window_active_ = false;
  }

  bool IsPredictedTemperatureAboveTarget()
  {
    float predicted_temperature = CalculatePredictedTemperature();
    float target_temperature = id(current_dhw_setpoint_sensor).state;
    
    // Disable backup heater if predicted Temperature is above target
    if (predicted_temperature >= target_temperature + 2.0f)
    { 
      return true;
    }
    return false;
  }

  float CalculatePredictedTemperature()
  {
    float current_temperature = id(dhw_temperature_tw_sensor).state;
    float avg_rate_c_per_min = id(dhw_backup_current_avg_rate_sensor).state;
    if (std::isnan(avg_rate_c_per_min))
    {
      return current_temperature;
    }

    const float lookahead_min = (float)BACKUP_HEATER_LOOKAHEAD_S / 60.0f;
    float predicted_increase = avg_rate_c_per_min * lookahead_min;
    float predicted_temperature = current_temperature + predicted_increase;

    ESP_LOGI("amber", "Backup heater prediction using avg_rate=%.2f°C/min (Predicted increase: %.2f°C, Predicted temperature: %.2f°C)",
             avg_rate_c_per_min, predicted_increase, predicted_temperature);
    return predicted_temperature;
  }

  bool ShouldStartDhwPump()
  {
    int pump_start_mode = id(dhw_pump_start_mode_select).active_index().value();
    if(id(dhw_pump_relay_switch).state)
    {
      return false;
    }

    if (pump_start_mode == DHW_START_PUMP_MODE_DIRECT)
    {
      return true;
    }

    if(pump_start_mode == DHW_START_PUMP_MODE_DELTA_T)
    {
      float dhw_temp = id(dhw_temperature_tw_sensor).state;
      float temperature_output = id(outlet_temperature_tuo).state;
      if (temperature_output >= dhw_temp)
      {
        return true;
      }
    }

    return false;
  }

  void CalculateTemperatureIncreaseRate()
  {
    if (!rate_window_active_ || !id(dhw_pump_relay_switch).state)
    {
      // Don't calculate rate when pump is not active or baseline not yet initialized.
      return;
    }

    // Average over DHW_HEATING_RATE_WINDOW_S instead of the difference between two 5s updates:
    // with Tw polled every 15s the per-update rate alternates 0, 0, 3x the real rate, and every
    // high sample reset the backup heater delay timer.
    float current_temperature = id(dhw_temperature_tw_sensor).state;
    uint32_t now = App.get_loop_component_start_time();
    uint32_t elapsed_ms = now - last_rate_measured_time_;
    if (elapsed_ms < DHW_HEATING_RATE_WINDOW_S * 1000UL)
    {
      return;
    }

    float delta_min = (float)elapsed_ms / 60000.0f;
    float rate = (current_temperature - last_measured_temperature_) / delta_min;
    id(dhw_backup_current_avg_rate_sensor).publish_state(rate);
    last_measured_temperature_ = current_temperature;
    float current_return_temperature = id(inlet_temperature_tui).state;
    return_temperature_rate_ = (current_return_temperature - last_measured_return_temperature_) / delta_min;
    last_measured_return_temperature_ = current_return_temperature;
    last_rate_measured_time_ = now;
  }

  bool IsHeatingSlowerThanMinimumAverageRate()
  {  
    uint32_t now = App.get_loop_component_start_time();

    // Don't enable backup heater based when DHW pump is not started yet.
    if(!id(dhw_pump_relay_switch).state)
    {
      heating_rate_below_min_since_ms_ = 0;
      return false;
    }

    // Start calculations after grace period to let the average sensor gather enough data.
    if(now - dhw_pump_settled_time_ < DHW_BACKUP_HEATER_GRACE_PERIOD_S * 1000UL)
    {
      heating_rate_below_min_since_ms_ = 0;
      return false;
    }
  
    float min_avg_rate = id(dhw_backup_min_avg_rate).state;
    if (min_avg_rate <= 0.0f)
    {
      heating_rate_below_min_since_ms_ = 0;
      return false;
    }

    float current_avg_rate = id(dhw_backup_current_avg_rate_sensor).state;
    if (std::isnan(current_avg_rate))
    {
      // No full averaging window yet.
      heating_rate_below_min_since_ms_ = 0;
      return false;
    }

    if (current_avg_rate >= min_avg_rate)
    {
      heating_rate_below_min_since_ms_ = 0;
      return false;
    }

    // A rising return temperature also counts as progress: the tank is taking up heat, Tw just does not show it yet
    // (tank with a loading module, or a sensor above the part that is being heated). NaN compares false.
    if (return_temperature_rate_ >= min_avg_rate)
    {
      heating_rate_below_min_since_ms_ = 0;
      return false;
    }

    if (heating_rate_below_min_since_ms_ == 0)
    {
      heating_rate_below_min_since_ms_ = now;
      ESP_LOGI("amber", "DHW backup delay started: avg_rate=%.3f C/min < min=%.3f C/min", current_avg_rate, min_avg_rate);
    }

    uint32_t required_duration_ms = static_cast<uint32_t>(id(dhw_backup_min_avg_rate_delay_minutes).state * 60000.0f);
    if (now - heating_rate_below_min_since_ms_ >= required_duration_ms)
    {
      ESP_LOGI("amber", "DHW backup enable: avg_rate=%.3f C/min < min=%.3f C/min for %.1f min", current_avg_rate, min_avg_rate, id(dhw_backup_min_avg_rate_delay_minutes).state);
      return true;
    }

    return false;
  }

  bool PerformSafetyChecks()
  {

    if(id(error_active).state && state_ != DHWState::IDLE)
    {
      ESP_LOGI("amber", "Error active, stopping heatpump.");
      return true;
    }

    // Stop if pump flow stays missing for the configured delay while the compressor or the backup heater runs.
    // The backup heater counts too: in emergency mode it runs without the compressor, and an element without
    // flow overheats (the inside unit has no interlock of its own, the original controller enforced it).
    if ((compressor_controller_->IsRunning() || IsBackupHeaterActive()) && !pump_controller_->IsRunning() &&
        state_ != DHWState::IDLE)
    {
      const uint32_t now = App.get_loop_component_start_time();
      const uint32_t flow_switch_delay_ms = static_cast<uint32_t>(id(flow_switch_safety_delay_minutes).state * 60000.0f);

      if (pump_flow_missing_since_ms_ == 0)
      {
        pump_flow_missing_since_ms_ = now;
        ESP_LOGW("amber", "Safety check: Pump flow missing while compressor or backup heater is running, waiting %.0f min before shutdown.", id(flow_switch_safety_delay_minutes).state);
      }

      if ((now - pump_flow_missing_since_ms_) >= flow_switch_delay_ms)
      {
        ESP_LOGE("amber", "Safety check: Pump flow missing for %.0f min while compressor or backup heater is running, stopping to avoid damage.", id(flow_switch_safety_delay_minutes).state);
        id(error_pump_flow_missing).publish_state(true);
        return true;
      }
    }
    else
    {
      pump_flow_missing_since_ms_ = 0;
    }

    // Tuo - Tui above the DHW limit for WATER_DELTA_T_SAFETY_DELAY_S while heating: stop to avoid damage.
    const float tuo = id(outlet_temperature_tuo).state;
    const float tui = id(inlet_temperature_tui).state;
    const float water_delta_t = tuo - tui;
    if (water_delta_t > DHW_MAX_WATER_DELTA_T_C && (compressor_controller_->IsRunning() || IsBackupHeaterActive()) &&
        state_ != DHWState::IDLE)
    {
      const uint32_t now = App.get_loop_component_start_time();
      if (water_delta_t_exceeded_since_ms_ == 0)
      {
        water_delta_t_exceeded_since_ms_ = now;
        ESP_LOGW("amber", "Safety check: DHW delta-T %.2f°C above %.1f°C (Tuo %.2f°C, Tui %.2f°C), waiting %u s before shutdown.",
                 water_delta_t, DHW_MAX_WATER_DELTA_T_C, tuo, tui, (unsigned) WATER_DELTA_T_SAFETY_DELAY_S);
      }

      if ((now - water_delta_t_exceeded_since_ms_) >= WATER_DELTA_T_SAFETY_DELAY_S * 1000UL)
      {
        ESP_LOGE("amber", "Safety check: DHW delta-T %.2f°C above %.1f°C for %u s (Tuo %.2f°C, Tui %.2f°C), stopping to avoid damage.",
                 water_delta_t, DHW_MAX_WATER_DELTA_T_C, (unsigned) WATER_DELTA_T_SAFETY_DELAY_S, tuo, tui);
        id(error_water_delta_t_too_high).publish_state(true);
        return true;
      }
    }
    else
    {
      water_delta_t_exceeded_since_ms_ = 0;
    }

    // 3-way valve check: while DHW heats, the heating circuit must not get the hot DHW water. Tc may not stay above
    // the highest Tc of space heating (GetHeatingCircuitMaximum) for THREE_WAY_VALVE_PROTECTION_HIGH_TEMPERATURE_TIME_S.
    // The limit is an absolute value, like the original controller's maximum zone supply temperature, so heat that
    // reaches Tc by conduction or gravity circulation near the valve does not trip it at a low heating setpoint.
    if ((compressor_controller_->IsRunning() || IsBackupHeaterActive()) && state_ != DHWState::IDLE)
    {
      const uint32_t now = App.get_loop_component_start_time();
      const float tc = id(heat_cool_temperature_tc).state;
      if (!valve_check_started_ && !std::isnan(tc))
      {
        valve_check_started_ = true;
        if (tc > GetHeatingCircuitMaximum())
          valve_check_start_limit_ = tc + THREE_WAY_VALVE_PROTECTION_START_MARGIN_C;
      }

      const float limit = GetThreeWayValveCheckLimit();
      if (!std::isnan(tc) && tc > limit)
      {
        if (valve_safety_condition_since_ms_ == 0)
        {
          valve_safety_condition_since_ms_ = now;
          ESP_LOGW("amber", "Safety check: CV supply temperature Tc %.2f°C above %.2f°C during DHW, waiting %u s before triggering 3-way valve error.",
                   tc, limit, (unsigned) THREE_WAY_VALVE_PROTECTION_HIGH_TEMPERATURE_TIME_S);
        }

        if ((now - valve_safety_condition_since_ms_) >= THREE_WAY_VALVE_PROTECTION_HIGH_TEMPERATURE_TIME_S * 1000UL)
        {
          ESP_LOGE("amber", "Safety check: CV supply temperature Tc %.2f°C above %.2f°C for %u s during DHW, 3-way valve not in DHW position, stopping system.",
                   tc, limit, (unsigned) THREE_WAY_VALVE_PROTECTION_HIGH_TEMPERATURE_TIME_S);
          id(error_three_way_valve_state_timeout).publish_state(true);
          return true;
        }
      }
      else
      {
        valve_safety_condition_since_ms_ = 0;
      }
    }
    else
    {
      valve_safety_condition_since_ms_ = 0;
      if (state_ == DHWState::IDLE)
        ResetThreeWayValveCheck();
    }

    return false;
  }

  bool HasDemand()
  {
    return id(dhw_demand_active_sensor).state;
  }

  /// @brief True when DHW should stop: no demand anymore, or a stop request (maintenance mode) while no oil
  /// return cycle runs. A running oil return cycle is finished first.
  bool ShouldStop()
  {
    // Never stop during a defrost, including the pre-phase (2118 set), or an oil return cycle, whatever the reason
    // (no demand, stop request). The outdoor unit only runs the pre-phase and the defrost while the compressor
    // runs: a stop aborts the defrost and leaves 2118 set until standby, so the ice stays. Safety stops do not
    // pass here.
    if (id(defrost_active_sensor).state || id(oil_return_cycle_active).state)
    {
      ESP_LOGI("amber", "Defrost or oil return cycle active, not stopping the compressor until it has finished.");
      return false;
    }
    return !HasDemand() || requested_to_stop_;
  }

  /// @brief The backup heater is not started when DHW is about to stop (no demand or a stop request).
  bool CanStartBackupHeater()
  {
    return HasDemand() && !requested_to_stop_;
  }
public:
    DHWController(PumpController *pump_controller, CompressorController *compressor_controller)
        : BaseController(pump_controller, compressor_controller, DHWState::WAIT_FOR_STATE_SWITCH, DHWState::UNKNOWN, DHWState::IDLE,
                         DHWState::COMPRESSOR_RUNNING) {
          PublishState(StateToString(state_));
        }

  void StopAndSetIdleState()
  {
    compressor_controller_->Stop();
    pump_controller_->Stop();
    TurnOffBackupHeater();
    StopDhwPump();
    id(dhw_active).publish_state(false);
    // Safety stop: leave heating/cooling at once, also during a defrost. Drop an open defrost request first so it
    // does not write heating back after the standby.
    custom_defrost_->AbortRequest();
    SetWorkingMode(WORKING_MODE_STANDBY);
    SetNextState(DHWState::IDLE);
  }

  /// @brief Hot switch to heating: the DHW pump stops before the valve moves.
  void PrepareHandOver() override
  {
    StopDhwPump();
    id(dhw_active).publish_state(false);
  }

  /// @brief Takes over units that kept running while the ESP restarted, instead of stopping them.
  /// Only called with the 3-way valve in the DHW position and pump P0 running.
  /// hand_over: the compressor comes running from heating (hot switch), its start time is known and kept.
  void ResumeFromRunningUnits(bool hand_over = false)
  {
    const bool compressor_running = compressor_controller_->IsRunning();
    const bool compressor_commanded = compressor_controller_->IsCommanded();
    requested_to_stop_ = false;
    pump_flow_missing_since_ms_ = 0;
    water_delta_t_exceeded_since_ms_ = 0;
    ResetThreeWayValveCheck();
    rate_window_active_ = false;
    heating_rate_below_min_since_ms_ = 0;
    pump_controller_->AdoptRunningPump();
    id(dhw_active).publish_state(true);

    if (compressor_running && compressor_commanded)
    {
      // The run time before the restart is unknown: keep the compressor on for at least the minimum on time.
      if (!hand_over)
      {
        compressor_controller_->RecordStartTime();
      }
      else
      {
        // Hot switch: go straight to the DHW level, as a DHW start from standstill does. The ambient and
        // discharge side limits still apply.
        compressor_controller_->ApplyCompressorMode(DetermineCompressorMode(), true);
      }
      // Pre-phase: keep heating in COMPRESSOR_RUNNING, which switches to DEFROSTING once the actual defrost starts.
      if (id(defrost_running_sensor).state)
      {
        // DEFROSTING continues with the DHW pump settle time and heating rate window when the DHW pump runs.
        SetNextState(DHWState::DEFROSTING);
      }
      else if (id(dhw_pump_relay_switch).state)
      {
        // Restart the settle time and the heating rate window of the DHW pump.
        SetNextState(DHWState::WAIT_DHW_PUMP_RUNNING);
      }
      else
      {
        SetNextState(DHWState::COMPRESSOR_RUNNING);
      }
      return;
    }

    if (compressor_commanded)
    {
      ESP_LOGI("amber", "Resume: compressor was starting, cancelling the start.");
      compressor_controller_->Stop();
    }
    else
    {
      compressor_controller_->RecordStopTime();
    }
    // Compressor starting, stopping or off: finish the stop. With DHW demand the cycle starts again from idle.
    SetNextState(DHWState::WAIT_COMPRESSOR_STOP);
  }

  /// @brief Evaluates the safety checks without running the state machine (used while an OTA update holds it).
  bool HasSafetyStopCondition()
  {
    return PerformSafetyChecks();
  }

  void UpdateStateMachine()
  {
    uint32_t now = App.get_loop_component_start_time();
    if (PerformSafetyChecks())
    {
      StopAndSetIdleState();
      return;
    }

    CalculateTemperatureIncreaseRate();

    switch (state_)
    {
      case DHWState::UNKNOWN:
        break;

      case DHWState::IDLE:
        requested_to_stop_ = false;

        if(!HasDemand())
        {
          break;
        }

        id(dhw_active).publish_state(true);
        ResetThreeWayValveCheck();
        pump_controller_->Start();
        SetNextState(DHWState::WAIT_PUMP_RUNNING);
        break;

      case DHWState::WAIT_PUMP_RUNNING:
      {
        if (pump_controller_->IsRunning())
        {
          pump_controller_->ClearStartWaitTimer();
          SetNextState(DHWState::PUMP_RUNNING);
        }
        else 
        {
          const uint32_t timeout_ms = PUMP_START_TIMEOUT_S * 1000UL;
          if ((now - pump_controller_->GetStartWaitStartedTime()) >= timeout_ms)
          {
            ESP_LOGE("amber", "Pump P0 start timeout reached after %lu seconds, stopping system.", (unsigned long) PUMP_START_TIMEOUT_S);
            id(error_pump_start_timeout).publish_state(true);
            pump_controller_->Stop();
            StopDhwPump();
            SetNextState(DHWState::WAIT_PUMP_STOP);
          }
        }
        break;
      }

      case DHWState::PUMP_RUNNING:
        // No demand anymore or a stop request (maintenance mode): stop the pump before the backup heater or compressor starts.
        if (ShouldStop())
        {
          ESP_LOGI("amber", "No more DHW demand or stop requested before the compressor or backup heater started, stopping pump.");
          pump_controller_->Stop();
          StopDhwPump();
          SetNextState(DHWState::WAIT_PUMP_STOP);
          break;
        }
        SetWorkingMode(WORKING_MODE_HEATING);
        // ShouldStop() above defers a stop while an oil return cycle or defrost runs (for a running compressor).
        // Neither the compressor nor the backup heater has started here, so a stop request stops the pump instead.
        if (requested_to_stop_)
        {
          ESP_LOGI("amber", "DHW stop requested before the compressor or backup heater started, stopping pump.");
          pump_controller_->Stop();
          StopDhwPump();
          SetNextState(DHWState::WAIT_PUMP_STOP);
          break;
        }
        if(id(emergency_mode_enabled).state)
        {
          ESP_LOGW("amber", "Emergency mode enabled, not starting compressor but switching on backup heater");
          TurnOnBackupHeater();
          heating_rate_below_min_since_ms_ = 0;
          SetNextState(DHWState::WAIT_BACKUP_HEATER_RUNNING);
        }
        else
        {
          // Same as heating: wait for the minimum compressor off time, the outdoor unit would not start yet.
          if (!compressor_controller_->HasPassedMinOffTime())
          {
            break;
          }
          // The outdoor unit does not start the compressor while it preheats it (P07, about 30 min).
          if (compressor_controller_->IsWaitingForPreheat())
          {
            break;
          }
          compressor_controller_->ApplyCompressorMode(DetermineCompressorMode());
          compressor_controller_->ArmStartWaitTimer();
          SetNextState(DHWState::WAIT_COMPRESSOR_RUNNING);
        }
        break;

      case DHWState::WAIT_COMPRESSOR_RUNNING:
        if (compressor_controller_->IsRunning())
        {
          compressor_controller_->RecordStartTime();
          SetNextState(DHWState::COMPRESSOR_RUNNING);
        }
        else
        {
          const uint32_t timeout_ms = COMPRESSOR_START_TIMEOUT_S * 1000UL;
          if ((now - compressor_controller_->GetStartWaitStartedTime()) >= timeout_ms)
          {
            if (compressor_controller_->RegisterStartTimeout())
            {
              ESP_LOGE("amber", "DHW compressor start timeout reached after %lu seconds, stopping system.", (unsigned long) COMPRESSOR_START_TIMEOUT_S);
              id(error_compressor_start_timeout).publish_state(true);
            }
            // The DHW cycle ends; while the demand remains it starts again and retries after the minimum off time.
            compressor_controller_->Stop();
            SetNextState(DHWState::WAIT_COMPRESSOR_STOP);
          }
        }
        break;

      case DHWState::COMPRESSOR_RUNNING:
        pump_controller_->ApplySpeedChangeIfNeeded(true);

        if(ShouldStartDhwPump())
        {
          ESP_LOGI("amber", "Starting DHW pump");
          id(dhw_pump_relay_switch).turn_on();
          SetNextState(DHWState::WAIT_DHW_PUMP_RUNNING);
          break;
        }

        // Keep heating during the outdoor unit's pre-phase, react once the actual defrost starts.
        if (id(defrost_running_sensor).state)
        {
          SetNextState(DHWState::DEFROSTING);
          break;
        }

        // Forced defrost requested (custom defrost): keep the compressor running until 2118 rises.
        if (custom_defrost_->IsRequestActive())
        {
          break;
        }

        if (compressor_controller_->HasPassedMinOnTime() || IsControlledStopRequested())
        {
          if(ShouldStop())
          {
            ESP_LOGI("amber", "No more DHW demand or stop requested, stopping compressor.");
            compressor_controller_->Stop();
            SetNextState(DHWState::WAIT_COMPRESSOR_STOP);
            break;
          }
        }
        else 
        {
          ESP_LOGI("amber", "Minimum compressor on time not reached, not checking for potential stop conditions yet.");
        }

        if (id(sg_ready_max_boost_mode_active_sensor).state && CanStartBackupHeater())
        {
          ESP_LOGI("amber", "Enabling backup heater (SG Ready max boost active)");
          TurnOnBackupHeater();
          heating_rate_below_min_since_ms_ = 0;
          SetNextState(DHWState::WAIT_BACKUP_HEATER_RUNNING);
          break;
        }

        // DHW boost with backup heater: the element helps from the start of the run, unless the tank is about to
        // reach the setpoint anyway (also keeps BACKUP_HEATER_RUNNING from switching it back on right after it
        // stopped it for that reason).
        if (id(dhw_boost_switch).state && id(dhw_boost_backup_heater_switch).state && CanStartBackupHeater() &&
            !IsPredictedTemperatureAboveTarget())
        {
          ESP_LOGI("amber", "Enabling backup heater (DHW boost)");
          TurnOnBackupHeater();
          heating_rate_below_min_since_ms_ = 0;
          SetNextState(DHWState::WAIT_BACKUP_HEATER_RUNNING);
          break;
        }

        if(IsHeatingSlowerThanMinimumAverageRate() && CanStartBackupHeater())
        {
          ESP_LOGI("amber", "Enabling backup heater");
          TurnOnBackupHeater();
          heating_rate_below_min_since_ms_ = 0;
          SetNextState(DHWState::WAIT_BACKUP_HEATER_RUNNING);
          break;
        }

        compressor_controller_->ApplyCompressorMode(DetermineCompressorMode());
        break;
        
      case DHWState::DEFROSTING:
        if (!id(defrost_active_sensor).state)
        {
          pump_controller_->ResetHeatingPidState();
          // DHW pump on without a heating rate window (defrost taken over after a restart of the ESP): start the
          // settle time and rate window first, otherwise slow heating never enables the backup heater this cycle.
          const bool needs_rate_window = id(dhw_pump_relay_switch).state && !rate_window_active_;
          LeaveStateAndSetNextStateAfterWaitTime(needs_rate_window ? DHWState::WAIT_DHW_PUMP_RUNNING : DHWState::COMPRESSOR_RUNNING,
                                                 COMPRESSOR_SETTLE_TIME_AFTER_DEFROST_S * 1000UL);
        }
        else 
        {
          pump_controller_->ApplySpeedChangeIfNeeded(false);
        }
        break;

      case DHWState::WAIT_DHW_PUMP_RUNNING:
        if(id(dhw_pump_relay_switch).state)
        {
          dhw_pump_settled_time_ = now;
          // Let the temperature settle after starting the pump.
          LeaveStateAndSetNextStateAfterWaitTime(DHWState::DHW_PUMP_SETTLED, DHW_PUMP_TEMPERATURE_SETTLE_TIME_S * 1000UL);
        }
        break;

      case DHWState::DHW_PUMP_SETTLED:
        last_measured_temperature_ = id(dhw_temperature_tw_sensor).state;
        last_measured_return_temperature_ = id(inlet_temperature_tui).state;
        return_temperature_rate_ = NAN;
        last_rate_measured_time_ = now;
        dhw_pump_settled_time_ = now;
        rate_window_active_ = true;
        // Start a fresh averaging window; do not reuse the rate of a previous DHW cycle.
        id(dhw_backup_current_avg_rate_sensor).publish_state(NAN);
        heating_rate_below_min_since_ms_ = 0;
        // A cycle on the backup heater alone (emergency mode) has no compressor request. Decided on the request, not
        // on the switch: when emergency mode was switched off meanwhile, BACKUP_HEATER_RUNNING ends that cycle.
        SetNextState(compressor_controller_->IsCommanded() ? DHWState::COMPRESSOR_RUNNING : DHWState::BACKUP_HEATER_RUNNING);
        break;

      case DHWState::WAIT_COMPRESSOR_STOP:
        if (!compressor_controller_->IsRunning())
        {
          pump_controller_->Stop();
          StopDhwPump();
          SetNextState(DHWState::WAIT_PUMP_STOP);
        }
        break;

      case DHWState::WAIT_PUMP_STOP:
        if (!pump_controller_->IsRunning())
        {
          // No wait for 2118 here: the compressor has stopped, and the outdoor unit only runs its defrost (and
          // pre-phase) while the compressor runs. 2118 then stays set until standby, which clears it.
          pump_controller_->ClearStopWaitTimer();
          SetWorkingMode(WORKING_MODE_STANDBY);
          id(dhw_active).publish_state(false);
          SetNextState(DHWState::IDLE);
        }
        else 
        {
          const uint32_t timeout_ms = PUMP_STOP_TIMEOUT_S * 1000UL;
          if ((now - pump_controller_->GetStopWaitStartedTime()) >= timeout_ms)
          {
            ESP_LOGE("amber", "DHW pump stop timeout reached after %lu seconds, forcing idle state.", (unsigned long) PUMP_STOP_TIMEOUT_S);
            id(error_pump_stop_timeout).publish_state(true);
            pump_controller_->Stop();
            StopDhwPump();
            SetWorkingMode(WORKING_MODE_STANDBY);
            id(dhw_active).publish_state(false);
            SetNextState(DHWState::IDLE);
          }
        }
        break;

      case DHWState::WAIT_BACKUP_HEATER_RUNNING:
        if (IsBackupHeaterActive())
        {
          SetNextState(DHWState::BACKUP_HEATER_RUNNING);
        }
        break;

      case DHWState::BACKUP_HEATER_RUNNING:
        // Emergency mode was switched off during a cycle on the backup heater alone (no compressor request).
        // The compressor is only started from PUMP_RUNNING, so end the backup heater cycle and go back there.
        if (!id(emergency_mode_enabled).state && !compressor_controller_->IsCommanded())
        {
          ESP_LOGI("amber", "Emergency mode disabled, stopping backup heater and returning to the pump cycle.");
          TurnOffBackupHeater();
          heating_rate_below_min_since_ms_ = 0;
          LeaveStateAndSetNextStateAfterWaitTime(DHWState::PUMP_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
          break;
        }

        if(id(emergency_mode_enabled).state)
        {
          if(ShouldStartDhwPump())
          {
            ESP_LOGI("amber", "Starting DHW pump");
            id(dhw_pump_relay_switch).turn_on();
            SetNextState(DHWState::WAIT_DHW_PUMP_RUNNING);
            break;
          }
        }
        else 
        {
          if (IsPredictedTemperatureAboveTarget())
          {
            ESP_LOGI("amber", "Disabling backup heater because predicted temperature is above target");
            TurnOffBackupHeater();
            LeaveStateAndSetNextStateAfterWaitTime(DHWState::COMPRESSOR_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
            return;
          }
        }
        
        if(ShouldStop())
        {
          ESP_LOGI("amber", "No more DHW demand or stop requested, stopping compressor and backup heater.");
          TurnOffBackupHeater();
          if(id(emergency_mode_enabled).state)
          {
            pump_controller_->Stop();
            StopDhwPump();
            SetNextState(DHWState::WAIT_PUMP_STOP);
          }
          else if (!compressor_controller_->HasPassedMinOnTime())
          {
            // Backup heater is off; COMPRESSOR_RUNNING stops the compressor once the minimum on time has passed.
            ESP_LOGI("amber", "Minimum compressor on time not reached, keeping compressor running until it has passed.");
            LeaveStateAndSetNextStateAfterWaitTime(DHWState::COMPRESSOR_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
          }
          else
          {
            compressor_controller_->Stop();
            SetNextState(DHWState::WAIT_COMPRESSOR_STOP);
          }
          break;
        }

        if(!id(emergency_mode_enabled).state)
        {
          compressor_controller_->ApplyCompressorMode(DetermineCompressorMode());
        }
        break;

      case DHWState::WAIT_FOR_STATE_SWITCH:
      {
        ProcessDeferredStateChange();
        break;
      }
    }
  }

  /// @brief Ends a DHW boost once the tank has reached the boost setpoint, when DHW is switched off, or after
  /// DHW_BOOST_MAX_DURATION_S.
  void CheckBoost()
  {
    if (!id(dhw_boost_switch).state)
    {
      boost_started_ms_ = 0;
      return;
    }

    const uint32_t now = App.get_loop_component_start_time();
    if (boost_started_ms_ == 0)
    {
      boost_started_ms_ = now;
      ESP_LOGI("amber", "DHW boost started, setpoint %.1f°C, tank %.1f°C.", id(current_dhw_setpoint_sensor).state,
               id(dhw_temperature_tw_sensor).state);
    }

    if (!id(dhw_enabled_switch).state)
    {
      ESP_LOGI("amber", "DHW disabled, ending DHW boost.");
    }
    else if (id(dhw_temperature_tw_sensor).state >= id(current_dhw_setpoint_sensor).state)
    {
      ESP_LOGI("amber", "DHW boost completed, tank %.1f°C reached setpoint %.1f°C.", id(dhw_temperature_tw_sensor).state,
               id(current_dhw_setpoint_sensor).state);
    }
    else if (now - boost_started_ms_ >= DHW_BOOST_MAX_DURATION_S * 1000UL)
    {
      ESP_LOGW("amber", "DHW boost ended after %lu min without reaching setpoint %.1f°C (tank %.1f°C).",
               (unsigned long) (DHW_BOOST_MAX_DURATION_S / 60), id(current_dhw_setpoint_sensor).state,
               id(dhw_temperature_tw_sensor).state);
    }
    else
    {
      return;
    }

    boost_started_ms_ = 0;
    id(dhw_boost_switch).turn_off();
  }

  /// @brief Time left before DHW_BOOST_MAX_DURATION_S ends the active DHW boost, 0 without a boost.
  uint32_t GetBoostRemainingSeconds() const
  {
    if (!id(dhw_boost_switch).state)
    {
      return 0;
    }
    const uint32_t elapsed_s = boost_started_ms_ == 0 ? 0 : (App.get_loop_component_start_time() - boost_started_ms_) / 1000UL;
    return elapsed_s >= DHW_BOOST_MAX_DURATION_S ? 0 : DHW_BOOST_MAX_DURATION_S - elapsed_s;
  }

  void CheckLegionellaCycle()
  {
    if(!id(legio_enabled_switch).state || !id(dhw_enabled_switch).state)
    {
      if(id(dhw_legionella_run_active_sensor).state)
      {
        ESP_LOGI("amber", "Legionella cycle disabled or DHW disabled, stopping active legionella cycle.");
        id(dhw_legionella_run_active_sensor).publish_state(false);
      }
      return;
    }

    if(!id(my_time).now().is_valid())
    {
      ESP_LOGW("amber", "Time is not synchronized, skipping legionella cycle check.");
      return;
    }

    auto now = id(my_time).now();
    auto legionella_time = id(next_legionella_run).state_as_esptime();
    if (!now.is_valid()) {
      ESP_LOGW("amber", "WARNING: Time is not synchronized, skipping legionella cycle check.");
      return;
    }
  
    if(!id(dhw_legionella_run_active_sensor).state && now >= legionella_time && id(dhw_schedule_active_sensor).state)
    {
      ESP_LOGI("amber", "Starting legionella cycle.");
      id(dhw_legionella_run_active_sensor).publish_state(true);
      auto next_run = id(my_time).now();
      for(int i=1; i<=id(legio_repeat_days_number).state; i++)
      {
        next_run.increment_day();
      }
      auto legio_start_call = id(next_legionella_run).make_call();
      legio_start_call.set_datetime(next_run);
      legio_start_call.perform();
      ESP_LOGI("amber", "Next legionella cycle scheduled at %04d-%02d-%02d %02d:%02d", 
               next_run.year, next_run.month, 
               next_run.day_of_month, next_run.hour, 
               next_run.minute);
    }
    else if(id(dhw_legionella_run_active_sensor).state && id(dhw_temperature_tw_sensor).state >= id(legio_target_temperature_number).state)
    {
      ESP_LOGI("amber", "Legionella cycle completed, target temperature %.2f°C reached, current temperature: %.2f°C, current setpoint: %.2f°C.", id(legio_target_temperature_number).state, id(dhw_temperature_tw_sensor).state, id(current_dhw_setpoint_sensor).state);
      id(dhw_legionella_run_active_sensor).publish_state(false);
    }
  }
};
