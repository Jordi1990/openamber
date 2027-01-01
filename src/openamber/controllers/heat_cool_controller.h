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

#include "base_controller.h"
#include "mixing_valve_actuator.h"

enum class HeatCoolState
{
  UNKNOWN,
  IDLE,
  WAIT_PUMP_RUNNING,
  PUMP_RUNNING,
  WAIT_COMPRESSOR_RUNNING,
  COMPRESSOR_SOFTSTART,
  COMPRESSOR_RUNNING,
  WAIT_BACKUP_HEATER_RUNNING,
  BACKUP_HEATER_RUNNING,
  WAIT_COMPRESSOR_STOP,
  WAIT_PUMP_STOP,
  DEFROSTING,
  WAIT_FOR_STATE_SWITCH,
};

class HeatCoolController : public BaseController<HeatCoolState>
{
private:
  uint32_t backup_degmin_last_ms_ = 0;
  float accumulated_backup_degmin_ = 0.0;
  float temperature_rate_c_per_min_ = 0.0;
  float last_temperature_for_rate_ = 0.0;
  float compressor_heat_pid_ = 0.0f;
  float compressor_cool_pid_ = 0.0f;
  float start_current_temperature_ = 0.0f;
  // Control temperature at the start of the last defrost, and whether the backup heater runs as the boost after it.
  float defrost_start_temperature_ = NAN;
  bool defrost_boost_active_ = false;
  // Start of a hand-over from DHW (hot switch): hot DHW water is flushed out of the unit first.
  uint32_t hand_over_started_ms_ = 0;
  // Defrost on water from the DHW tank: true while the 3-way valve should be on the tank. The main component moves
  // the valve and the DHW pump relay (IsDefrostFromDhwTankActive).
  bool defrost_from_dhw_tank_active_ = false;
  // Start of such a defrost and Tui at that moment, for the check that the tank gives heat. 0 once checked.
  uint32_t defrost_from_dhw_tank_started_ms_ = 0;
  float defrost_from_dhw_tank_start_tui_ = 0.0f;
  // The tank gave no heat during a defrost: not used again until a DHW run has heated it (OnDhwTankHeated).
  bool dhw_tank_cold_for_defrost_ = false;
  // When the tank was dropped (end of the defrost or a cold tank), 0 when no valve return is pending. The zone
  // pumps wait DEFROST_DHW_TANK_VALVE_RETURN_TIME_S from it.
  uint32_t tank_valve_return_started_ms_ = 0;
  MixingValveActuator* mixing_valve_zone1_ = nullptr;
  MixingValveActuator* mixing_valve_zone2_ = nullptr;
  // True between StartSecondaryPumpsIfNeeded() and StopSecondaryPumpsIfNeeded(): P1 runs and P2 follows the zone 2
  // heat demand, which can change while the controller stays in the same state.
  bool secondary_pumps_running_ = false;
  // Since when a zone supply is above its maximum while heating (0: not above), for error TO11.
  uint32_t max_supply_exceeded_since_ms_ = 0;
  // Since when the supply is too close to the room dew point while cooling (0: not).
  uint32_t dew_point_undershoot_since_ms_ = 0;

  /// @brief Supply temperature of a zone: the mixed supply (Tv1/Tv2) with a mixing valve, otherwise Tc for zone 1.
  /// Zone 2 only has its own supply with a mixing valve (zone 2 heat demand needs one): NAN without.
  float GetZoneSupplyTemperature(int zone)
  {
    if (zone == 1)
      return id(mixing_valve_zone1_enabled).state ? id(heat_cool_temperature_tv1).state : id(heat_cool_temperature_tc).state;
    return id(mixing_valve_zone2_enabled).state ? id(heat_cool_temperature_tv2).state : NAN;
  }

  /// @brief Maximum supply temperature per zone (hard protection, e.g. of floor heating): true while heating with
  /// the zone supply above the zone maximum. Not while cooling; during DHW the DHW controller checks Tc (TO04).
  bool IsZoneAboveMaxSupply(int zone)
  {
    if (IsWorkingMode(WORKING_MODE_COOLING))
      return false;
    const float supply = GetZoneSupplyTemperature(zone);
    const float maximum = zone == 1 ? id(max_supply_temperature_zone1).state : id(max_supply_temperature_zone2).state;
    return !std::isnan(supply) && supply > maximum;
  }

  void ApplyMixingValvePositions()
  {
    bool mixing_z1_enabled = id(mixing_valve_zone1_enabled).state;
    bool mixing_z2_enabled = id(mixing_valve_zone2_enabled).state;
    if (!mixing_z1_enabled && !mixing_z2_enabled) return;

    bool z1_demand = id(heat_demand_active_sensor_zone_1).state;
    bool z2_demand = id(heat_demand_active_sensor_zone_2).state;
    bool frost_protection_active = id(frost_protection_stage1_active).state || id(frost_protection_stage2_active).state;

    float target_z1 = (id(heat_mode_select).current_option() == "Stooklijn")
                        ? id(heat_curve_calculated_setpoint).state
                        : id(manual_setpoint).state;
    float target_z2 = id(heat_curve_z2_calculated_setpoint).state;

    // Zone 1
    if (mixing_z1_enabled)
    {
      if (!z1_demand)
      {
        if (frost_protection_active)
        {
          mixing_valve_zone1_->OpenValve();
        }
        else
        {
          mixing_valve_zone1_->CloseValve();
        }
        id(pid_mixing_valve_zone1).reset_integral_term();
      }
      else if (z2_demand && target_z1 < (target_z2 - 0.1f))
      {
        mixing_valve_zone1_->ApplyValvePosition();
      }
      else
      {
        mixing_valve_zone1_->OpenValve();
        id(pid_mixing_valve_zone1).reset_integral_term();
      }
    }

    // Zone 2
    if (mixing_z2_enabled)
    {
      if (!z2_demand)
      {
        if (frost_protection_active)
        {
          mixing_valve_zone2_->OpenValve();
        }
        else
        {
          mixing_valve_zone2_->CloseValve();
        }
        id(pid_mixing_valve_zone2).reset_integral_term();
      }
      else if (z1_demand && target_z2 < (target_z1 - 0.1f))
      {
        mixing_valve_zone2_->ApplyValvePosition();
      }
      else
      {
        mixing_valve_zone2_->OpenValve();
        id(pid_mixing_valve_zone2).reset_integral_term();
      }
    }
  }

  void ResetMixingValvesIntegralTerm()
  {
    if (id(mixing_valve_zone1_enabled).state)
    {
      id(pid_mixing_valve_zone1).reset_integral_term();
    }
    if (id(mixing_valve_zone2_enabled).state)
    {
      id(pid_mixing_valve_zone2).reset_integral_term();
    }
  }

  void OpenMixingValves()
  {
    ResetMixingValvesIntegralTerm();
    if (id(mixing_valve_zone1_enabled).state)
    {
      mixing_valve_zone1_->OpenValve();
    }
    if (id(mixing_valve_zone2_enabled).state)
    {
      mixing_valve_zone2_->OpenValve();
    }
  }

  void CloseMixingValves()
  {
    ResetMixingValvesIntegralTerm();
    if (id(mixing_valve_zone1_enabled).state)
    {
      mixing_valve_zone1_->CloseValve();
    }
    if (id(mixing_valve_zone2_enabled).state)
    {
      mixing_valve_zone2_->CloseValve();
    }
  }

  const char* StateToString(HeatCoolState state) const override
  {
    switch (state)
    {
      case HeatCoolState::IDLE:
        return "Idle";
      case HeatCoolState::WAIT_PUMP_RUNNING:
        return "Wait pump running";
      case HeatCoolState::PUMP_RUNNING:
        return "Pump running";
      case HeatCoolState::WAIT_COMPRESSOR_RUNNING:
        return "Wait compressor running";
      case HeatCoolState::COMPRESSOR_RUNNING:
        return "Compressor running";
      case HeatCoolState::WAIT_BACKUP_HEATER_RUNNING:
        return "Wait backup heater running";
      case HeatCoolState::BACKUP_HEATER_RUNNING:
        return "Backup heater running";
      case HeatCoolState::DEFROSTING:
        return "Defrosting";
      case HeatCoolState::COMPRESSOR_SOFTSTART:
        return "Compressor softstart";
      case HeatCoolState::WAIT_COMPRESSOR_STOP:
        return "Wait compressor stop";
      case HeatCoolState::WAIT_PUMP_STOP:
        return "Wait pump stop";
      case HeatCoolState::WAIT_FOR_STATE_SWITCH:
        return "Wait for state switch";
      default:
        return "Unknown";
    }
  }

  void PublishState(const char* state_text) override
  {
    id(state_machine_state_heat_cool).publish_state(state_text);
  }

  const char* LogTag() const override
  {
    return "HEAT_COOL";
  }

  bool IsCoolingDemand()
  {
    return id(cool_demand_active_sensor).state;
  }

  auto& GetActiveCompressorMode()
  {
    return IsCoolingDemand() ? id(cool_compressor_mode) : id(heat_compressor_mode);
  }

  float GetControlTemperature()
  {
    // When mixing valve are enabled, always use Tc
    bool mixing_valves_enabled = id(mixing_valve_zone1_enabled).state || id(mixing_valve_zone2_enabled).state;
    if (mixing_valves_enabled)
    {
      return id(heat_cool_temperature_tc).state;
    }

    auto selected_source = id(heat_cool_control_temperature_source_select).active_index();
    int source_index = (selected_source.has_value() && selected_source.value() == 1) ? 1 : 0;
    if (source_index == 1)
    {
      return id(heat_cool_temperature_tv1).state;
    }

    return id(heat_cool_temperature_tc).state;
  }

  int GetMaxAllowedCompressorMode()
  {
    // Cooling uses the lower part of the range: the highest compressor modes should not be needed for cooling.
    auto scale = IsCoolingDemand() ? CompressorController::PowerScale::LOW : CompressorController::PowerScale::HIGH;
    int max_allowed = CompressorController::MapPowerSelectToMode(GetActiveCompressorMode(), scale);
    return CompressorController::ApplySilentModeLimit(max_allowed);
  }

  int MapPIDToCompressorMode()
  {
    float pid = GetPIDValue();
    float raw = fabsf(pid);
    if (raw > 1.0f)
      raw = 1.0f;

    int amount_of_modes = GetMaxAllowedCompressorMode();
    int desired_mode = (int)roundf(raw * (amount_of_modes - 1)) + 1;
    return std::max(1, std::min(desired_mode, (int)amount_of_modes));
  }

  int DetermineSoftStartMode()
  {
    int start_compressor_frequency_mode;

    if (IsCoolingDemand())
    {
      // Cooling: always start at the lowest compressor mode
      start_compressor_frequency_mode = 1;
    }
    else
    {
      // Heating: start higher when further from target
      float current_temperature = GetControlTemperature();
      float target = id(pid_heat_temperature_control).target_temperature;
      float delta = fabs(current_temperature - target);
      if (delta < 5.0f)
        start_compressor_frequency_mode = 1;
      else if (delta < 7.0f)
        start_compressor_frequency_mode = 3;
      else if (delta < 10.0f)
        start_compressor_frequency_mode = 4;
      else
        start_compressor_frequency_mode = 5;
    }

    // Cap by the user-selected compressor mode
    int max_allowed = GetMaxAllowedCompressorMode();
    return std::min(start_compressor_frequency_mode, max_allowed);
  }

  bool IsAccumulatedDegreeMinutesReached()
  {
      if (accumulated_backup_degmin_ >= id(backup_heater_degmin_threshold).state)
      {
        ESP_LOGI("amber", "Enabling backup heater (degree/min limit reached: %.2f)", accumulated_backup_degmin_);
        return true;
      }
      return false; 
  }

  // Above "Backup element blokkeren boven buitentemperatuur" (1 h average Ta) the degree/minutes do not switch the
  // backup heater on during space heating. Without a valid average the heater is not blocked.
  bool IsBackupHeaterBlockedByOutsideTemperature()
  {
    const float outside_temperature = id(temperature_outside_ta_avg_1h).state;
    return !std::isnan(outside_temperature) &&
           outside_temperature > id(backup_heater_outside_block_temperature).state;
  }

  void CalculateAccumulatedDegreeMinutes()
  {
    uint32_t now = App.get_loop_component_start_time();
    float control_temperature = GetControlTemperature();
    float target = id(pid_heat_temperature_control).target_temperature;
    const float diff = std::max(0.0f, target - control_temperature);
    uint32_t dt_ms = now - backup_degmin_last_ms_;
    backup_degmin_last_ms_ = now;
    const float dt_min = (float)dt_ms / 60000.0f;

    int max_compressor_mode = GetMaxAllowedCompressorMode();
    bool is_at_max_mode = id(compressor_control_select).active_index().value() >= max_compressor_mode;

    // Reset accumulated degmin if there is no difference or we are not at max compressor mode
    if (diff <= 0.0f || !is_at_max_mode)
    {
      accumulated_backup_degmin_ = 0.0f;
      if(id(backup_heater_degmin_current_sensor).state != 0.0f)
      {
        id(backup_heater_degmin_current_sensor).publish_state(0.0f);
        ESP_LOGI("amber", "Resetting accumulated degree/minutes because diff=%.2f or not at max compressor mode.", diff);
      }
      return;
    }

    if (dt_min <= 0.0f)
    {
      return;
    }

    accumulated_backup_degmin_ += diff * dt_min;
    id(backup_heater_degmin_current_sensor).publish_state(accumulated_backup_degmin_);
    ESP_LOGD("amber", "Backup heater degree/minutes updated: +%.2f -> %.2f", diff * dt_min, accumulated_backup_degmin_);
  }

  float CalculateBackupHeaterPredictedTemperature()
  {
    uint32_t now = App.get_loop_component_start_time();
    float current_temperature = GetControlTemperature();
    float target = id(pid_heat_temperature_control).target_temperature;

    uint32_t dt_ms = now - backup_degmin_last_ms_;
    const float dt_min = (float)dt_ms / 60000.0f;
    if (dt_min <= 0.0f)
    {
      ESP_LOGW("amber", "Delta time for backup heater degree/min rate calculation is zero or negative, skipping update.");
      return 0.0f;
    }
    // Calculate degree/minute rate.
    float rate = (current_temperature - last_temperature_for_rate_) / dt_min;
    // Low-pass filter the rate to avoid spikes.
    double a = 0.2f;
    temperature_rate_c_per_min_ = (1 - a) * temperature_rate_c_per_min_ + a * rate;
    last_temperature_for_rate_ = current_temperature;
    // Predict future control temperature based on current rate.
    float predicted_temperature = current_temperature + temperature_rate_c_per_min_ * ((float)BACKUP_HEATER_LOOKAHEAD_S / 60.0f);
    backup_degmin_last_ms_ = now;
    ESP_LOGI("amber", "Backup heater temperature rate/min updated: %.2f (Predicted Temperature: %.2f°C)", temperature_rate_c_per_min_, predicted_temperature);
    return predicted_temperature;
  }

  void ResetAccumulatedDegMin()
  {
    accumulated_backup_degmin_ = 0.0f;
    id(backup_heater_degmin_current_sensor).publish_state(0.0f);
  }

  bool IsFrostProtectionActive()
  {
    return id(frost_protection_stage1_active).state || id(frost_protection_stage2_active).state;
  }

  /// @brief True while pump P0 runs a frost protection cycle on its own: the pump states, with the compressor and
  /// the backup heater off. Frost protection keeps running such a cycle while an error is active.
  bool IsFrostProtectionPumpCycle()
  {
    const bool pump_state = state_ == HeatCoolState::WAIT_PUMP_RUNNING || state_ == HeatCoolState::PUMP_RUNNING ||
                            state_ == HeatCoolState::WAIT_PUMP_STOP;
    return pump_state && IsFrostProtectionActive() && !compressor_controller_->IsRunning() && !IsBackupHeaterActive();
  }

  bool HasPumpDemand()
  {
      return id(heat_demand_active_sensor).state ||
             id(cool_demand_active_sensor).state ||
             id(frost_protection_stage1_active).state ||
             id(frost_protection_stage2_active).state;
  }

  /// @brief True when the control temperature asks for the compressor (start delta). The minimum off time is
  /// checked separately: it only delays the start, it is no reason to end the pump cycle.
  bool IsStartTemperatureReached()
  {
      // Start condition based on target temperature and start_compressor_delta
      float current_temperature = GetControlTemperature();
      if (IsCoolingDemand())
      {
        // Cooling: start when supply temp is above target + start_delta
        float target_temperature = id(pid_cool_temperature_control).target_temperature;
        float start_temperature = target_temperature + id(compressor_start_delta_cooling).state;
        if (current_temperature <= start_temperature)
        {
          ESP_LOGI("amber", "Not starting compressor because supply temperature (%.2f) is below cooling start temperature (%.2f)", current_temperature, start_temperature);
          return false;
        }
      }
      else
      {
        // Heating: start when supply temp is below target - start_delta
        float target_temperature = id(pid_heat_temperature_control).target_temperature;
        float start_temperature = target_temperature - id(compressor_start_delta_heating).state;
        if (current_temperature >= start_temperature && !id(frost_protection_stage2_active).state)
        {
          ESP_LOGI("amber", "Not starting compressor because supply temperature (%.2f) is above heating start temperature (%.2f)", current_temperature, start_temperature);
          return false;
        }
      }

      return true;
  }


  bool PerformSafetyChecks()
  {
    // An error stops everything except a frost protection pump cycle: frost protection keeps pump P0 circulating
    // with an active error too. Only a stop (standby) or maintenance mode end frost protection.
    if(id(error_active).state && state_ != HeatCoolState::IDLE && !IsFrostProtectionPumpCycle())
    {
      ESP_LOGI("amber", "Error active, stopping heatpump.");
      return true;
    }

    // Stop if pump flow stays missing for the configured delay while the compressor or the backup heater runs.
    // The backup heater counts too: in emergency mode it runs without the compressor, and an element without
    // flow overheats (the inside unit has no interlock of its own, the original controller enforced it).
    if (state_ != HeatCoolState::IDLE && (compressor_controller_->IsRunning() || IsBackupHeaterActive()) &&
        !pump_controller_->IsRunning())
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

    // Maximum supply temperature per zone: a zone supply (Tc, or Tv1/Tv2 with a mixing valve) above its maximum for
    // MAX_SUPPLY_TEMPERATURE_SAFETY_DELAY_S while the compressor or backup heater heats raises TO11 and stops. Not
    // during the hand-over after a hot switch from DHW: the hot DHW water is flushed out of the unit then.
    const int zone_above_max = IsZoneAboveMaxSupply(1) ? 1 : (IsZoneAboveMaxSupply(2) ? 2 : 0);
    if (zone_above_max != 0 && state_ != HeatCoolState::IDLE &&
        (compressor_controller_->IsRunning() || IsBackupHeaterActive()) && hand_over_started_ms_ == 0)
    {
      const uint32_t now = App.get_loop_component_start_time();
      const float supply = GetZoneSupplyTemperature(zone_above_max);
      const float maximum = zone_above_max == 1 ? id(max_supply_temperature_zone1).state : id(max_supply_temperature_zone2).state;
      if (max_supply_exceeded_since_ms_ == 0)
      {
        max_supply_exceeded_since_ms_ = now;
        ESP_LOGW("amber", "Safety check: zone %d supply temperature %.2f°C above its maximum %.2f°C, waiting %u s before shutdown.",
                 zone_above_max, supply, maximum, (unsigned) MAX_SUPPLY_TEMPERATURE_SAFETY_DELAY_S);
      }
      if ((now - max_supply_exceeded_since_ms_) >= MAX_SUPPLY_TEMPERATURE_SAFETY_DELAY_S * 1000UL)
      {
        ESP_LOGE("amber", "Safety check: zone %d supply temperature %.2f°C above its maximum %.2f°C for %u s, stopping.",
                 zone_above_max, supply, maximum, (unsigned) MAX_SUPPLY_TEMPERATURE_SAFETY_DELAY_S);
        id(error_supply_temperature_too_high).publish_state(true);
        return true;
      }
    }
    else
    {
      max_supply_exceeded_since_ms_ = 0;
    }

    // Tuo-Tui difference in the direction the unit heats or cools the water. While heating, Tuo below Tui is the
    // defrost itself (the plate heat exchanger briefly acts as evaporator), and its dip can last a few readings
    // after the defrost ends: that is no reason to stop.
    const float tuo = id(outlet_temperature_tuo).state;
    const float tui = id(inlet_temperature_tui).state;
    const bool cooling = IsWorkingMode(WORKING_MODE_COOLING);
    const float water_delta_t = cooling ? tui - tuo : tuo - tui;
    const float max_water_delta_t = cooling ? COOLING_MAX_WATER_DELTA_T_C : HEATING_MAX_WATER_DELTA_T_C;
    // After a hot switch from DHW the hot water in the unit gives a large delta-T until it is flushed out.
    if (hand_over_started_ms_ != 0 &&
        HasElapsedMs(hand_over_started_ms_, HOT_SWITCH_DELTA_T_GRACE_S * 1000UL, App.get_loop_component_start_time()))
    {
      hand_over_started_ms_ = 0;
    }
    if (water_delta_t > max_water_delta_t && (compressor_controller_->IsRunning() || IsBackupHeaterActive()) &&
        state_ != HeatCoolState::IDLE && hand_over_started_ms_ == 0)
    {
      const uint32_t now = App.get_loop_component_start_time();
      if (water_delta_t_exceeded_since_ms_ == 0)
      {
        water_delta_t_exceeded_since_ms_ = now;
        ESP_LOGW("amber", "Safety check: %s delta-T %.2f°C above %.1f°C (Tuo %.2f°C, Tui %.2f°C), waiting %u s before shutdown.",
                 cooling ? "Cooling" : "Heating", water_delta_t, max_water_delta_t, tuo, tui,
                 (unsigned) WATER_DELTA_T_SAFETY_DELAY_S);
      }

      if ((now - water_delta_t_exceeded_since_ms_) >= WATER_DELTA_T_SAFETY_DELAY_S * 1000UL)
      {
        ESP_LOGE("amber", "Safety check: %s delta-T %.2f°C above %.1f°C for %u s (Tuo %.2f°C, Tui %.2f°C), stopping to avoid damage.",
                 cooling ? "Cooling" : "Heating", water_delta_t, max_water_delta_t,
                 (unsigned) WATER_DELTA_T_SAFETY_DELAY_S, tuo, tui);
        id(error_water_delta_t_too_high).publish_state(true);
        return true;
      }
    }
    else
    {
      water_delta_t_exceeded_since_ms_ = 0;
    }

    return false;
  }
  
  void SetPidController(climate::ClimateMode climate_mode)
  {
    auto heat_call = id(pid_heat_temperature_control).make_call();
    heat_call.set_mode(climate_mode);
    heat_call.perform();
    
    auto cool_call = id(pid_cool_temperature_control).make_call();
    cool_call.set_mode(climate_mode);
    cool_call.perform();
   }
  
public:
  HeatCoolController(PumpController* pump_controller, CompressorController* compressor_controller,
                     MixingValveActuator* mv_zone1, MixingValveActuator* mv_zone2)
    : BaseController(pump_controller, compressor_controller, HeatCoolState::WAIT_FOR_STATE_SWITCH, HeatCoolState::UNKNOWN, HeatCoolState::IDLE,
                     HeatCoolState::COMPRESSOR_RUNNING) {
      mixing_valve_zone1_ = mv_zone1;
      mixing_valve_zone2_ = mv_zone2;
      PublishState(StateToString(state_));
    }

  void StopAndSetIdleState()
  {
    compressor_controller_->Stop();
    TurnOffBackupHeater();
    StopPumps();
    CloseMixingValves();
    // Safety stop: leave heating/cooling at once, also during a defrost. Drop an open defrost request first so it
    // does not write heating back after the standby.
    custom_defrost_->AbortRequest();
    SetWorkingMode(WORKING_MODE_STANDBY);
    defrost_from_dhw_tank_active_ = false;
    SetNextState(HeatCoolState::IDLE);
  }

  /// @brief True while a defrost should run on water from the DHW tank: the main component then holds the 3-way
  /// valve on DHW and the DHW pump relay on, and puts both back when this drops.
  bool IsDefrostFromDhwTankActive()
  {
    return defrost_from_dhw_tank_active_;
  }

  /// @brief Called once when a DHW run ends with the tank at its setpoint: the tank may be used for a defrost again.
  void OnDhwTankHeated()
  {
    dhw_tank_cold_for_defrost_ = false;
  }

  /// @brief At the start of a defrost while heating: use the DHW tank when "Ontdooien via tapwatervat" is on, the
  /// heating circuit is too cold to defrost on and the tank is warm enough. Otherwise the defrost runs on the
  /// heating circuit as before.
  void StartDefrostFromDhwTankIfNeeded()
  {
    if (!id(defrost_from_dhw_tank_switch).state || !id(dhw_enabled_switch).state || dhw_tank_cold_for_defrost_ ||
        !IsWorkingMode(WORKING_MODE_HEATING))
    {
      return;
    }
    const float tuo = id(outlet_temperature_tuo).state;
    const float tank_temperature = id(dhw_temperature_tw_sensor).state;
    // NaN compares false, so a missing reading keeps the defrost on the heating circuit.
    if (!(tuo <= DEFROST_DHW_TANK_MAX_START_TUO_C) || !(tank_temperature > DEFROST_DHW_TANK_MIN_TEMPERATURE_C) ||
        !(tank_temperature <= DEFROST_DHW_TANK_MAX_TEMPERATURE_C))
    {
      return;
    }
    ESP_LOGI("amber", "Defrost on water from the DHW tank (Tuo %.1f°C, Tw %.1f°C).", tuo, tank_temperature);
    defrost_from_dhw_tank_active_ = true;
    defrost_from_dhw_tank_started_ms_ = App.get_loop_component_start_time() | 1;
    defrost_from_dhw_tank_start_tui_ = id(inlet_temperature_tui).state;
  }

  /// @brief Once the tank water has reached the unit Tui must be above its value at the start of the defrost. If
  /// not, the tank gives no heat: back to the heating circuit, and no tank until a DHW run has heated it.
  void CheckDefrostFromDhwTank()
  {
    if (!defrost_from_dhw_tank_active_ || defrost_from_dhw_tank_started_ms_ == 0 ||
        !HasElapsedMs(defrost_from_dhw_tank_started_ms_, DEFROST_DHW_TANK_CHECK_TIME_S * 1000UL, App.get_loop_component_start_time()))
    {
      return;
    }
    defrost_from_dhw_tank_started_ms_ = 0;
    const float tui = id(inlet_temperature_tui).state;
    if (!(tui > defrost_from_dhw_tank_start_tui_))
    {
      ESP_LOGW("amber", "DHW tank gives no heat for the defrost (Tui %.1f°C, %.1f°C at the start), back to the heating circuit.",
               tui, defrost_from_dhw_tank_start_tui_);
      dhw_tank_cold_for_defrost_ = true;
      defrost_from_dhw_tank_active_ = false;
      tank_valve_return_started_ms_ = App.get_loop_component_start_time() | 1;
    }
  }

  bool HasCompressorDemand()
  {
    bool has_active_demand = false;
  
    // When compressor is running only consider the active demand for the current mode.
    if(compressor_controller_->IsRunning())
    {
      has_active_demand = IsWorkingMode(WORKING_MODE_COOLING) ? id(cool_demand_active_sensor).state : id(heat_demand_active_sensor).state || id(frost_protection_stage2_active).state;
    }
    else 
    {
      has_active_demand = id(heat_demand_active_sensor).state || id(cool_demand_active_sensor).state || id(frost_protection_stage2_active).state;
    }

    if (!has_active_demand)
    {
      return false;
    }

    // Frost protection stage 2 is no compressor demand while an error is active: the pump only circulates then.
    if (id(error_active).state)
    {
      return false;
    }

    if(requested_to_stop_)
    {
      ESP_LOGI("amber", "Compressor stop requested, ignoring compressor demand until stopped.");
      return false;
    }

    return true;
  }

  /// @brief Takes over units that kept running while the ESP restarted, instead of stopping them.
  /// Only called with the 3-way valve in the heat/cool position and pump P0 running.
  /// hand_over: the compressor comes running from DHW (hot switch), its start time is known and kept.
  void ResumeFromRunningUnits(bool hand_over = false)
  {
    const bool compressor_running = compressor_controller_->IsRunning();
    const bool compressor_commanded = compressor_controller_->IsCommanded();
    requested_to_stop_ = false;
    start_current_temperature_ = 0.0f;
    pump_flow_missing_since_ms_ = 0;
    water_delta_t_exceeded_since_ms_ = 0;
    max_supply_exceeded_since_ms_ = 0;
    dew_point_undershoot_since_ms_ = 0;
    pump_controller_->AdoptRunningPump();
    const bool cooling = IsWorkingMode(WORKING_MODE_COOLING);

    if (compressor_running && compressor_commanded)
    {
      SetPidController(cooling ? climate::CLIMATE_MODE_COOL : climate::CLIMATE_MODE_HEAT);
      GetPidController().reset_integral_term();
      ResetMixingValvesIntegralTerm();
      if (cooling)
      {
        // Cooling runs with the enabled mixing valves fully open, normally set on PUMP_RUNNING entry which the resume
        // skips. Reapply it (no write when a valve is already open) so a closed valve does not block the cooled water.
        OpenMixingValves();
      }
      // The run time before the restart is unknown: keep the compressor on for at least the minimum on time.
      if (!hand_over)
      {
        compressor_controller_->RecordStartTime();
      }
      else
      {
        // Hot switch: go straight down from the DHW level to the heating start level.
        hand_over_started_ms_ = App.get_loop_component_start_time() | 1;
        compressor_controller_->ApplyCompressorMode(DetermineSoftStartMode(), true);
      }
      if (id(defrost_running_sensor).state)
      {
        // Actual defrost: P1 is off during a defrost, DEFROSTING starts it again when the defrost ends.
        StopSecondaryPumpsIfNeeded();
        SetNextState(HeatCoolState::DEFROSTING);
      }
      else
      {
        // No defrost or still in the pre-phase: COMPRESSOR_RUNNING keeps heating and handles the switch to
        // DEFROSTING (and stops P1) once the actual defrost starts. P1 may have stayed off when a defrost ended
        // during the restart, run it again on demand as IDLE does. After a hot switch COMPRESSOR_RUNNING starts them
        // once the 3-way valve is on CV.
        if (!hand_over && (id(heat_demand_active_sensor).state || id(cool_demand_active_sensor).state))
        {
          StartSecondaryPumpsIfNeeded();
        }
        SetNextState(HeatCoolState::COMPRESSOR_RUNNING);
      }
      return;
    }

    // The remaining cases continue the pump cycle (via WAIT_COMPRESSOR_STOP or directly). A pump cycle started from
    // IDLE runs the secondary pumps with it, and the resume skips that start, so start them here (not during a
    // defrost, like WAIT_PUMP_STOP).
    if (!id(defrost_active_sensor).state)
    {
      StartSecondaryPumpsIfNeeded();
    }

    if (compressor_commanded)
    {
      // Level set but compressor not (yet) running: it was starting. Cancel the start, the normal flow
      // starts it again with the minimum off time and pump settle time.
      ESP_LOGI("amber", "Resume: compressor was starting, cancelling the start.");
      compressor_controller_->Stop();
      SetNextState(HeatCoolState::WAIT_COMPRESSOR_STOP);
      return;
    }

    compressor_controller_->RecordStopTime();
    // Level 0 but still running: the compressor was stopping. Otherwise only the pump was running.
    SetNextState(compressor_running ? HeatCoolState::WAIT_COMPRESSOR_STOP : HeatCoolState::PUMP_RUNNING);
  }

  /// @brief Evaluates the safety checks without running the state machine (used while an OTA update holds it).
  bool HasSafetyStopCondition()
  {
    return PerformSafetyChecks();
  }

  void SetHeatPIDValue(float pid_value)
  {
    compressor_heat_pid_ = pid_value;
  }

  void SetCoolPIDValue(float pid_value)
  {
    compressor_cool_pid_ = pid_value;
  }

  float GetPIDValue()
  {
    return IsCoolingDemand() ? compressor_cool_pid_ : compressor_heat_pid_;
  }

  void InitializeBackupDegMinTracking()
  {
    backup_degmin_last_ms_ = App.get_loop_component_start_time();
  }

  int DetermineCompressorMode()
  {
    const uint32_t now = App.get_loop_component_start_time();
    int desired_compressor_mode = MapPIDToCompressorMode();
    auto current_compressor_mode = id(compressor_control_select).active_index().value();
    int max_allowed = GetMaxAllowedCompressorMode();
    float current_temperature = GetControlTemperature();
    float target = GetPidController().target_temperature;

    // Hysteresis: hold the compressor mode while the control temperature stays close to the setpoint.
    // Inside the PID deadband the PID output still moves a little (kp_multiplier), which is enough to
    // flip the rounded compressor mode back and forth between two adjacent modes.
    const float hysteresis = id(compressor_hysteresis).state;
    const float dt = current_temperature - target;
    if (hysteresis > 0.0f && fabsf(dt) < hysteresis)
    {
      int clamped_mode = std::min((int)current_compressor_mode, max_allowed);
      ESP_LOGI("amber", "ΔT=%.2f°C within compressor hysteresis %.1f°C, compressor mode remains at %d", dt, hysteresis, clamped_mode);
      return clamped_mode;
    }

    // Guard: never modulate up when temperature has already overshot the setpoint
    const float TEMP_MARGIN = 0.3f;
    bool overshoot = IsWorkingMode(WORKING_MODE_COOLING)
      ? (current_temperature < (target - TEMP_MARGIN))
      : (current_temperature > (target + TEMP_MARGIN));
    if (overshoot && desired_compressor_mode > current_compressor_mode)
    {
      ESP_LOGW("amber", "Temperature has overshot target and PID controller wanted to move to a higher compressor mode.");
      return current_compressor_mode;
    }

    int capped_mode_index = std::min(desired_compressor_mode, max_allowed);

    ESP_LOGI("amber", "PID %.2f -> mode %d (previous mode %d)", GetPIDValue(), capped_mode_index, current_compressor_mode);
    return capped_mode_index;
  }

  bool ShouldStopCompressor()
  {
    // Never stop during a defrost, including the pre-phase (2118 set), or an oil return cycle, whatever the reason
    // (no demand, overshoot, stop request). The outdoor unit only runs the pre-phase and the defrost while the
    // compressor runs: a stop aborts the defrost and leaves 2118 set until standby, so the ice stays. Safety
    // stops do not pass here.
    if (id(defrost_active_sensor).state || id(oil_return_cycle_active).state)
    {
      ESP_LOGI("amber", "Defrost or oil return cycle active, not stopping the compressor until it has finished.");
      return false;
    }

    if(!HasCompressorDemand())
    {
      return true;
    }

    float target_temperature = GetPidController().target_temperature;
    float current_temperature = GetControlTemperature();

    // Overshoot is positive when temp has passed the setpoint in the working direction
    // Heating: too hot (Tc > target), Cooling: too cold (Tc < target)
    // While the controller is driving the backup heater it stops on its own configured
    // stop delta, so a backup delta above the compressor delta is not capped by it.
    // backup_heater_start_time_ms_ is set when the element is turned on and cleared when it
    // is turned off, so it reflects the commanded state immediately, while
    // IsBackupHeaterActive() for external backup heating only updates once the modbus
    // relay state comes back.
    // Right after a hot switch from DHW the hot water in the unit passes the supply sensor: no overshoot stop.
    if (hand_over_started_ms_ != 0)
    {
      return false;
    }

    float stop_delta = backup_heater_start_time_ms_ != 0 ? id(backup_heater_stop_delta).state
                       : (IsWorkingMode(WORKING_MODE_COOLING) ? id(compressor_stop_delta_cooling).state : id(compressor_stop_delta_heating).state);
    float overshoot = IsWorkingMode(WORKING_MODE_COOLING) ? (target_temperature - current_temperature) : (current_temperature - target_temperature);

    if (overshoot >= stop_delta)
    {
      if (id(oil_return_cycle_active_settled).state)
      {
        ESP_LOGI("amber", "Not stopping compressor because oil return cycle is active.");
        return false;
      }

      ESP_LOGI("amber", "Stopping compressor because it reached delta %.2f°C (overshoot=%.2f°C).", stop_delta, overshoot);
      return true;
    }

    return false;
  }

  /// @brief Dew point protection: true when the supply stayed too close to the room dew point while cooling. This is a
  /// normal stop, not an error: cooling starts again once the water is above the setpoint + start delta.
  bool IsDewPointStopNeeded()
  {
    const float min_supply = id(cooling_min_supply_temperature).state;  // NAN: protection off or no dew point
    const float limit = min_supply - id(cooling_dew_point_margin).state * (1.0f - COOLING_DEW_POINT_STOP_MARGIN_FRACTION);
    // A stop would break off an oil return cycle; the water only gets warmer during it.
    if (!IsWorkingMode(WORKING_MODE_COOLING) || !(GetControlTemperature() < limit) ||
        id(defrost_active_sensor).state || id(oil_return_cycle_active).state)
    {
      dew_point_undershoot_since_ms_ = 0;
      return false;
    }
    const uint32_t now = App.get_loop_component_start_time();
    if (dew_point_undershoot_since_ms_ == 0)
    {
      dew_point_undershoot_since_ms_ = now | 1;
      return false;
    }
    return HasElapsedMs(dew_point_undershoot_since_ms_, COOLING_DEW_POINT_STOP_DELAY_S * 1000UL, now);
  }

  void StopForDewPoint()
  {
    ESP_LOGW("amber", "Stopping compressor: cooling supply %.1f°C too close to the room dew point %.1f°C.",
             GetControlTemperature(), id(room_dew_point).state);
    dew_point_undershoot_since_ms_ = 0;
    Stop();
  }

  void Stop()
  {
    ESP_LOGI("amber", "Stopping compressor as requested by controller.");
    compressor_controller_->Stop();
    CloseMixingValves();
    SetNextState(HeatCoolState::WAIT_COMPRESSOR_STOP);
  }

  /// @brief Hot switch to DHW: the secondary pumps stop and the mixing valves close before the valve moves.
  void PrepareHandOver() override
  {
    StopSecondaryPumpsIfNeeded();
    CloseMixingValves();
    SetPidController(climate::CLIMATE_MODE_OFF);
    start_current_temperature_ = 0.0f;
  }

  void OnStateEnter(HeatCoolState new_state) override
  {
    switch (new_state)
    {
      case HeatCoolState::PUMP_RUNNING:
      {
        bool frost_protection = id(frost_protection_stage1_active).state || id(frost_protection_stage2_active).state;
        bool frost_protection_without_heat_demand = frost_protection && !id(heat_demand_active_sensor_zone_1).state && !id(heat_demand_active_sensor_zone_2).state;
        if (IsCoolingDemand() || frost_protection_without_heat_demand)
        {
          OpenMixingValves();
        }
        break;
      }

      case HeatCoolState::COMPRESSOR_RUNNING:
        backup_degmin_last_ms_ = App.get_loop_component_start_time();
        break;

      case HeatCoolState::WAIT_BACKUP_HEATER_RUNNING:
        ResetAccumulatedDegMin();
        break;

      case HeatCoolState::DEFROSTING:
        defrost_start_temperature_ = GetControlTemperature();
        break;

      default:
        break;
    }

    // The defrost boost lasts for one backup heater cycle only.
    if (new_state != HeatCoolState::WAIT_BACKUP_HEATER_RUNNING && new_state != HeatCoolState::BACKUP_HEATER_RUNNING)
    {
      defrost_boost_active_ = false;
    }
  }

  void UpdateStateMachine()
  {
    uint32_t now = App.get_loop_component_start_time();
    if(PerformSafetyChecks())
    {
      StopAndSetIdleState();
      return;
    }

    if (secondary_pumps_running_)
    {
      UpdatePumpP2();
    }

    // After a hot switch from DHW or using the DHW tank for a defrost: start the zone pumps once the 3-way valve has
    // had its travel time to CV, also when the run continues in a backup heater state. P1 stays off during a defrost;
    // DEFROSTING starts it afterwards (at once when the valve is back by then).
    bool tank_valve_returned = false;
    if (tank_valve_return_started_ms_ != 0 &&
        HasElapsedMs(tank_valve_return_started_ms_, DEFROST_DHW_TANK_VALVE_RETURN_TIME_S * 1000UL, now))
    {
      tank_valve_return_started_ms_ = 0;
      tank_valve_returned = true;
    }
    const bool hot_switch_valve_on_cv = hand_over_started_ms_ != 0 &&
                                        HasElapsedMs(hand_over_started_ms_, THREE_WAY_VALVE_SWITCH_TIME_S * 1000UL, now);
    if ((hot_switch_valve_on_cv || tank_valve_returned) && tank_valve_return_started_ms_ == 0 &&
        !secondary_pumps_running_ && state_ != HeatCoolState::DEFROSTING &&
        (id(heat_demand_active_sensor).state || id(frost_protection_stage2_active).state))
    {
      StartSecondaryPumpsIfNeeded();
    }

    switch (state_)
    {
      case HeatCoolState::UNKNOWN:
        break;

      case HeatCoolState::IDLE:
      {
        requested_to_stop_ = false;

        if(!HasPumpDemand())
        {
          StopSecondaryPumpsIfNeeded();
          break;
        }

        // P1 runs continuously on heat/cool demand; frost protection alone only runs P1 together with the P0 interval cycles.
        if (id(heat_demand_active_sensor).state || id(cool_demand_active_sensor).state)
        {
          StartSecondaryPumpsIfNeeded();
        }
        else
        {
          StopSecondaryPumpsIfNeeded();
        }

        // Start pump on interval, without the pump running we cannot determine if there is actual compressor demand as Tc can change.
        if (pump_controller_->ShouldStartNextPumpCycle())
        {
          pump_controller_->Start();
          StartSecondaryPumpsIfNeeded();
          SetNextState(HeatCoolState::WAIT_PUMP_RUNNING);
        }
        break;
      }

      case HeatCoolState::WAIT_PUMP_RUNNING:
      {
        if (pump_controller_->IsRunning())
        {
          pump_controller_->ClearStartWaitTimer();
          SetNextState(HeatCoolState::PUMP_RUNNING);
        }
        else 
        {
          const uint32_t timeout_ms = PUMP_START_TIMEOUT_S * 1000UL;
          if ((now - pump_controller_->GetStartWaitStartedTime()) >= timeout_ms)
          {
            id(error_pump_start_timeout).publish_state(true);
            if (IsFrostProtectionActive())
            {
              // The flow switch reports no flow, but the pump can still circulate: keep it on for frost protection.
              // The error blocks the compressor and the backup heater, so the cycle stays pump only.
              ESP_LOGE("amber", "Heat/cool pump start timeout reached after %lu seconds, keeping the pump on for frost protection.", (unsigned long) PUMP_START_TIMEOUT_S);
              pump_controller_->ClearStartWaitTimer();
              SetNextState(HeatCoolState::PUMP_RUNNING);
            }
            else
            {
              ESP_LOGE("amber", "Heat/cool pump start timeout reached after %lu seconds, stopping system.", (unsigned long) PUMP_START_TIMEOUT_S);
              StopPumps();
              SetNextState(HeatCoolState::WAIT_PUMP_STOP);
            }
          }
        }
        break;
      }

      case HeatCoolState::PUMP_RUNNING:
      {
        pump_controller_->ApplySpeedChangeIfNeeded(false);

        // Stop if there is no compressor demand or the temperature does not ask for the compressor and pump interval is finished.
        const bool compressor_wanted = HasCompressorDemand() && IsStartTemperatureReached();
        if (!compressor_wanted && pump_controller_->IsIntervalCycleFinished())
        {
          ESP_LOGI("amber", "Stopping pump (interval cycle finished)");
          // P1 keeps running between pump cycles while there is demand, idle stops it when the demand is gone.
          pump_controller_->Stop();
          SetNextState(HeatCoolState::WAIT_PUMP_STOP);
          break;
        }

        if (!compressor_wanted)
        {
          break;
        }

        // A frost protection cycle keeps the pump on without flow (pump start timeout). The compressor and the
        // backup heater only start with flow, also once the error has been reset during that cycle.
        if (!pump_controller_->IsRunning())
        {
          ESP_LOGW("amber", "Not starting compressor or backup heater because the flow switch reports no flow.");
          break;
        }

        // The compressor is wanted: keep the pump running while the minimum off time passes. Ending the pump
        // cycle here would delay the start by a full pump interval.
        if (!compressor_controller_->HasPassedMinOffTime())
        {
          ESP_LOGI("amber", "Not starting compressor because minimum compressor time off is not reached.");
          break;
        }

        // Settle temperature before starting compressor.
        if (!pump_controller_->IsPumpSettled())
        {
          ESP_LOGI("amber", "Not starting compressor because temperature needs to stabilize (pump on time too short)");
          break;
        }

        SetWorkingMode(IsCoolingDemand() ? WORKING_MODE_COOLING : WORKING_MODE_HEATING);
        SetPidController(IsCoolingDemand() ? climate::CLIMATE_MODE_COOL : climate::CLIMATE_MODE_HEAT);

        if(id(emergency_mode_enabled).state)
        {
          ESP_LOGW("amber", "Emergency mode enabled, not starting compressor but switching on backup heater");
          TurnOnBackupHeater();
          SetNextState(HeatCoolState::WAIT_BACKUP_HEATER_RUNNING);
        }
        else
        {
          // The outdoor unit does not start the compressor while it preheats it (P07, about 30 min). Keep the pump
          // running and start once the preheat is done, instead of letting the start time out.
          if (compressor_controller_->IsWaitingForPreheat())
          {
            break;
          }
          compressor_controller_->ApplyCompressorMode(DetermineSoftStartMode());
          compressor_controller_->ArmStartWaitTimer();
          SetNextState(HeatCoolState::WAIT_COMPRESSOR_RUNNING);
        }
        break;
      }

      case HeatCoolState::WAIT_COMPRESSOR_RUNNING:
      {
        if (compressor_controller_->IsRunning())
        {
          GetPidController().reset_integral_term();
          ResetMixingValvesIntegralTerm();
          compressor_controller_->RecordStartTime();
          SetNextState(HeatCoolState::COMPRESSOR_SOFTSTART);
        }
        else
        {
          const uint32_t timeout_ms = COMPRESSOR_START_TIMEOUT_S * 1000UL;
          if ((now - compressor_controller_->GetStartWaitStartedTime()) >= timeout_ms)
          {
            if (compressor_controller_->RegisterStartTimeout())
            {
              ESP_LOGE("amber", "Heat/cool compressor start timeout reached after %lu seconds, stopping system.", (unsigned long) COMPRESSOR_START_TIMEOUT_S);
              id(error_compressor_start_timeout).publish_state(true);
            }
            // WAIT_COMPRESSOR_STOP returns to PUMP_RUNNING, which retries after the minimum off time.
            compressor_controller_->Stop();
            SetNextState(HeatCoolState::WAIT_COMPRESSOR_STOP);
          }
        }
        break;
      }

      case HeatCoolState::COMPRESSOR_SOFTSTART:
      {
        pump_controller_->ApplySpeedChangeIfNeeded(false);
        
        if(IsWorkingMode(WORKING_MODE_HEATING))
        {
          ApplyMixingValvePositions();
        }

        // A controlled stop does not wait for the soft start or the minimum on time.
        if (IsControlledStopRequested() && ShouldStopCompressor())
        {
          ESP_LOGI("amber", "Controlled stop: stopping compressor during soft start.");
          Stop();
          break;
        }

        if (IsDewPointStopNeeded())
        {
          StopForDewPoint();
          break;
        }

        if (compressor_controller_->HasPassedSoftStartDuration())
        {
          SetNextState(HeatCoolState::COMPRESSOR_RUNNING);
        }
        break;
      }

      case HeatCoolState::COMPRESSOR_RUNNING:
      {
        pump_controller_->ApplySpeedChangeIfNeeded(true);

        if(IsWorkingMode(WORKING_MODE_HEATING))
        {
          ApplyMixingValvePositions();
        }

        if(start_current_temperature_ == 0.0f)
        {
          start_current_temperature_ = GetControlTemperature();
        }

        // Keep heating during the outdoor unit's pre-phase, react once the actual defrost starts.
        if (id(defrost_running_sensor).state)
        {
          StopSecondaryPumpsIfNeeded();
          StartDefrostFromDhwTankIfNeeded();
          SetNextState(HeatCoolState::DEFROSTING);
          break;
        }

        // Forced defrost requested (custom defrost): keep the compressor running until 2118 rises.
        if (custom_defrost_->IsRequestActive())
        {
          break;
        }

        // Condensation does not wait for the minimum on time.
        if (IsDewPointStopNeeded())
        {
          StopForDewPoint();
          break;
        }

        if (compressor_controller_->HasPassedMinOnTime() || IsControlledStopRequested())
        {
          if(ShouldStopCompressor())
          {
            ESP_LOGI("amber", "Stopping compressor because there is no demand or a temperature overshoot.");
            Stop();
            break;
          }
        }
        else 
        {
          ESP_LOGI("amber", "Minimum compressor on time not reached, not checking for potential stop conditions yet.");
        }

        // Backup heater logic only applies to heating mode, and not while the compressor only runs on to finish its
        // minimum on time, an oil return cycle or a defrost (no demand anymore or a stop request).
        if (!IsWorkingMode(WORKING_MODE_COOLING) && HasCompressorDemand())
        {
          if (id(sg_ready_max_boost_mode_active_sensor).state &&
              GetControlTemperature() < GetPidController().target_temperature + id(backup_heater_stop_delta).state)
          {
            ESP_LOGI("amber", "Enabling backup heater (SG Ready max boost active)");
            TurnOnBackupHeater();
            SetNextState(HeatCoolState::WAIT_BACKUP_HEATER_RUNNING);
            break;
          }

          if (IsBackupHeaterBlockedByOutsideTemperature())
          {
            // Not counting degree/minutes while blocked: once the block ends the time in between must not be added in one step,
            // and degree/minutes counted before the block started must not carry over either.
            InitializeBackupDegMinTracking();
            if (accumulated_backup_degmin_ != 0.0f)
            {
              ResetAccumulatedDegMin();
            }
          }
          else
          {
            CalculateAccumulatedDegreeMinutes();
            if(IsAccumulatedDegreeMinutesReached())
            {
              TurnOnBackupHeater();
              SetNextState(HeatCoolState::WAIT_BACKUP_HEATER_RUNNING);
              break;
            }
          }
        }
        else
        {
          // Not counting degree/minutes now: when the demand returns the time in between must not be added in one step.
          InitializeBackupDegMinTracking();
        }

        compressor_controller_->ApplyCompressorMode(DetermineCompressorMode());
        break;
      }

      case HeatCoolState::WAIT_COMPRESSOR_STOP:
      {
        if (!compressor_controller_->IsRunning())
        {
          start_current_temperature_ = 0;

          // When not requested to stop, let the pump run for another cycle.
          if(!requested_to_stop_)
          {
            pump_controller_->RestartPumpRunCycle();
          }
          SetNextState(HeatCoolState::PUMP_RUNNING);
        }
        break;
      }

      case HeatCoolState::WAIT_PUMP_STOP:
      {
        if (!pump_controller_->IsRunning())
        {
          // No wait for 2118 here: the compressor has stopped, and the outdoor unit only runs its defrost (and
          // pre-phase) while the compressor runs. 2118 then stays set until standby, which clears it.
          pump_controller_->ClearStopWaitTimer();
          SetWorkingMode(WORKING_MODE_STANDBY);
          SetPidController(climate::CLIMATE_MODE_OFF);
          CloseMixingValves();
          SetNextState(HeatCoolState::IDLE);
        }
        else 
        {
          const uint32_t timeout_ms = PUMP_STOP_TIMEOUT_S * 1000UL;
          if ((now - pump_controller_->GetStopWaitStartedTime()) >= timeout_ms)
          {
            ESP_LOGE("amber", "Heat/cool pump stop timeout reached after %lu seconds, forcing idle state.", (unsigned long) PUMP_STOP_TIMEOUT_S);
            id(error_pump_stop_timeout).publish_state(true);
            StopPumps();
            SetWorkingMode(WORKING_MODE_STANDBY);
            SetPidController(climate::CLIMATE_MODE_OFF);
            CloseMixingValves();
            SetNextState(HeatCoolState::IDLE);
          }
        }
        break;
      }

      case HeatCoolState::WAIT_BACKUP_HEATER_RUNNING:
      {
        if (IsBackupHeaterActive())
        {
          last_temperature_for_rate_ = GetControlTemperature();
          temperature_rate_c_per_min_ = 0.0f;
          backup_degmin_last_ms_ = backup_heater_start_time_ms_;
          SetNextState(HeatCoolState::BACKUP_HEATER_RUNNING);
        }
        break;
      }

      case HeatCoolState::BACKUP_HEATER_RUNNING:
      {
        ApplyMixingValvePositions();

        // Emergency mode was switched off during a cycle on the backup heater alone (no compressor request).
        // The compressor is only started from PUMP_RUNNING, so end the backup heater cycle and go back there.
        if (!id(emergency_mode_enabled).state && !compressor_controller_->IsCommanded())
        {
          ESP_LOGI("amber", "Emergency mode disabled, stopping backup heater and returning to the pump cycle.");
          TurnOffBackupHeater();
          LeaveStateAndSetNextStateAfterWaitTime(HeatCoolState::PUMP_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
          break;
        }

        float current_temperature = GetControlTemperature();
        float target_temperature = id(pid_heat_temperature_control).target_temperature;

        if (current_temperature >= target_temperature + id(backup_heater_stop_delta).state)
        {
          ESP_LOGI("amber", "Disabling backup heater because measured temperature %.2f°C exceeded stop temperature delta %.2f°C.", current_temperature, target_temperature + id(backup_heater_stop_delta).state);
          TurnOffBackupHeater();
          LeaveStateAndSetNextStateAfterWaitTime(id(emergency_mode_enabled).state ? HeatCoolState::PUMP_RUNNING : HeatCoolState::COMPRESSOR_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
          break;
        }

        // The boost after a defrost only recovers the defrost dip: stop once the control temperature is back at its
        // value from the defrost start, or after the maximum boost time. When the compressor still cannot keep up,
        // the degree/minutes switch the backup heater on again.
        if (defrost_boost_active_ && !id(emergency_mode_enabled).state)
        {
          const bool recovered = !std::isnan(defrost_start_temperature_) && current_temperature >= defrost_start_temperature_;
          const bool max_time_reached = App.get_loop_component_start_time() - backup_heater_start_time_ms_ >= DEFROST_BACKUP_HEATER_BOOST_MAX_S * 1000UL;
          if (recovered || max_time_reached)
          {
            ESP_LOGI("amber", "Disabling defrost boost backup heater (%s, %.2f°C, %.2f°C at defrost start).",
                     recovered ? "temperature recovered" : "maximum boost time reached", current_temperature, defrost_start_temperature_);
            TurnOffBackupHeater();
            LeaveStateAndSetNextStateAfterWaitTime(HeatCoolState::COMPRESSOR_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
            break;
          }
        }

        if(!id(emergency_mode_enabled).state)
        {
          uint32_t now = App.get_loop_component_start_time();
          float predicted_temperature = CalculateBackupHeaterPredictedTemperature();
          // Disable backup heater if predicted Temperature is above target.
          uint32_t settle_elapsed_ms = now - backup_heater_start_time_ms_;
          uint32_t settle_time_ms = BACKUP_HEATER_PREDICTION_SETTLE_TIME_S * 1000UL;
          // Only check predicition after a minimum settle time to avoid disabling backup heater too early due to initial temperature fluctuations when turning it on.
          if (predicted_temperature >= target_temperature + id(backup_heater_stop_delta).state && settle_elapsed_ms >= settle_time_ms)
          { // Margin to buffer some heat to reduce undershoot.
            ESP_LOGI("amber", "Disabling backup heater (predicted Temperature %.2f°C above target %.2f°C)", predicted_temperature, target_temperature);
            TurnOffBackupHeater();
            LeaveStateAndSetNextStateAfterWaitTime(HeatCoolState::COMPRESSOR_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
            break;
          }
        }

        if(ShouldStopCompressor())
        {
          TurnOffBackupHeater();
          if (id(emergency_mode_enabled).state)
          {
            ESP_LOGI("amber", "Stopping backup heater because there is no demand or a temperature overshoot.");
            compressor_controller_->Stop();
            SetNextState(HeatCoolState::PUMP_RUNNING);
          }
          else if (!compressor_controller_->HasPassedMinOnTime() && !IsControlledStopRequested())
          {
            // Backup heater is off; COMPRESSOR_RUNNING stops the compressor once the minimum on time has passed.
            ESP_LOGI("amber", "Minimum compressor on time not reached, keeping compressor running until it has passed.");
            LeaveStateAndSetNextStateAfterWaitTime(HeatCoolState::COMPRESSOR_RUNNING, BACKUP_HEATER_OFF_SETTLE_TIME_S * 1000UL);
          }
          else
          {
            ESP_LOGI("amber", "Stopping compressor and backup heater because there is no demand or a temperature overshoot.");
            compressor_controller_->Stop();
            SetNextState(HeatCoolState::WAIT_COMPRESSOR_STOP);
          }
          break;
        }

        // The backup heater supplements the compressor, so the compressor runs at its maximum allowed mode meanwhile
        // (one step per frequency change interval). The outdoor unit sets the frequency itself during a defrost, and
        // emergency mode never runs the compressor.
        if (compressor_controller_->IsCommanded() && !id(defrost_running_sensor).state && !id(emergency_mode_enabled).state)
        {
          compressor_controller_->ApplyCompressorMode(GetMaxAllowedCompressorMode());
        }
        break;
      }

      case HeatCoolState::DEFROSTING:
      {
        if (id(defrost_active_sensor).state)
        {          
          pump_controller_->ApplySpeedChangeIfNeeded(false);
          CheckDefrostFromDhwTank();
          ESP_LOGI("amber", "Defrost busy, waiting before making changes to compressor.");
          break;
        }

        pump_controller_->ResetHeatingPidState();
        GetPidController().reset_integral_term();
        ResetMixingValvesIntegralTerm();
        if (defrost_from_dhw_tank_active_)
        {
          // The valve goes back to CV now. As after a hot switch from DHW: the hot tank water still in the unit is
          // flushed into the heating circuit, and the zone pumps start once the valve has had its travel time.
          defrost_from_dhw_tank_active_ = false;
          hand_over_started_ms_ = now | 1;
          tank_valve_return_started_ms_ = now | 1;
        }
        else if (tank_valve_return_started_ms_ == 0)
        {
          // Not after a fallback from a cold tank while the valve is still on its way back: the zone pumps then
          // start once it has had its travel time.
          StartSecondaryPumpsIfNeeded();
        }

        if (id(temperature_outside_ta_avg_1h).state <= id(defrost_backup_heater_boost_temperature_sensor).state && !requested_to_stop_)
        {
          ESP_LOGI("amber", "Defrost ended, enabling backup heater as configured for outside temperature %.2f°C to recover the defrost dip.", id(temperature_outside_ta_avg_1h).state);
          TurnOnBackupHeater();
          SetNextState(HeatCoolState::WAIT_BACKUP_HEATER_RUNNING);
          defrost_boost_active_ = true;
        }
        else
        {
          float current_temperature = GetControlTemperature();
          float target_temperature = id(pid_heat_temperature_control).target_temperature;
          bool should_use_defrost_recovery_mode = current_temperature < target_temperature - 3.0f;
          if(should_use_defrost_recovery_mode)
          {
            compressor_controller_->ApplyDefrostRecoveryMode();
          }
          LeaveStateAndSetNextStateAfterWaitTime(HeatCoolState::COMPRESSOR_RUNNING, COMPRESSOR_SETTLE_TIME_AFTER_DEFROST_S * 1000UL);
        }
        break;
      }

      case HeatCoolState::WAIT_FOR_STATE_SWITCH:
      {
        ProcessDeferredStateChange();
        break;
      }
    }
  }

  void StopPumps()
  {
    pump_controller_->Stop();
    StopSecondaryPumpsIfNeeded();
  }

  /// Starts the secondary pumps: P1 always, P2 only when zone 2 asks for it (see IsPumpP2Wanted).
  void StartSecondaryPumpsIfNeeded()
  {
    secondary_pumps_running_ = true;
    if(id(pump_p1_enabled).state && !id(pump_p1_relay_switch).state)
    {
      ESP_LOGI("amber", "Starting pump P1");
      id(pump_p1_relay_switch).turn_on();
    }
    UpdatePumpP2();
  }

  void StopSecondaryPumpsIfNeeded()
  {
    secondary_pumps_running_ = false;
    if(id(pump_p1_enabled).state && id(pump_p1_relay_switch).state)
    {
      ESP_LOGI("amber", "Stopping pump P1");
      id(pump_p1_relay_switch).turn_off();
    }
    if(id(pump_p2_enabled).state && id(pump_p2_relay_switch).state)
    {
      ESP_LOGI("amber", "Stopping pump P2");
      id(pump_p2_relay_switch).turn_off();
    }
  }

  /// P2 is the circulation pump of zone 2. Like the original controller (M11.9 on, M11.10 off) it runs during
  /// space heating only: on zone 2 heat demand, or on frost protection (then only while P0 runs, so together with the
  /// P0 interval cycles, also when zone 1 keeps the secondary pumps active in IDLE). Not during cooling, including the
  /// run-on of a cooling compressor after the demand switched to heating (the working mode is still cooling then).
  bool IsPumpP2Wanted()
  {
    if (IsCoolingDemand() || IsWorkingMode(WORKING_MODE_COOLING))
    {
      return false;
    }
    if (id(heat_demand_active_sensor_zone_2).state)
    {
      return true;
    }
    bool frost_protection = id(frost_protection_stage1_active).state || id(frost_protection_stage2_active).state;
    return frost_protection && pump_controller_->IsRunning();
  }

  void UpdatePumpP2()
  {
    if (!id(pump_p2_enabled).state)
    {
      return;
    }
    bool wanted = IsPumpP2Wanted();
    if (wanted && !id(pump_p2_relay_switch).state)
    {
      ESP_LOGI("amber", "Starting pump P2");
      id(pump_p2_relay_switch).turn_on();
    }
    else if (!wanted && id(pump_p2_relay_switch).state)
    {
      ESP_LOGI("amber", "Stopping pump P2 (no zone 2 heat demand)");
      id(pump_p2_relay_switch).turn_off();
    }
  }

  pid::PIDClimate& GetPidController()
  {
    return IsWorkingMode(WORKING_MODE_COOLING) ? id(pid_cool_temperature_control) : id(pid_heat_temperature_control);
  }
};
