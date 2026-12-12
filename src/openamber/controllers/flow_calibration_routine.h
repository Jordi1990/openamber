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
#include <string>

#include "routine_controller.h"

using namespace esphome;

enum class FlowCalibrationState
{
  IDLE,
  STARTING_PUMP,
  CIRCULATING,
  MIN_PWM_SEARCH,
  OFFSET_SETTLE,
  OFFSET_MEASURE,
  HEATER_SETTLE,
  HEATER_MEASURE,
  FINAL_SETTLE,
  FINAL_MEASURE,
  WAIT_FOR_STATE_SWITCH,
};

/// @brief Flow calibration routine (maintenance mode only).
///
/// The backup element sits between Tui and Tuo. With the compressor off, the pump runs a fixed set of PWM steps:
///   1. Pump only: Tuo - Tui per step (sensor offset plus heat lost in the idle condenser).
///   2. Element on: Tuo - Tui per step. The rise over step 1 is the element power divided by rho * c * flow.
///   3. Element off again at the first step: the offset once more, to see how much it drifted.
/// The result is a flow per PWM step (L/min) and the Tuo - Tui offset at full pump speed.
class FlowCalibrationRoutine : public RoutineController<FlowCalibrationState>
{
private:
  uint32_t phase_started_ms_ = 0;
  uint32_t routine_start_time_ms_ = 0;
  uint32_t last_sample_ms_ = 0;
  uint32_t zone_pumps_wait_started_ms_ = 0;
  uint32_t step_ = 0;

  float sample_sum_ = 0.0f;
  uint32_t sample_count_ = 0;
  float voltage_sum_ = 0.0f;
  uint32_t voltage_count_ = 0;

  float offset_dt_[FLOW_CAL_STEP_COUNT];
  float heater_dt_[FLOW_CAL_STEP_COUNT];
  float flow_lpm_[FLOW_CAL_STEP_COUNT];
  float final_offset_dt_ = NAN;
  float search_pwm_ = 0.0f;
  float min_pwm_found_ = NAN;
  std::string last_result_;

  // ── Outputs ────────────────────────────────────────────────────────────────

  void SetPwmDutyCycle(float duty_cycle_percent)
  {
    const float control_speed = ((duty_cycle_percent * 10.0f) * -1.0f) + 1000.0f;
    auto pump_call = id(pump_control_pwm_number).make_call();
    pump_call.set_value(control_speed);
    pump_call.perform();
  }

  void SetHeater(bool on)
  {
    if (id(backup_heater_relay).state != on)
    {
      ESP_LOGI("amber", "FLOW_CAL: backup element %s", on ? "on" : "off");
      if (on)
        id(backup_heater_relay).turn_on();
      else
        id(backup_heater_relay).turn_off();
    }
  }

  void StartPumps()
  {
    if (!id(pump_p0_relay_switch).state)
    {
      id(pump_p0_relay_switch).turn_on();
    }
    // The zone pumps run as in normal heating, so the flow matches the hydraulics the profile is used for.
    const bool valve_already_on_cv = id(three_way_valve_heat_cool_switch).state && !id(three_way_valve_dhw_switch).state;
    id(three_way_valve_dhw_switch).turn_off();
    id(three_way_valve_heat_cool_switch).turn_on();
    if (valve_already_on_cv)
    {
      StartZonePumps();
    }
    else
    {
      zone_pumps_wait_started_ms_ = App.get_loop_component_start_time();
    }
  }

  void StartZonePumps()
  {
    zone_pumps_wait_started_ms_ = 0;
    if (id(pump_p1_enabled).state && !id(pump_p1_relay_switch).state)
    {
      id(pump_p1_relay_switch).turn_on();
    }
    if (id(pump_p2_enabled).state && !id(pump_p2_relay_switch).state)
    {
      id(pump_p2_relay_switch).turn_on();
    }
  }

  void StartZonePumpsAfterValveSwitch()
  {
    if (zone_pumps_wait_started_ms_ == 0)
    {
      return;
    }
    if (App.get_loop_component_start_time() - zone_pumps_wait_started_ms_ >= THREE_WAY_VALVE_SWITCH_TIME_S * 1000UL)
    {
      StartZonePumps();
    }
  }

  void StopPumps()
  {
    zone_pumps_wait_started_ms_ = 0;
    SetPwmDutyCycle(0);
    id(pump_p0_relay_switch).turn_off();
    if (id(pump_p1_enabled).state)
    {
      id(pump_p1_relay_switch).turn_off();
    }
    if (id(pump_p2_enabled).state)
    {
      id(pump_p2_relay_switch).turn_off();
    }
  }

  // ── Phases and sampling ────────────────────────────────────────────────────

  void EnterPhase(FlowCalibrationState state)
  {
    phase_started_ms_ = App.get_loop_component_start_time();
    sample_sum_ = 0.0f;
    sample_count_ = 0;
    last_sample_ms_ = 0;
    SetNextState(state);
  }

  bool PhaseElapsed(uint32_t duration_s) const
  {
    return App.get_loop_component_start_time() - phase_started_ms_ >= duration_s * 1000UL;
  }

  void Sample()
  {
    const uint32_t now = App.get_loop_component_start_time();
    if (last_sample_ms_ != 0 && now - last_sample_ms_ < FLOW_CAL_SAMPLE_INTERVAL_S * 1000UL)
    {
      return;
    }
    last_sample_ms_ = now;
    const float tuo = id(outlet_temperature_tuo).state;
    const float tui = id(inlet_temperature_tui).state;
    if (std::isfinite(tuo) && std::isfinite(tui))
    {
      sample_sum_ += tuo - tui;
      sample_count_++;
    }
    const float voltage = id(voltage_outside_unit).state;
    if (std::isfinite(voltage) && voltage > 150.0f && voltage < 280.0f)
    {
      voltage_sum_ += voltage;
      voltage_count_++;
    }
  }

  float SampleAverage() const
  {
    if (sample_count_ < FLOW_CAL_MIN_SAMPLES)
    {
      return NAN;
    }
    return sample_sum_ / sample_count_;
  }

  /// Index of the next step from `from` on with a valid pump-only offset, or FLOW_CAL_STEP_COUNT when none is left.
  uint32_t NextHeaterStep(uint32_t from) const
  {
    for (uint32_t i = from; i < FLOW_CAL_STEP_COUNT; i++)
    {
      if (std::isfinite(offset_dt_[i]))
      {
        return i;
      }
    }
    return FLOW_CAL_STEP_COUNT;
  }

  bool SafetyAbortNeeded(std::string &reason) const
  {
    if (id(error_active).state)
    {
      reason = "foutmelding actief";
      return true;
    }
    const float tuo = id(outlet_temperature_tuo).state;
    if (std::isfinite(tuo) && tuo > FLOW_CAL_MAX_TUO_C)
    {
      char buf[48];
      snprintf(buf, sizeof(buf), "Tuo %.1f°C te hoog", tuo);
      reason = buf;
      return true;
    }
    return false;
  }

  // ── Results ────────────────────────────────────────────────────────────────

  void Finish()
  {
    SetHeater(false);
    StopPumps();

    const float power_w = BACKUP_HEATER_POWER_W;
    std::string text;
    uint32_t valid_steps = 0;
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      flow_lpm_[i] = NAN;
      const float rise = heater_dt_[i] - offset_dt_[i];
      if (std::isfinite(rise) && rise >= FLOW_CAL_MIN_HEATER_DELTA_T_K)
      {
        flow_lpm_[i] = power_w / (FLOW_CAL_W_PER_LPM_K * rise);
        valid_steps++;
      }
      ESP_LOGI("amber", "FLOW_CAL: PWM %.0f%%: dT pump only %.3f K, element on %.3f K, rise %.3f K -> %.2f L/min",
               FLOW_CAL_STEP_PWM[i], offset_dt_[i], heater_dt_[i], rise, flow_lpm_[i]);
      char buf[32];
      if (std::isfinite(flow_lpm_[i]))
        snprintf(buf, sizeof(buf), "%s%.0f%%: %.1f", i == 0 ? "" : " | ", FLOW_CAL_STEP_PWM[i], flow_lpm_[i]);
      else
        snprintf(buf, sizeof(buf), "%s%.0f%%: -", i == 0 ? "" : " | ", FLOW_CAL_STEP_PWM[i]);
      text += buf;
    }
    text += " L/min";
    const float pid_min_pwm = ApplyMinimumPwm();
    if (std::isfinite(min_pwm_found_))
    {
      char buf[64];
      snprintf(buf, sizeof(buf), "\nMin. PWM %.0f%% (P0 PID min. %.0f%%)", min_pwm_found_, pid_min_pwm);
      text += buf;
    }

    const float avg_voltage = voltage_count_ > 0 ? voltage_sum_ / voltage_count_ : NAN;
    ESP_LOGI("amber", "FLOW_CAL: offset Tuo-Tui at %.0f%%: start %.3f K, end %.3f K; element %.0f W; outdoor unit voltage avg %.1f V",
             FLOW_CAL_STEP_PWM[0], offset_dt_[0], final_offset_dt_, power_w, avg_voltage);

    if (valid_steps == 0)
    {
      last_result_ = "Mislukt: geen geldige stap";
      id(flow_cal_result_text).publish_state(last_result_);
      ESP_LOGW("amber", "FLOW_CAL: no valid step, keeping the previous calibration.");
      return;
    }

    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      id(flow_cal_flow_lpm)[i] = std::isfinite(flow_lpm_[i]) ? flow_lpm_[i] : 0.0f;
    }
    id(flow_cal_offset_k) = std::isfinite(offset_dt_[0]) ? offset_dt_[0] : 0.0f;
    id(flow_cal_offset_end_k) = std::isfinite(final_offset_dt_) ? final_offset_dt_ : NAN;
    id(flow_cal_tuo_tui_offset).publish_state(id(flow_cal_offset_k));
    last_result_ = text;
    id(flow_cal_result_text).publish_state(last_result_);
  }

  /// Publishes the minimum PWM found and writes it, plus a margin, to "Pomp P0 PID minimum PWM". Returns the value
  /// written, or NAN when no minimum was found.
  float ApplyMinimumPwm()
  {
    if (!std::isfinite(min_pwm_found_))
    {
      return NAN;
    }
    id(flow_cal_min_pwm_pct) = min_pwm_found_;
    id(flow_cal_min_pwm).publish_state(min_pwm_found_);
    const float max_pwm = id(pump_p0_pid_max_pwm).state;
    float target = std::ceil(min_pwm_found_ + FLOW_CAL_MIN_PWM_MARGIN_PCT);
    target = std::max(FLOW_CAL_MIN_PWM_SEARCH_START_PCT, std::min(std::isfinite(max_pwm) ? max_pwm : 100.0f, target));
    ESP_LOGI("amber", "FLOW_CAL: minimum PWM %.0f%%, Pomp P0 PID minimum PWM %.0f%% -> %.0f%%",
             min_pwm_found_, id(pump_p0_pid_min_pwm).state, target);
    id(pump_p0_pid_min_pwm).make_call().set_value(target).perform();
    return target;
  }

  void Abort(const std::string &reason)
  {
    ESP_LOGW("amber", "FLOW_CAL: aborted (%s)", reason.c_str());
    SetHeater(false);
    StopPumps();
    last_result_ = "Afgebroken: " + reason;
    id(flow_cal_result_text).publish_state(last_result_);
    requested_to_stop_ = false;
    routine_start_time_ms_ = 0;
    SetNextState(FlowCalibrationState::IDLE);
  }

  // ── RoutineController ──────────────────────────────────────────────────────

  const char* StateToString(FlowCalibrationState state) const override
  {
    switch (state)
    {
      case FlowCalibrationState::IDLE:                  return "Idle";
      case FlowCalibrationState::STARTING_PUMP:         return "Starting pump";
      case FlowCalibrationState::CIRCULATING:           return "Circulating";
      case FlowCalibrationState::MIN_PWM_SEARCH:        return "Minimum PWM search";
      case FlowCalibrationState::OFFSET_SETTLE:         return "Offset settle";
      case FlowCalibrationState::OFFSET_MEASURE:        return "Offset measure";
      case FlowCalibrationState::HEATER_SETTLE:         return "Element settle";
      case FlowCalibrationState::HEATER_MEASURE:        return "Element measure";
      case FlowCalibrationState::FINAL_SETTLE:          return "Final settle";
      case FlowCalibrationState::FINAL_MEASURE:         return "Final measure";
      case FlowCalibrationState::WAIT_FOR_STATE_SWITCH: return "Waiting";
      default:                                          return "Unknown";
    }
  }

  void PublishState(const char* state_text) override
  {
    id(state_machine_state_routine).publish_state(GetPhaseText());
  }

  const char* LogTag() const override
  {
    return "FLOW_CAL";
  }

public:
  FlowCalibrationRoutine()
    : RoutineController(FlowCalibrationState::IDLE, FlowCalibrationState::WAIT_FOR_STATE_SWITCH)
  {
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      offset_dt_[i] = NAN;
      heater_dt_[i] = NAN;
      flow_lpm_[i] = NAN;
    }
  }

  std::string GetPhaseText() const
  {
    char buf[64];
    const float pwm = FLOW_CAL_STEP_PWM[step_ < FLOW_CAL_STEP_COUNT ? step_ : 0];
    switch (state_)
    {
      case FlowCalibrationState::IDLE:
        return "Inactief";
      case FlowCalibrationState::STARTING_PUMP:
        return "Flowkalibratie: pomp starten...";
      case FlowCalibrationState::CIRCULATING:
        return "Flowkalibratie: rondpompen";
      case FlowCalibrationState::MIN_PWM_SEARCH:
        snprintf(buf, sizeof(buf), "Flowkalibratie: minimum PWM %.0f%%", search_pwm_);
        return std::string(buf);
      case FlowCalibrationState::OFFSET_SETTLE:
      case FlowCalibrationState::OFFSET_MEASURE:
        snprintf(buf, sizeof(buf), "Flowkalibratie: offset %.0f%% (%u/%u)", pwm, (unsigned) step_ + 1, (unsigned) FLOW_CAL_STEP_COUNT);
        return std::string(buf);
      case FlowCalibrationState::HEATER_SETTLE:
      case FlowCalibrationState::HEATER_MEASURE:
        snprintf(buf, sizeof(buf), "Flowkalibratie: element %.0f%% (%u/%u)", pwm, (unsigned) step_ + 1, (unsigned) FLOW_CAL_STEP_COUNT);
        return std::string(buf);
      case FlowCalibrationState::FINAL_SETTLE:
      case FlowCalibrationState::FINAL_MEASURE:
        return "Flowkalibratie: eindcontrole offset";
      default:
        return "Flowkalibratie";
    }
  }

  static uint32_t GetTotalDurationS()
  {
    return FLOW_CAL_CIRCULATION_S + FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S +
           FLOW_CAL_STEP_COUNT * (FLOW_CAL_OFFSET_SETTLE_S + FLOW_CAL_OFFSET_MEASURE_S) +
           FLOW_CAL_STEP_COUNT * (FLOW_CAL_HEATER_SETTLE_S + FLOW_CAL_HEATER_MEASURE_S) +
           FLOW_CAL_FINAL_SETTLE_S + FLOW_CAL_FINAL_MEASURE_S;
  }

  uint32_t GetRemainingSeconds() const
  {
    if (IsIdle() || routine_start_time_ms_ == 0) return 0;
    const uint32_t elapsed = (App.get_loop_component_start_time() - routine_start_time_ms_) / 1000UL;
    const uint32_t total = GetTotalDurationS();
    return elapsed >= total ? 0 : total - elapsed;
  }

  int GetProgressPercent() const
  {
    if (IsIdle() || routine_start_time_ms_ == 0) return 0;
    const uint32_t elapsed = (App.get_loop_component_start_time() - routine_start_time_ms_) / 1000UL;
    const int pct = (int) (elapsed * 100UL / GetTotalDurationS());
    return pct > 100 ? 100 : pct;
  }

  void Start()
  {
    if (!IsIdle()) return;
    StartRoutine();
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      offset_dt_[i] = NAN;
      heater_dt_[i] = NAN;
      flow_lpm_[i] = NAN;
    }
    final_offset_dt_ = NAN;
    min_pwm_found_ = NAN;
    search_pwm_ = 0.0f;
    voltage_sum_ = 0.0f;
    voltage_count_ = 0;
    step_ = 0;
    routine_start_time_ms_ = App.get_loop_component_start_time();
    ESP_LOGI("amber", "FLOW_CAL: starting (about %lu min, element %.0f W)",
             (unsigned long) (GetTotalDurationS() / 60), BACKUP_HEATER_POWER_W);
    SetHeater(false);
    StartPumps();
    SetPwmDutyCycle(FLOW_CAL_STEP_PWM[0]);
    EnterPhase(FlowCalibrationState::STARTING_PUMP);
  }

  void Stop()
  {
    if (IsIdle()) return;
    ESP_LOGI("amber", "FLOW_CAL: stopping routine");
    SetHeater(false);
    StopPumps();
    requested_to_stop_ = false;
    routine_start_time_ms_ = 0;
    SetNextState(FlowCalibrationState::IDLE);
  }

  void UpdateStateMachine() override
  {
    if (IsIdle())
    {
      return;
    }
    if (requested_to_stop_)
    {
      Stop();
      return;
    }

    StartZonePumpsAfterValveSwitch();

    std::string reason;
    if (SafetyAbortNeeded(reason))
    {
      Abort(reason);
      return;
    }

    // The element may only run with confirmed flow.
    const bool flow = id(internal_pump_active).state;
    if (id(backup_heater_relay).state && !flow)
    {
      SetHeater(false);
      ESP_LOGW("amber", "FLOW_CAL: flow switch lost at PWM %.0f%% with the element on, element off.", FLOW_CAL_STEP_PWM[step_]);
      for (uint32_t i = step_; i < FLOW_CAL_STEP_COUNT; i++)
      {
        heater_dt_[i] = NAN;
      }
      SetPwmDutyCycle(FLOW_CAL_STEP_PWM[0]);
      EnterPhase(FlowCalibrationState::FINAL_SETTLE);
      return;
    }

    switch (state_)
    {
      case FlowCalibrationState::STARTING_PUMP:
      {
        if (flow)
        {
          EnterPhase(FlowCalibrationState::CIRCULATING);
        }
        else if (PhaseElapsed(FLOW_CAL_PUMP_START_TIMEOUT_S))
        {
          Abort("geen flow");
        }
        break;
      }

      case FlowCalibrationState::CIRCULATING:
      {
        if (PhaseElapsed(FLOW_CAL_CIRCULATION_S))
        {
          search_pwm_ = FLOW_CAL_MIN_PWM_SEARCH_START_PCT;
          SetPwmDutyCycle(search_pwm_);
          EnterPhase(FlowCalibrationState::MIN_PWM_SEARCH);
        }
        break;
      }

      case FlowCalibrationState::MIN_PWM_SEARCH:
      {
        // Pump only: raise the PWM until the flow switch reports flow. That is the lowest speed the pump can run
        // at with the flow switch made.
        const bool first_step = search_pwm_ <= FLOW_CAL_MIN_PWM_SEARCH_START_PCT;
        if (!PhaseElapsed(first_step ? FLOW_CAL_MIN_PWM_FIRST_STEP_S : FLOW_CAL_MIN_PWM_STEP_S))
        {
          break;
        }
        if (flow)
        {
          min_pwm_found_ = search_pwm_;
          ESP_LOGI("amber", "FLOW_CAL: flow switch made at PWM %.0f%%", min_pwm_found_);
        }
        else if (search_pwm_ + FLOW_CAL_MIN_PWM_SEARCH_STEP_PCT <= FLOW_CAL_MIN_PWM_SEARCH_END_PCT)
        {
          search_pwm_ += FLOW_CAL_MIN_PWM_SEARCH_STEP_PCT;
          SetPwmDutyCycle(search_pwm_);
          EnterPhase(FlowCalibrationState::MIN_PWM_SEARCH);
          break;
        }
        else
        {
          ESP_LOGW("amber", "FLOW_CAL: no flow switch up to PWM %.0f%%, minimum PWM unknown", search_pwm_);
        }
        step_ = 0;
        SetPwmDutyCycle(FLOW_CAL_STEP_PWM[step_]);
        EnterPhase(FlowCalibrationState::OFFSET_SETTLE);
        break;
      }

      case FlowCalibrationState::OFFSET_SETTLE:
      {
        if (PhaseElapsed(FLOW_CAL_OFFSET_SETTLE_S))
        {
          EnterPhase(FlowCalibrationState::OFFSET_MEASURE);
        }
        break;
      }

      case FlowCalibrationState::OFFSET_MEASURE:
      {
        if (flow)
        {
          Sample();
        }
        if (!PhaseElapsed(FLOW_CAL_OFFSET_MEASURE_S))
        {
          break;
        }
        // A step without flow gets no offset, so the element never runs at that pump speed.
        offset_dt_[step_] = flow ? SampleAverage() : NAN;
        ESP_LOGI("amber", "FLOW_CAL: PWM %.0f%% pump only: Tuo-Tui %.3f K (%u samples)",
                 FLOW_CAL_STEP_PWM[step_], offset_dt_[step_], (unsigned) sample_count_);
        // Steps below the minimum PWM have no flow: skip them.
        while (step_ + 1 < FLOW_CAL_STEP_COUNT && std::isfinite(min_pwm_found_) &&
               FLOW_CAL_STEP_PWM[step_ + 1] < min_pwm_found_)
        {
          step_++;
          offset_dt_[step_] = NAN;
          ESP_LOGI("amber", "FLOW_CAL: PWM %.0f%% below the minimum PWM, skipped", FLOW_CAL_STEP_PWM[step_]);
        }
        if (step_ + 1 < FLOW_CAL_STEP_COUNT)
        {
          step_++;
          SetPwmDutyCycle(FLOW_CAL_STEP_PWM[step_]);
          EnterPhase(FlowCalibrationState::OFFSET_SETTLE);
          break;
        }
        step_ = NextHeaterStep(0);
        if (step_ >= FLOW_CAL_STEP_COUNT)
        {
          Abort("geen flow");
          break;
        }
        SetPwmDutyCycle(FLOW_CAL_STEP_PWM[step_]);
        EnterPhase(FlowCalibrationState::HEATER_SETTLE);
        break;
      }

      case FlowCalibrationState::HEATER_SETTLE:
      {
        // Only switch the element on once the pump runs at this step's speed with flow.
        SetHeater(flow);
        if (PhaseElapsed(FLOW_CAL_HEATER_SETTLE_S))
        {
          EnterPhase(FlowCalibrationState::HEATER_MEASURE);
        }
        break;
      }

      case FlowCalibrationState::HEATER_MEASURE:
      {
        Sample();
        if (!PhaseElapsed(FLOW_CAL_HEATER_MEASURE_S))
        {
          break;
        }
        heater_dt_[step_] = SampleAverage();
        ESP_LOGI("amber", "FLOW_CAL: PWM %.0f%% element on: Tuo-Tui %.3f K (%u samples)",
                 FLOW_CAL_STEP_PWM[step_], heater_dt_[step_], (unsigned) sample_count_);
        const uint32_t next = NextHeaterStep(step_ + 1);
        if (next < FLOW_CAL_STEP_COUNT)
        {
          step_ = next;
          SetPwmDutyCycle(FLOW_CAL_STEP_PWM[step_]);
          EnterPhase(FlowCalibrationState::HEATER_SETTLE);
          break;
        }
        SetHeater(false);
        step_ = 0;
        SetPwmDutyCycle(FLOW_CAL_STEP_PWM[0]);
        EnterPhase(FlowCalibrationState::FINAL_SETTLE);
        break;
      }

      case FlowCalibrationState::FINAL_SETTLE:
      {
        SetHeater(false);
        step_ = 0;
        if (PhaseElapsed(FLOW_CAL_FINAL_SETTLE_S))
        {
          EnterPhase(FlowCalibrationState::FINAL_MEASURE);
        }
        break;
      }

      case FlowCalibrationState::FINAL_MEASURE:
      {
        if (flow)
        {
          Sample();
        }
        if (!PhaseElapsed(FLOW_CAL_FINAL_MEASURE_S))
        {
          break;
        }
        final_offset_dt_ = SampleAverage();
        Finish();
        routine_start_time_ms_ = 0;
        SetNextState(FlowCalibrationState::IDLE);
        break;
      }

      default:
        break;
    }
  }
};

/// @brief True when a flow calibration stored at least one valid step.
inline bool FlowCalibrationAvailable()
{
  for (float flow : id(flow_cal_flow_lpm))
  {
    if (flow > 0.0f) return true;
  }
  return false;
}

/// @brief Flow (L/min) at a pump P0 PWM (%) from the stored flow calibration, interpolated between the measured
/// steps. Above the highest step it returns that step's flow; below the lowest valid step, or without a
/// calibration, NAN. Steps stored as 0 had no valid measurement.
inline float FlowCalibrationFlowAtPwm(float pwm)
{
  if (!std::isfinite(pwm))
  {
    return NAN;
  }
  const auto &flow = id(flow_cal_flow_lpm);
  float upper_pwm = NAN, upper_flow = NAN;
  // FLOW_CAL_STEP_PWM is in descending order.
  for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
  {
    if (!(flow[i] > 0.0f))
    {
      continue;
    }
    const float step_pwm = FLOW_CAL_STEP_PWM[i];
    if (pwm >= step_pwm)
    {
      if (!std::isfinite(upper_pwm))
      {
        return flow[i];
      }
      const float fraction = (pwm - step_pwm) / (upper_pwm - step_pwm);
      return flow[i] + fraction * (upper_flow - flow[i]);
    }
    upper_pwm = step_pwm;
    upper_flow = flow[i];
  }
  return NAN;
}

/// @brief Selected flow source ("Debietbron"), FLOW_SOURCE_NONE when unset.
inline uint8_t FlowSourceIndex()
{
  return (uint8_t) id(flow_source_select).active_index().value_or(FLOW_SOURCE_NONE);
}

/// @brief True when a usable flow source is selected, so thermal power and COP can be calculated. The pump curve
/// only counts once a flow calibration has run; until then it behaves like "Geen".
inline bool FlowSourceEnabled()
{
  const uint8_t source = FlowSourceIndex();
  if (source == FLOW_SOURCE_PUMP_CURVE) return FlowCalibrationAvailable();
  return source != FLOW_SOURCE_NONE;
}

/// @brief Flow (L/min) from the selected source. 0 with the pump off for the pump based sources, NAN when unknown.
inline float ActiveFlowLpm()
{
  switch (FlowSourceIndex())
  {
    case FLOW_SOURCE_GPIO:
      return id(water_flow_rate).state;
    case FLOW_SOURCE_PUMP_CURVE:
      if (!FlowCalibrationAvailable()) return NAN;
      if (!id(internal_pump_active).state) return 0.0f;
      return FlowCalibrationFlowAtPwm(id(pump_p0_current_pwm_sensor).state);
    case FLOW_SOURCE_PUMP_FEEDBACK:
      if (!id(internal_pump_active).state) return 0.0f;
      return id(experimental_flow_medium_low).state;
    default:
      return NAN;
  }
}
