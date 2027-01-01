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

/// @brief "Pomp P0 PID minimum PWM" for a minimum pump PWM found by the flow calibration: the minimum plus a margin.
/// Not limited by the PID maximum: a minimum below confirmed flow would let the pump start without flow. When it
/// ends up above the maximum, the pump controller's existing fallback for minimum > maximum applies.
inline float FlowCalibrationPidMinPwm(float min_pwm)
{
  const float target = std::ceil(min_pwm + FLOW_CAL_MIN_PWM_MARGIN_PCT);
  return std::max(FLOW_CAL_PID_MIN_PWM_FLOOR_PCT, std::min(100.0f, target));
}

/// @brief Where the calibration gets the power of the backup element from. Set by builds that let the user choose
/// (flow_calibration_power.h); without it the fixed BACKUP_HEATER_POWER_W is used.
struct FlowCalibrationPowerSource
{
  /// Entered power of the element in W. Also used when a measurement fails.
  float (*manual)();
  /// Called at the start of a run. True when the power is measured; the source then stays the same for the whole run.
  bool (*start)();
  /// Power measured now in W, NAN without a current value. May include other loads (see MeasuredElementPower).
  float (*read)();
};
inline const FlowCalibrationPowerSource *flow_cal_power_source = nullptr;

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
  COOLDOWN,
  WAIT_FOR_STATE_SWITCH,
};

/// @brief Flow calibration routine (maintenance mode only).
///
/// The backup element sits between Tui and Tuo. With the compressor off, the pump runs a fixed set of PWM steps:
///   1. Pump only: Tuo - Tui per step (sensor offset plus heat lost in the idle condenser).
///   2. Element on: Tuo - Tui per step. The rise over step 1 is the element power divided by rho * c * flow.
///   3. Element off, the pump runs on for a short while to carry the element's heat away.
/// The element power is entered or measured. Measured, it is also the rise over the pump-only step, so the pump and
/// other constant loads on the same meter do not count.
/// The result is a flow per PWM step (L/min).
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
  // Measured power per step (W), pump only and with the element on; NAN when the power is not measured.
  float offset_power_w_[FLOW_CAL_STEP_COUNT];
  float heater_power_w_[FLOW_CAL_STEP_COUNT];
  float power_sum_ = 0.0f;
  uint32_t power_count_ = 0;
  bool power_measured_ = false;
  float search_pwm_ = 0.0f;
  uint32_t search_started_ms_ = 0;
  uint32_t no_flow_since_ms_ = 0;
  bool heater_interrupted_ = false;
  bool user_stop_cooldown_ = false;
  float min_pwm_found_ = NAN;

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
    SetMixingValves(true);
    if (valve_already_on_cv)
    {
      StartZonePumps();
    }
    else
    {
      zone_pumps_wait_started_ms_ = App.get_loop_component_start_time();
    }
  }

  /// Mixing valves (zone 1/2, when enabled) fully open during the calibration, as in heating with one zone
  /// asking for heat; back to their minimum position afterwards. Maintenance mode does not drive them otherwise.
  void SetMixingValves(bool open)
  {
    if (id(mixing_valve_zone1_enabled).state)
    {
      const float value = std::round(open ? id(mixing_valve_zone1_max_position).state : id(mixing_valve_zone1_min_position).state);
      id(mixing_valve_zone1_output).make_call().set_value(value).perform();
    }
    if (id(mixing_valve_zone2_enabled).state)
    {
      const float value = std::round(open ? id(mixing_valve_zone2_max_position).state : id(mixing_valve_zone2_min_position).state);
      id(mixing_valve_zone2_output).make_call().set_value(value).perform();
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
    SetMixingValves(false);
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
    power_sum_ = 0.0f;
    power_count_ = 0;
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
    const float power = power_measured_ ? flow_cal_power_source->read() : NAN;
    if (std::isfinite(power))
    {
      power_sum_ += power;
      power_count_++;
    }
  }

  float PowerAverage() const
  {
    return power_count_ < FLOW_CAL_MIN_SAMPLES ? NAN : power_sum_ / power_count_;
  }

  static float ManualPower()
  {
    return flow_cal_power_source != nullptr ? flow_cal_power_source->manual() : BACKUP_HEATER_POWER_W;
  }

  /// Measured power of the element at a step: the rise over the pump-only step. NAN without a usable measurement.
  float MeasuredElementPower(uint32_t step) const
  {
    const float power = heater_power_w_[step] - offset_power_w_[step];
    return std::isfinite(power) && power >= FLOW_CAL_MIN_ELEMENT_POWER_W ? power : NAN;
  }

  void ClearSteps()
  {
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      offset_dt_[i] = NAN;
      heater_dt_[i] = NAN;
      flow_lpm_[i] = NAN;
      offset_power_w_[i] = NAN;
      heater_power_w_[i] = NAN;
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
      snprintf(buf, sizeof(buf), "Tuo %.1f°C > %.0f°C", tuo, FLOW_CAL_MAX_TUO_C);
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

    // A step without a usable power measurement uses the average of the other steps, or else the entered power.
    float measured_sum = 0.0f;
    uint32_t measured_steps = 0;
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      const float measured = MeasuredElementPower(i);
      if (std::isfinite(measured))
      {
        measured_sum += measured;
        measured_steps++;
      }
    }
    const float power_w = measured_steps > 0 ? measured_sum / measured_steps : ManualPower();
    uint32_t valid_steps = 0;
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      flow_lpm_[i] = NAN;
      const float rise = heater_dt_[i] - offset_dt_[i];
      if (std::isfinite(rise) && rise >= FLOW_CAL_MIN_HEATER_DELTA_T_K)
      {
        const float measured = MeasuredElementPower(i);
        flow_lpm_[i] = (std::isfinite(measured) ? measured : power_w) / (FLOW_CAL_W_PER_LPM_K * rise);
        valid_steps++;
      }
      ESP_LOGI("amber", "FLOW_CAL: PWM %.0f%%: dT pump only %.3f K, element on %.3f K, rise %.3f K -> %.2f L/min",
               FLOW_CAL_STEP_PWM[i], offset_dt_[i], heater_dt_[i], rise, flow_lpm_[i]);
    }
    ApplyMinimumPwm();

    const float avg_voltage = voltage_count_ > 0 ? voltage_sum_ / voltage_count_ : NAN;
    ESP_LOGI("amber", "FLOW_CAL: element %.0f W (%u steps measured); outdoor unit voltage avg %.1f V", power_w,
             (unsigned) measured_steps, avg_voltage);

    if (valid_steps == 0)
    {
      id(flow_cal_last_error) = "Mislukt: geen geldige stap";
      ESP_LOGW("amber", "FLOW_CAL: no valid step, keeping the previous calibration.");
      id(flow_cal_save_script).execute();
      return;
    }

    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      id(flow_cal_flow_lpm)[i] = std::isfinite(flow_lpm_[i]) ? flow_lpm_[i] : 0.0f;
    }
    id(flow_cal_element_power_w) = power_w;
    if (power_measured_ && measured_steps == 0)
    {
      id(flow_cal_last_error) = "Elementvermogen niet gemeten: handmatige waarde gebruikt";
      ESP_LOGW("amber", "FLOW_CAL: no usable power measurement of the element, used the entered %.0f W", power_w);
    }
    else
    {
      id(flow_cal_last_error) = "";
    }
    id(flow_cal_save_script).execute();
  }

  /// Stores the minimum PWM found and writes it, plus a margin, to "Pomp P0 PID minimum PWM".
  void ApplyMinimumPwm()
  {
    if (!std::isfinite(min_pwm_found_))
    {
      return;
    }
    id(flow_cal_min_pwm_pct) = min_pwm_found_;
    const float target = FlowCalibrationPidMinPwm(min_pwm_found_);
    const float max_pwm = id(pump_p0_pid_max_pwm).state;
    if (std::isfinite(max_pwm) && target > max_pwm)
    {
      ESP_LOGW("amber", "FLOW_CAL: minimum PWM %.0f%% is above Pomp P0 PID maximum PWM %.0f%%, raise the maximum",
               target, max_pwm);
    }
    ESP_LOGI("amber", "FLOW_CAL: minimum PWM %.0f%%, Pomp P0 PID minimum PWM %.0f%% -> %.0f%%",
             min_pwm_found_, id(pump_p0_pid_min_pwm).state, target);
    id(pump_p0_pid_min_pwm).make_call().set_value(target).perform();
  }

  void Abort(const std::string &reason)
  {
    ESP_LOGW("amber", "FLOW_CAL: aborted (%s)", reason.c_str());
    SetHeater(false);
    StopPumps();
    id(flow_cal_last_error) = "Afgebroken: " + reason;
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
      case FlowCalibrationState::COOLDOWN:              return "Cooldown";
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
    ClearSteps();
  }

  /// Phase for the status line. `tr` translates the text templates for the display; without it the text is Dutch,
  /// as published to Home Assistant.
  std::string GetPhaseText(const char *(*tr)(const char *) = nullptr) const
  {
    auto t = [tr](const char *text) { return tr != nullptr ? tr(text) : text; };
    char buf[64];
    const float pwm = FLOW_CAL_STEP_PWM[step_ < FLOW_CAL_STEP_COUNT ? step_ : 0];
    switch (state_)
    {
      case FlowCalibrationState::IDLE:
        return t("Inactief");
      case FlowCalibrationState::STARTING_PUMP:
        return t("Flowkalibratie: pomp starten...");
      case FlowCalibrationState::CIRCULATING:
        return t("Flowkalibratie: rondpompen");
      case FlowCalibrationState::MIN_PWM_SEARCH:
        snprintf(buf, sizeof(buf), t("Flowkalibratie: minimum PWM %.0f%%"), search_pwm_);
        return std::string(buf);
      case FlowCalibrationState::OFFSET_SETTLE:
      case FlowCalibrationState::OFFSET_MEASURE:
        snprintf(buf, sizeof(buf), t("Flowkalibratie: offset %.0f%% (%u/%u)"), pwm, (unsigned) step_ + 1, (unsigned) FLOW_CAL_STEP_COUNT);
        return std::string(buf);
      case FlowCalibrationState::HEATER_SETTLE:
      case FlowCalibrationState::HEATER_MEASURE:
        snprintf(buf, sizeof(buf), t("Flowkalibratie: element %.0f%% (%u/%u)"), pwm, (unsigned) step_ + 1, (unsigned) FLOW_CAL_STEP_COUNT);
        return std::string(buf);
      case FlowCalibrationState::COOLDOWN:
        return t("Flowkalibratie: pomp nadraaien");
      default:
        return t("Flowkalibratie");
    }
  }

  static uint32_t GetTotalDurationS()
  {
    return FLOW_CAL_CIRCULATION_S + FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S +
           FLOW_CAL_STEP_COUNT * (FLOW_CAL_OFFSET_SETTLE_S + FLOW_CAL_OFFSET_MEASURE_S) +
           FLOW_CAL_STEP_COUNT * (FLOW_CAL_HEATER_SETTLE_S + FLOW_CAL_HEATER_MEASURE_S) +
           FLOW_CAL_COOLDOWN_S;
  }

  /// Number of PWM steps from `from` on that will run: all of them while the minimum PWM is still unknown, otherwise
  /// the steps at or above it.
  uint32_t StepsExpected(uint32_t from) const
  {
    uint32_t count = 0;
    for (uint32_t i = from; i < FLOW_CAL_STEP_COUNT; i++)
    {
      if (!std::isfinite(min_pwm_found_) || FLOW_CAL_STEP_PWM[i] >= min_pwm_found_)
        count++;
    }
    return count;
  }

  /// Heater steps still to run after the current one, from the pump-only results so far.
  uint32_t HeaterStepsAfter(uint32_t from) const
  {
    uint32_t count = 0;
    for (uint32_t i = from; i < FLOW_CAL_STEP_COUNT; i++)
    {
      if (std::isfinite(offset_dt_[i]))
        count++;
    }
    return count;
  }

  /// Time left, from the phase the routine is in and the steps that are still to come. Phases that wait for
  /// something (pump start, minimum PWM search) use their expected duration.
  uint32_t GetRemainingSeconds() const
  {
    if (IsIdle() || routine_start_time_ms_ == 0) return 0;
    const uint32_t now = App.get_loop_component_start_time();
    const uint32_t in_phase = (now - phase_started_ms_) / 1000UL;
    auto left = [in_phase](uint32_t duration) -> uint32_t { return duration > in_phase ? duration - in_phase : 0U; };
    const uint32_t offset_step = FLOW_CAL_OFFSET_SETTLE_S + FLOW_CAL_OFFSET_MEASURE_S;
    const uint32_t heater_step = FLOW_CAL_HEATER_SETTLE_S + FLOW_CAL_HEATER_MEASURE_S;
    const uint32_t all_steps = StepsExpected(0) * (offset_step + heater_step) + FLOW_CAL_COOLDOWN_S;
    switch (state_)
    {
      case FlowCalibrationState::STARTING_PUMP:
        return FLOW_CAL_CIRCULATION_S + FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S + all_steps;
      case FlowCalibrationState::CIRCULATING:
        return left(FLOW_CAL_CIRCULATION_S) + FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S + all_steps;
      case FlowCalibrationState::MIN_PWM_SEARCH:
      {
        const uint32_t searching = (now - search_started_ms_) / 1000UL;
        const uint32_t search_left = FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S > searching ? FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S - searching : 0U;
        const bool first_step = search_pwm_ <= FLOW_CAL_MIN_PWM_SEARCH_START_PCT;
        return std::max(search_left, left(first_step ? FLOW_CAL_MIN_PWM_FIRST_STEP_S : FLOW_CAL_MIN_PWM_STEP_S)) + all_steps;
      }
      case FlowCalibrationState::OFFSET_SETTLE:
      case FlowCalibrationState::OFFSET_MEASURE:
      {
        const uint32_t this_step = state_ == FlowCalibrationState::OFFSET_SETTLE
                                     ? left(FLOW_CAL_OFFSET_SETTLE_S) + FLOW_CAL_OFFSET_MEASURE_S
                                     : left(FLOW_CAL_OFFSET_MEASURE_S);
        return this_step + StepsExpected(step_ + 1) * offset_step + StepsExpected(0) * heater_step + FLOW_CAL_COOLDOWN_S;
      }
      case FlowCalibrationState::HEATER_SETTLE:
      case FlowCalibrationState::HEATER_MEASURE:
      {
        const uint32_t this_step = state_ == FlowCalibrationState::HEATER_SETTLE
                                     ? left(FLOW_CAL_HEATER_SETTLE_S) + FLOW_CAL_HEATER_MEASURE_S
                                     : left(FLOW_CAL_HEATER_MEASURE_S);
        return this_step + HeaterStepsAfter(step_ + 1) * heater_step + FLOW_CAL_COOLDOWN_S;
      }
      case FlowCalibrationState::COOLDOWN:
        return left(FLOW_CAL_COOLDOWN_S);
      default:
        return 0;
    }
  }

  int GetProgressPercent() const
  {
    if (IsIdle() || routine_start_time_ms_ == 0) return 0;
    const uint32_t elapsed = (App.get_loop_component_start_time() - routine_start_time_ms_) / 1000UL;
    const uint32_t total = elapsed + GetRemainingSeconds();
    if (total == 0) return 100;
    const int pct = (int) (elapsed * 100UL / total);
    return pct > 100 ? 100 : pct;
  }

  void Start()
  {
    if (!IsIdle()) return;
    StartRoutine();
    id(flow_cal_last_error) = "";
    ClearSteps();
    power_measured_ = flow_cal_power_source != nullptr && flow_cal_power_source->start();
    min_pwm_found_ = NAN;
    search_pwm_ = 0.0f;
    no_flow_since_ms_ = 0;
    heater_interrupted_ = false;
    user_stop_cooldown_ = false;
    voltage_sum_ = 0.0f;
    voltage_count_ = 0;
    step_ = 0;
    routine_start_time_ms_ = App.get_loop_component_start_time();
    ESP_LOGI("amber", "FLOW_CAL: starting (about %lu min, element %s, entered %.0f W)",
             (unsigned long) (GetTotalDurationS() / 60), power_measured_ ? "measured" : "not measured", ManualPower());
    SetHeater(false);
    StartPumps();
    SetPwmDutyCycle(FLOW_CAL_STEP_PWM[0]);
    EnterPhase(FlowCalibrationState::STARTING_PUMP);
  }

  /// Stops at once (element and pumps off). For OTA updates and leaving maintenance mode.
  void Stop()
  {
    if (IsIdle()) return;
    ESP_LOGI("amber", "FLOW_CAL: stopping routine");
    SetHeater(false);
    StopPumps();
    requested_to_stop_ = false;
    user_stop_cooldown_ = false;
    routine_start_time_ms_ = 0;
    SetNextState(FlowCalibrationState::IDLE);
  }

  /// Stop button. After the element was on the pump first runs on to carry the heat out of the element (no result
  /// is stored); a second press stops at once. During the normal run-on the measurement is complete, so it is stored.
  void StopByUser()
  {
    if (IsIdle()) return;
    if (state_ == FlowCalibrationState::COOLDOWN)
    {
      if (user_stop_cooldown_)
      {
        Stop();
        return;
      }
      ESP_LOGI("amber", "FLOW_CAL: stopped during the pump run-on, storing the result");
      Finish();
      routine_start_time_ms_ = 0;
      SetNextState(FlowCalibrationState::IDLE);
      return;
    }
    const bool element_was_on = id(backup_heater_relay).state || state_ == FlowCalibrationState::HEATER_SETTLE ||
                                state_ == FlowCalibrationState::HEATER_MEASURE;
    if (!element_was_on || !id(internal_pump_active).state)
    {
      Stop();
      return;
    }
    ESP_LOGI("amber", "FLOW_CAL: stopped by the user, element off, pump runs on for %u s", (unsigned) FLOW_CAL_COOLDOWN_S);
    SetHeater(false);
    user_stop_cooldown_ = true;
    step_ = 0;
    SetPwmDutyCycle(FLOW_CAL_STEP_PWM[0]);
    EnterPhase(FlowCalibrationState::COOLDOWN);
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
      EnterPhase(FlowCalibrationState::COOLDOWN);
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
          search_started_ms_ = App.get_loop_component_start_time();
          SetPwmDutyCycle(search_pwm_);
          EnterPhase(FlowCalibrationState::MIN_PWM_SEARCH);
        }
        break;
      }

      case FlowCalibrationState::MIN_PWM_SEARCH:
      {
        // Pump only: raise the PWM until the flow switch reports flow. That is the lowest speed the pump can run
        // at with the flow switch made.
        // Coming from full speed the first step waits a bit longer, so the flow switch can drop out.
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
        offset_power_w_[step_] = PowerAverage();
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
        // Only switch the element on once the pump runs at this step's speed with flow, and only count the settling
        // time with the element on. Without flow for too long the routine stops.
        const uint32_t now = App.get_loop_component_start_time();
        if (!flow)
        {
          SetHeater(false);
          if (no_flow_since_ms_ == 0)
          {
            no_flow_since_ms_ = now == 0 ? 1 : now;
          }
          else if (now - no_flow_since_ms_ >= FLOW_CAL_PUMP_START_TIMEOUT_S * 1000UL)
          {
            Abort("geen flow");
            break;
          }
          phase_started_ms_ = now;
          break;
        }
        no_flow_since_ms_ = 0;
        SetHeater(true);
        if (PhaseElapsed(FLOW_CAL_HEATER_SETTLE_S))
        {
          heater_interrupted_ = false;
          EnterPhase(FlowCalibrationState::HEATER_MEASURE);
        }
        break;
      }

      case FlowCalibrationState::HEATER_MEASURE:
      {
        // The element must stay on for the whole measurement (it can also be switched by hand in maintenance mode).
        if (!id(backup_heater_relay).state)
        {
          heater_interrupted_ = true;
        }
        Sample();
        if (!PhaseElapsed(FLOW_CAL_HEATER_MEASURE_S))
        {
          break;
        }
        heater_dt_[step_] = heater_interrupted_ ? NAN : SampleAverage();
        heater_power_w_[step_] = heater_interrupted_ ? NAN : PowerAverage();
        if (heater_interrupted_)
        {
          ESP_LOGW("amber", "FLOW_CAL: PWM %.0f%%: the element was off during the measurement, step discarded",
                   FLOW_CAL_STEP_PWM[step_]);
        }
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
        EnterPhase(FlowCalibrationState::COOLDOWN);
        break;
      }

      case FlowCalibrationState::COOLDOWN:
      {
        SetHeater(false);
        step_ = 0;
        if (!PhaseElapsed(FLOW_CAL_COOLDOWN_S))
        {
          break;
        }
        if (user_stop_cooldown_)
        {
          Stop();
          break;
        }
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

/// @brief Result of the last flow calibration for the service screen: an error of the last run, and the stored
/// flow per step and minimum PWM. "-" when there is nothing to show. `tr` translates the error for the display: the
/// whole text, or else the part before ": " (details such as a temperature stay as they are).
inline std::string FlowCalibrationResultText(const char *(*tr)(const char *) = nullptr)
{
  std::string text = id(flow_cal_last_error);
  if (tr != nullptr && !text.empty())
  {
    const char *full = tr(text.c_str());
    if (full != text.c_str())
    {
      text = full;
    }
    else
    {
      const size_t colon = text.find(": ");
      if (colon != std::string::npos)
        text = std::string(tr(text.substr(0, colon).c_str())) + text.substr(colon);
    }
  }
  if (FlowCalibrationAvailable())
  {
    if (!text.empty()) text += "\n";
    const auto &flow = id(flow_cal_flow_lpm);
    for (uint32_t i = 0; i < FLOW_CAL_STEP_COUNT; i++)
    {
      char buf[32];
      if (flow[i] > 0.0f)
        snprintf(buf, sizeof(buf), "%s%.0f%%: %.1f", i == 0 ? "" : " | ", FLOW_CAL_STEP_PWM[i], flow[i]);
      else
        snprintf(buf, sizeof(buf), "%s%.0f%%: -", i == 0 ? "" : " | ", FLOW_CAL_STEP_PWM[i]);
      text += buf;
    }
    text += " L/min";
  }
  const float min_pwm = id(flow_cal_min_pwm_pct);
  if (std::isfinite(min_pwm))
  {
    char buf[64];
    snprintf(buf, sizeof(buf), "%sMin. PWM %.0f%% (P0 PID min. %.0f%%)", text.empty() ? "" : "\n", min_pwm,
             FlowCalibrationPidMinPwm(min_pwm));
    text += buf;
  }
  // Power of the element the flow was calculated with.
  const float element_power = id(flow_cal_element_power_w);
  if (FlowCalibrationAvailable() && element_power > 0.0f)
  {
    char buf[40];
    snprintf(buf, sizeof(buf), "%s%s %.0f W", std::isfinite(min_pwm) ? " | " : "\n",
             tr != nullptr ? tr("Element") : "Element", element_power);
    text += buf;
  }
  return text.empty() ? std::string("-") : text;
}

/// @brief Flow (L/min) at a pump P0 PWM (%) from the stored flow calibration, interpolated between the measured
/// steps. Above the highest step it returns that step's flow. Below the lowest valid step (the pump can run there,
/// e.g. between the minimum PWM and the next step) it extrapolates along the two lowest steps, or in proportion to
/// the PWM when only one step is valid. NAN without a calibration. Steps stored as 0 had no valid measurement.
inline float FlowCalibrationFlowAtPwm(float pwm)
{
  if (!std::isfinite(pwm))
  {
    return NAN;
  }
  const auto &flow = id(flow_cal_flow_lpm);
  float upper_pwm = NAN, upper_flow = NAN;
  float lowest_pwm = NAN, lowest_flow = NAN;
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
      // lowest_* is the valid step just above this one.
      if (!std::isfinite(lowest_pwm))
      {
        return flow[i];
      }
      const float fraction = (pwm - step_pwm) / (lowest_pwm - step_pwm);
      return flow[i] + fraction * (lowest_flow - flow[i]);
    }
    upper_pwm = lowest_pwm;
    upper_flow = lowest_flow;
    lowest_pwm = step_pwm;
    lowest_flow = flow[i];
  }
  if (!std::isfinite(lowest_pwm))
  {
    return NAN;
  }
  float result;
  if (std::isfinite(upper_pwm))
  {
    const float slope = (upper_flow - lowest_flow) / (upper_pwm - lowest_pwm);
    result = lowest_flow - slope * (lowest_pwm - pwm);
  }
  else
  {
    result = lowest_flow * pwm / lowest_pwm;
  }
  return std::max(0.0f, result);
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
