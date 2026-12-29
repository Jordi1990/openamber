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
#include <limits>

#include "esphome.h"
#include "constants.h"

using namespace esphome;


class CompressorController
{
private:
  // Start/stop times use 64-bit millis_64() timestamps, which never wrap. A compressor can run
  // or stay off for longer than the ~49.7 days after which a 32-bit elapsed time wraps, which
  // would make it look freshly started or stopped again (min on/off time, soft start).
  uint64_t last_compressor_start_ms_ = 0;
  uint64_t last_compressor_stop_ms_ = 0;
  uint64_t not_running_since_ms_ = 0;
  uint32_t last_compressor_mode_change_ms_ = 0;
  uint32_t start_wait_started_ms_ = 0;
  uint32_t last_discharge_limit_step_ms_ = 0;
  bool discharge_limit_active_ = false;
  // Static so the display can read the fixed limit (GetEffectiveMaxFrequency); there is one compressor.
  static inline int heating_ambient_band_ = -1;
  static inline int cooling_ambient_band_ = -1;
  int last_logged_ambient_limit_ = -1;

  /// @brief Ta offset for a step from one band to another: only a step to a lower, non-zero limit is
  /// delayed. The step to a band outside the operating range (level 1) is never delayed.
  static float StepOffset(const float *max_hz, int from, int to)
  {
    return (max_hz[to] > 0.0f && max_hz[to] < max_hz[from]) ? AMBIENT_LIMIT_TA_OFFSET_C : 0.0f;
  }

  /// @brief Follows the outdoor unit's Ta band with its 1 K hysteresis. A step to a band with a lower limit
  /// needs AMBIENT_LIMIT_TA_OFFSET_C extra, so OpenAmber caps a little later than the stock unit would.
  /// low_restart_c is extra hysteresis to leave band 0 (heating low ambient limit).
  static int UpdateAmbientBand(int band, float ta, const float *bounds, int bound_count, const float *max_hz,
                               float low_restart_c)
  {
    int raw_band = 0;
    while (raw_band < bound_count && ta >= bounds[raw_band])
    {
      raw_band++;
    }

    if (band < 0)
    {
      return raw_band;
    }

    while (band < raw_band)
    {
      const float extra = StepOffset(max_hz, band, band + 1) + (band == 0 ? low_restart_c : 0.0f);
      if (ta < bounds[band] + OUTDOOR_UNIT_BAND_HYSTERESIS_C + extra)
      {
        break;
      }
      band++;
    }
    while (band > raw_band)
    {
      const float extra = StepOffset(max_hz, band, band - 1);
      if (ta >= bounds[band - 1] - OUTDOOR_UNIT_BAND_HYSTERESIS_C - extra)
      {
        break;
      }
      band--;
    }
    return band;
  }

  /// @brief Maximum compressor frequency for the current outdoor temperature, with the fixed Ta bands and
  /// limits of the outdoor unit (firmware v1.18). 0 outside the operating range, NaN when Ta is unknown.
  /// update_band: false only looks at the band Ta gives now, without storing it (display).
  static float GetAmbientMaxFrequency(bool cooling, bool update_band = true)
  {
    const float ta = id(temperature_outside_ta).state;
    if (std::isnan(ta))
    {
      return NAN;
    }

    const float *bounds = cooling ? OUTDOOR_UNIT_COOLING_BAND_BOUNDS_C : OUTDOOR_UNIT_HEATING_BAND_BOUNDS_C;
    const float *max_hz = cooling ? OUTDOOR_UNIT_COOLING_BAND_MAX_HZ : OUTDOOR_UNIT_HEATING_BAND_MAX_HZ;
    const int bound_count = cooling
      ? sizeof(OUTDOOR_UNIT_COOLING_BAND_BOUNDS_C) / sizeof(OUTDOOR_UNIT_COOLING_BAND_BOUNDS_C[0])
      : sizeof(OUTDOOR_UNIT_HEATING_BAND_BOUNDS_C) / sizeof(OUTDOOR_UNIT_HEATING_BAND_BOUNDS_C[0]);
    int &stored_band = cooling ? cooling_ambient_band_ : heating_ambient_band_;
    const int band = UpdateAmbientBand(stored_band, ta, bounds, bound_count, max_hz,
                                       cooling ? 0.0f : OUTDOOR_UNIT_HEATING_LOW_LIMIT_RESTART_C);
    if (update_band)
    {
      stored_band = band;
    }
    return max_hz[band];
  }

  /// @brief Frequency the outdoor unit runs for a compressor level, from the table OpenAmber has written
  /// (3001-3010 cooling, 3012-3021 heating). NaN until the table has been read.
  static float GetLevelFrequency(bool cooling, int level)
  {
    if (cooling)
    {
      switch (level)
      {
        case 1: return id(cooling_frequency_index_1).state;
        case 2: return id(cooling_frequency_index_2).state;
        case 3: return id(cooling_frequency_index_3).state;
        case 4: return id(cooling_frequency_index_4).state;
        case 5: return id(cooling_frequency_index_5).state;
        case 6: return id(cooling_frequency_index_6).state;
        case 7: return id(cooling_frequency_index_7).state;
        case 8: return id(cooling_frequency_index_8).state;
        case 9: return id(cooling_frequency_index_9).state;
        case 10: return id(cooling_frequency_index_10).state;
        default: return NAN;
      }
    }
    switch (level)
    {
      case 1: return id(heating_frequency_index_1).state;
      case 2: return id(heating_frequency_index_2).state;
      case 3: return id(heating_frequency_index_3).state;
      case 4: return id(heating_frequency_index_4).state;
      case 5: return id(heating_frequency_index_5).state;
      case 6: return id(heating_frequency_index_6).state;
      case 7: return id(heating_frequency_index_7).state;
      case 8: return id(heating_frequency_index_8).state;
      case 9: return id(heating_frequency_index_9).state;
      case 10: return id(heating_frequency_index_10).state;
      default: return NAN;
    }
  }

  /// @brief Caps the requested level to the highest level whose frequency in the active table stays within
  /// the maximum frequency for the current outdoor temperature. The cap never goes below level 1: outside
  /// the operating range (0 Hz) the compressor runs at level 1 instead of stopping.
  int CapToAmbientFrequencyLimit(int compressor_mode)
  {
    if (compressor_mode <= 1)
    {
      return compressor_mode;
    }

    const bool cooling = id(working_mode_switch).active_index().value_or(WORKING_MODE_STANDBY) == WORKING_MODE_COOLING;
    const float max_frequency = GetAmbientMaxFrequency(cooling);
    if (std::isnan(max_frequency))
    {
      last_logged_ambient_limit_ = -1;
      return compressor_mode;
    }

    int capped = compressor_mode;
    while (capped > 1)
    {
      const float frequency = GetLevelFrequency(cooling, capped);
      if (std::isnan(frequency))
      {
        // Frequency table not read yet: do not guess.
        last_logged_ambient_limit_ = -1;
        return compressor_mode;
      }
      if (frequency <= max_frequency)
      {
        break;
      }
      capped--;
    }

    if (capped == compressor_mode)
    {
      last_logged_ambient_limit_ = -1;
      return compressor_mode;
    }

    if (last_logged_ambient_limit_ != capped)
    {
      ESP_LOGI("amber", "Ambient limit %.0f Hz at Ta %.1f°C caps compressor level to %d (%.0f Hz) instead of %d.",
               max_frequency, id(temperature_outside_ta).state, capped, GetLevelFrequency(cooling, capped), compressor_mode);
      last_logged_ambient_limit_ = capped;
    }
    return capped;
  }


  /// @brief Returns the outdoor unit's threshold when it was read and is plausible, otherwise the default.
  static float GetUnitLimit(float value, float fallback, float min_value, float max_value)
  {
    if (std::isnan(value) || value < min_value || value > max_value)
    {
      return fallback;
    }
    return value;
  }

  /// @brief Pd fallback when 3269 holds no usable bar value: depends on the refrigerant (3497).
  static float GetDefaultUnitPdLimit()
  {
    const float refrigerant = id(outdoor_unit_refrigerant).state;
    if (!std::isnan(refrigerant) && (int)refrigerant == OUTDOOR_UNIT_REFRIGERANT_R32)
    {
      return DISCHARGE_LIMIT_DEFAULT_UNIT_PD_BAR_R32;
    }
    return DISCHARGE_LIMIT_DEFAULT_UNIT_PD_BAR;
  }

  /// @brief Keeps Pd and Td below the outdoor unit's own protection: hold the level when close,
  /// step down one level per DISCHARGE_LIMIT_STEP_DOWN_INTERVAL_S when closer.
  int ApplyDischargeSideLimit(int compressor_mode, int current_compressor_mode)
  {
    if (current_compressor_mode <= 0)
    {
      if (discharge_limit_active_)
      {
        discharge_limit_active_ = false;
        id(discharge_side_limit_active_sensor).publish_state(false);
      }
      return compressor_mode;
    }

    const float pd = id(discharge_pressure_pd).state;
    const float td = id(discharge_temperature_td).state;
    const bool pd_valid = !std::isnan(pd) && pd > 0.0f;
    const bool td_valid = !std::isnan(td) && td > 0.0f;
    if (!pd_valid && !td_valid)
    {
      // No readings: keep the current cap while latched instead of letting the level rise.
      return discharge_limit_active_ ? std::min(compressor_mode, current_compressor_mode) : compressor_mode;
    }

    const float unit_pd = GetUnitLimit(id(outdoor_unit_pd_no_increase_limit).state, GetDefaultUnitPdLimit(), 15.0f, 45.0f);
    const float unit_td = GetUnitLimit(id(outdoor_unit_td_no_increase_limit).state, DISCHARGE_LIMIT_DEFAULT_UNIT_TD_C, 70.0f, 130.0f);

    const bool step_down = (pd_valid && pd >= unit_pd - DISCHARGE_LIMIT_STEP_DOWN_PD_MARGIN_BAR) || (td_valid && td >= unit_td - DISCHARGE_LIMIT_STEP_DOWN_TD_MARGIN_C);
    const bool hold = (pd_valid && pd >= unit_pd - DISCHARGE_LIMIT_HOLD_PD_MARGIN_BAR) || (td_valid && td >= unit_td - DISCHARGE_LIMIT_HOLD_TD_MARGIN_C);
    const bool released = (!pd_valid || pd < unit_pd - DISCHARGE_LIMIT_RELEASE_PD_MARGIN_BAR) && (!td_valid || td < unit_td - DISCHARGE_LIMIT_RELEASE_TD_MARGIN_C);

    if (step_down || hold)
    {
      if (!discharge_limit_active_)
      {
        ESP_LOGI("amber", "Discharge side limiter active (Pd %.1f bar, Td %.1f°C).", pd, td);
      }
      discharge_limit_active_ = true;
    }
    else if (discharge_limit_active_ && released)
    {
      ESP_LOGI("amber", "Discharge side limiter released (Pd %.1f bar, Td %.1f°C).", pd, td);
      discharge_limit_active_ = false;
    }
    id(discharge_side_limit_active_sensor).publish_state(discharge_limit_active_);

    if (!discharge_limit_active_)
    {
      return compressor_mode;
    }

    const uint32_t now = App.get_loop_component_start_time();
    if (step_down && current_compressor_mode > DISCHARGE_LIMIT_MIN_MODE &&
        (now - last_discharge_limit_step_ms_) >= DISCHARGE_LIMIT_STEP_DOWN_INTERVAL_S * 1000UL &&
        (now - last_compressor_mode_change_ms_) >= FREQUENCY_CHANGE_INTERVAL_DOWN_S * 1000UL)
    {
      last_discharge_limit_step_ms_ = now;
      ESP_LOGI("amber", "Discharge side limiter: stepping down to %d (Pd %.1f bar, Td %.1f°C).", current_compressor_mode - 1, pd, td);
      return std::min(compressor_mode, current_compressor_mode - 1);
    }

    // Close to the limit, or between two step-downs: never go up.
    return std::min(compressor_mode, current_compressor_mode);
  }

public:
  /// @brief The power curves: maximum compressor frequency per outdoor temperature.
  enum class PowerCurve
  {
    HEATING = 0,
    COOLING = 1,
    DHW = 2,
  };

private:
  static constexpr int POWER_CURVE_COUNT = 3;
  // Ta the curve value was last calculated for (hysteresis) and the last logged level, per curve.
  static inline float power_curve_anchor_ta_[POWER_CURVE_COUNT] = {NAN, NAN, NAN};
  static inline int power_curve_logged_level_[POWER_CURVE_COUNT] = {-1, -1, -1};

  struct PowerCurvePoint
  {
    float ta;
    float hz;
  };

public:
  static number::Number *GetPowerCurveTaNumber(PowerCurve curve, int point)
  {
    static number::Number *const numbers[POWER_CURVE_COUNT][POWER_CURVE_POINTS] = {
      {&id(power_curve_heat_ta_1), &id(power_curve_heat_ta_2), &id(power_curve_heat_ta_3), &id(power_curve_heat_ta_4), &id(power_curve_heat_ta_5)},
      {&id(power_curve_cool_ta_1), &id(power_curve_cool_ta_2), &id(power_curve_cool_ta_3), &id(power_curve_cool_ta_4), &id(power_curve_cool_ta_5)},
      {&id(power_curve_dhw_ta_1), &id(power_curve_dhw_ta_2), &id(power_curve_dhw_ta_3), &id(power_curve_dhw_ta_4), &id(power_curve_dhw_ta_5)},
    };
    return numbers[(int)curve][point];
  }

  static number::Number *GetPowerCurveHzNumber(PowerCurve curve, int point)
  {
    static number::Number *const numbers[POWER_CURVE_COUNT][POWER_CURVE_POINTS] = {
      {&id(power_curve_heat_hz_1), &id(power_curve_heat_hz_2), &id(power_curve_heat_hz_3), &id(power_curve_heat_hz_4), &id(power_curve_heat_hz_5)},
      {&id(power_curve_cool_hz_1), &id(power_curve_cool_hz_2), &id(power_curve_cool_hz_3), &id(power_curve_cool_hz_4), &id(power_curve_cool_hz_5)},
      {&id(power_curve_dhw_hz_1), &id(power_curve_dhw_hz_2), &id(power_curve_dhw_hz_3), &id(power_curve_dhw_hz_4), &id(power_curve_dhw_hz_5)},
    };
    return numbers[(int)curve][point];
  }

private:
  /// @brief The points of a curve that have a value, sorted by Ta. The points may be entered in any order.
  static int GetSortedPowerCurvePoints(PowerCurve curve, PowerCurvePoint *points)
  {
    int count = 0;
    for (int i = 0; i < POWER_CURVE_POINTS; i++)
    {
      const float ta = GetPowerCurveTaNumber(curve, i)->state;
      const float hz = GetPowerCurveHzNumber(curve, i)->state;
      if (std::isnan(ta) || std::isnan(hz))
      {
        continue;
      }
      int pos = count++;
      while (pos > 0 && points[pos - 1].ta > ta)
      {
        points[pos] = points[pos - 1];
        pos--;
      }
      points[pos] = {ta, hz};
    }
    return count;
  }

  static const char *PowerCurveName(PowerCurve curve)
  {
    switch (curve)
    {
      case PowerCurve::COOLING: return "cooling";
      case PowerCurve::DHW: return "DHW";
      default: return "heating";
    }
  }

public:
  /// @brief Value of a curve at an outdoor temperature: linear between the points, flat outside them.
  /// Without Ta the highest frequency of the curve applies. NaN when the curve has no points.
  static float EvaluatePowerCurve(PowerCurve curve, float ta)
  {
    PowerCurvePoint points[POWER_CURVE_POINTS];
    const int count = GetSortedPowerCurvePoints(curve, points);
    if (count == 0)
    {
      return NAN;
    }
    if (std::isnan(ta))
    {
      float max_hz = points[0].hz;
      for (int i = 1; i < count; i++)
      {
        max_hz = std::max(max_hz, points[i].hz);
      }
      return max_hz;
    }
    if (ta <= points[0].ta)
    {
      return points[0].hz;
    }
    for (int i = 1; i < count; i++)
    {
      if (ta <= points[i].ta)
      {
        const float span = points[i].ta - points[i - 1].ta;
        if (span < 0.01f)
        {
          return points[i].hz;
        }
        const float fraction = (ta - points[i - 1].ta) / span;
        return points[i - 1].hz + fraction * (points[i].hz - points[i - 1].hz);
      }
    }
    return points[count - 1].hz;
  }

  /// @brief Outdoor temperature the curve is evaluated at: follows Ta with POWER_CURVE_TA_HYSTERESIS_C.
  static float GetPowerCurveTa(PowerCurve curve)
  {
    const float ta = id(temperature_outside_ta).state;
    float &anchor = power_curve_anchor_ta_[(int)curve];
    if (std::isnan(ta))
    {
      anchor = NAN;
      return NAN;
    }
    if (std::isnan(anchor) || std::fabs(ta - anchor) >= POWER_CURVE_TA_HYSTERESIS_C)
    {
      anchor = ta;
    }
    return anchor;
  }

  /// @brief Maximum frequency of a curve for the current outdoor temperature (NaN when the curve has no points).
  static float GetPowerCurveMaxFrequency(PowerCurve curve)
  {
    return EvaluatePowerCurve(curve, GetPowerCurveTa(curve));
  }

  /// @brief Frequency limit that really applies now: the lowest of the curve and the fixed limit per outdoor
  /// temperature. Read-only, for the display. Outside the operating range that is the frequency of level 1.
  /// NaN when Ta is unknown.
  /// @param fixed_limit_applies Set to true when the fixed limit is the lowest.
  static float GetEffectiveMaxFrequency(PowerCurve curve, bool &fixed_limit_applies)
  {
    const bool cooling = curve == PowerCurve::COOLING;
    const float ta = id(temperature_outside_ta).state;
    fixed_limit_applies = false;
    if (std::isnan(ta))
    {
      return NAN;
    }
    // Same hysteresis as GetPowerCurveTa, without moving the anchor.
    const float anchor = power_curve_anchor_ta_[(int)curve];
    const bool follow_ta = std::isnan(anchor) || std::fabs(ta - anchor) >= POWER_CURVE_TA_HYSTERESIS_C;
    const float curve_hz = EvaluatePowerCurve(curve, follow_ta ? ta : anchor);
    const float fixed_hz = std::max(GetAmbientMaxFrequency(cooling, false), OPENAMBER_HEATING_FREQUENCY_TABLE_HZ[0]);
    fixed_limit_applies = std::isnan(curve_hz) || fixed_hz < curve_hz;
    return fixed_limit_applies ? fixed_hz : curve_hz;
  }

  /// @brief Highest level (1..10) whose frequency stays within max_hz, from the table the outdoor unit runs
  /// (heating table for heating and DHW). Falls back to the table OpenAmber writes until it has been read.
  static int FrequencyToLevel(bool cooling, float max_hz)
  {
    const float *fallback = cooling ? OPENAMBER_COOLING_FREQUENCY_TABLE_HZ : OPENAMBER_HEATING_FREQUENCY_TABLE_HZ;
    int level = 1;
    for (int candidate = 2; candidate <= 10; candidate++)
    {
      float frequency = GetLevelFrequency(cooling, candidate);
      if (std::isnan(frequency) || frequency <= 0.0f)
      {
        frequency = fallback[candidate - 1];
      }
      // Half a Hz of slack so a curve value that equals a table frequency always reaches that level.
      if (frequency <= max_hz + 0.5f)
      {
        level = candidate;
      }
    }
    return level;
  }

  /// @brief Highest compressor level the power curve allows for the current outdoor temperature (1..10).
  static int GetPowerCurveMaxLevel(PowerCurve curve)
  {
    const float max_hz = GetPowerCurveMaxFrequency(curve);
    if (std::isnan(max_hz))
    {
      return 10;
    }
    const int level = FrequencyToLevel(curve == PowerCurve::COOLING, max_hz);
    int &logged = power_curve_logged_level_[(int)curve];
    if (logged != level)
    {
      ESP_LOGI("amber", "Power curve %s: %.0f Hz at Ta %.1f°C, maximum compressor level %d.",
               PowerCurveName(curve), max_hz, id(temperature_outside_ta).state, level);
      logged = level;
    }
    return level;
  }

  /// @brief Carries the old power selects over to the power curves, once: heating and cooling become a flat
  /// curve at the frequency of the selected level; DHW gets the winter power up to the winter threshold and the
  /// base power from 1 °C above it. Frequencies come from the table OpenAmber writes.
  static void MigratePowerSelectsToCurves()
  {
    auto set_curve = [](PowerCurve curve, const float *ta, const float *hz) {
      for (int i = 0; i < POWER_CURVE_POINTS; i++)
      {
        if (ta != nullptr)
        {
          GetPowerCurveTaNumber(curve, i)->make_call().set_value(ta[i]).perform();
        }
        GetPowerCurveHzNumber(curve, i)->make_call().set_value(hz[i]).perform();
      }
    };
    auto level_hz = [](const float *table, int level) { return table[std::max(1, std::min(level, 10)) - 1]; };

    const float heat_hz = level_hz(OPENAMBER_HEATING_FREQUENCY_TABLE_HZ, MapPowerSelectToMode(id(heat_compressor_mode), PowerScale::HIGH));
    const float heat[POWER_CURVE_POINTS] = {heat_hz, heat_hz, heat_hz, heat_hz, heat_hz};
    set_curve(PowerCurve::HEATING, nullptr, heat);

    const float cool_hz = level_hz(OPENAMBER_COOLING_FREQUENCY_TABLE_HZ, MapPowerSelectToMode(id(cool_compressor_mode), PowerScale::LOW));
    const float cool[POWER_CURVE_POINTS] = {cool_hz, cool_hz, cool_hz, cool_hz, cool_hz};
    set_curve(PowerCurve::COOLING, nullptr, cool);

    const float base_hz = level_hz(OPENAMBER_HEATING_FREQUENCY_TABLE_HZ, MapPowerSelectToMode(id(dhw_compressor_mode), PowerScale::HIGH));
    const float winter_hz = level_hz(OPENAMBER_HEATING_FREQUENCY_TABLE_HZ, MapPowerSelectToMode(id(dhw_compressor_mode_max), PowerScale::HIGH));
    float threshold = id(dhw_temperature_threshold_max_compressor_mode).state;
    if (std::isnan(threshold))
    {
      threshold = 5.0f;
    }
    // The lowest point stays within the Ta range of the curve numbers (-25 °C).
    const float dhw_ta[POWER_CURVE_POINTS] = {std::max(threshold - 15.0f, -25.0f), threshold - 5.0f, threshold, threshold + 1.0f, threshold + 10.0f};
    const float dhw_hz[POWER_CURVE_POINTS] = {winter_hz, winter_hz, winter_hz, base_hz, base_hz};
    set_curve(PowerCurve::DHW, dhw_ta, dhw_hz);

    ESP_LOGI("amber", "Power selects carried over to the power curves: heating %.0f Hz, cooling %.0f Hz, DHW %.0f Hz up to %.0f°C and %.0f Hz above.",
             heat_hz, cool_hz, winter_hz, threshold, base_hz);
  }

  /// @brief How a user-facing power select (e.g. "Beperkt" .. "Maximaal") maps onto the compressor modes 1..10.
  enum class PowerScale
  {
    // Last option maps to the highest compressor mode (10); used for heating and DHW.
    HIGH,
    // First option maps to the lowest compressor mode (1); used for cooling and silent mode.
    LOW,
  };

  CompressorController() {}

  /// @brief Converts the selected option of a power select into a compressor mode index.
  /// @param fallback_index Option index used when the select has no state yet; -1 means the last option.
  static int MapPowerSelectToMode(select::Select &power_select, PowerScale scale, int fallback_index = -1)
  {
    const int option_count = (int)power_select.size();
    const int index = (int)power_select.active_index().value_or(fallback_index >= 0 ? fallback_index : option_count - 1);
    const int offset = scale == PowerScale::HIGH ? (int)id(compressor_control_select).size() - option_count : 1;
    return index + offset;
  }

  /// @brief Highest compressor mode allowed by silent mode, or INT_MAX when silent mode is not active.
  static int GetSilentModeLimit()
  {
    if (!id(silent_mode_active_sensor).state)
    {
      return std::numeric_limits<int>::max();
    }
    return MapPowerSelectToMode(id(silent_mode_compressor_mode), PowerScale::LOW, SILENT_MODE_DEFAULT_OPTION_INDEX);
  }

  static int ApplySilentModeLimit(int compressor_mode)
  {
    return std::min(compressor_mode, GetSilentModeLimit());
  }

  uint64_t GetStartTime()
  {
    return last_compressor_start_ms_;
  }

  /// skip_step_limit: go to the mode at once, as on a start (used when DHW takes over a running compressor).
  void ApplyCompressorMode(int compressor_mode, bool skip_step_limit = false)
  {
    auto current_compressor_mode = id(compressor_control_select).active_index().value();
    compressor_mode = CapToAmbientFrequencyLimit(compressor_mode);
    compressor_mode = ApplyDischargeSideLimit(compressor_mode, current_compressor_mode);

    // On initial start, allow any mode.
    if(current_compressor_mode != 0 && !skip_step_limit)
    {
      // Limit to a single frequency step per update
      if (compressor_mode > current_compressor_mode + 1)
        compressor_mode = current_compressor_mode + 1;
      if (compressor_mode < current_compressor_mode - 1)
        compressor_mode = current_compressor_mode - 1;

      if (current_compressor_mode == compressor_mode)
      {
        return;
      }

      const uint32_t min_interval = (current_compressor_mode > compressor_mode ? FREQUENCY_CHANGE_INTERVAL_DOWN_S : FREQUENCY_CHANGE_INTERVAL_UP_S) * 1000;
      if ((App.get_loop_component_start_time() - last_compressor_mode_change_ms_) < min_interval)
      {
        ESP_LOGI("amber", "Frequency change skipped (interval not elapsed)");
        return;
      }
    }

    auto compressor_set_call = id(compressor_control_select).make_call();
    compressor_set_call.set_index(compressor_mode);
    compressor_set_call.perform();
    ESP_LOGI("amber", "Applying compressor mode change to %d", compressor_mode);
    last_compressor_mode_change_ms_ = App.get_loop_component_start_time();
  }

  void Stop()
  {
    not_running_since_ms_ = 0;
    ClearStartWaitTimer();
    last_compressor_start_ms_ = 0;
    last_compressor_stop_ms_ = millis_64();
    auto compressor_set_call = id(compressor_control_select).make_call();
    compressor_set_call.select_first();
    compressor_set_call.perform();
  }

  bool IsRunning()
  {
    return id(current_compressor_frequency).state > 0;
  }

  /// @brief True when a compressor level above 0 is written (1999), also while it is still starting.
  bool IsCommanded()
  {
    return id(compressor_control_select).active_index().value_or(0) > 0;
  }

  bool HasPassedMinOnTime()
  {
    const uint64_t min_on_ms = COMPRESSOR_MIN_ON_S * 1000ULL;
    return (millis_64() - last_compressor_start_ms_) > min_on_ms;
  }

  bool HasPassedMinOffTime()
  {
    const uint64_t min_off_ms = COMPRESSOR_MIN_OFF_S * 1000ULL;
    return (millis_64() - last_compressor_stop_ms_) > min_off_ms;
  }

  /// @brief True when a started compressor that is still requested has reported 0 Hz for
  /// COMPRESSOR_UNEXPECTED_STOP_S, outside a defrost or oil return cycle. Call it regularly while regulating.
  bool HasStoppedUnexpectedly()
  {
    const float frequency = id(current_compressor_frequency).state;
    const bool requested = last_compressor_start_ms_ != 0 && id(compressor_control_select).active_index().value_or(0) > 0;
    // An unknown frequency (no Modbus data) is no proof that the compressor stopped.
    if (!requested || std::isnan(frequency) || frequency > 0 ||
        id(defrost_active_sensor).state || id(oil_return_cycle_active).state)
    {
      not_running_since_ms_ = 0;
      return false;
    }
    const uint64_t now = millis_64();
    if (not_running_since_ms_ == 0)
    {
      not_running_since_ms_ = now;
    }
    return (now - not_running_since_ms_) >= COMPRESSOR_UNEXPECTED_STOP_S * 1000ULL;
  }

  bool HasPassedSoftStartDuration()
  {
    return (millis_64() - last_compressor_start_ms_) >= COMPRESSOR_SOFT_START_DURATION_S * 1000ULL;
  }

  /// @brief Restarts the minimum off time without sending a stop command, e.g. after a restart of the ESP
  /// where it is unknown when the compressor stopped.
  void RecordStopTime()
  {
    ClearStartWaitTimer();
    last_compressor_start_ms_ = 0;
    last_compressor_stop_ms_ = millis_64();
  }

  void RecordStartTime()
  {
    // The compressor runs: earlier failed starts no longer count towards TO02.
    id(compressor_start_failures) = 0;
    not_running_since_ms_ = 0;
    ClearStartWaitTimer();
    last_compressor_start_ms_ = millis_64();
  }

  /// @brief Counts a start that timed out. Returns true when this was the last allowed attempt
  /// (COMPRESSOR_START_MAX_ATTEMPTS in a row), so the caller raises TO02; otherwise the start is retried.
  bool RegisterStartTimeout()
  {
    int &failures = id(compressor_start_failures);
    failures++;
    if (failures >= (int) COMPRESSOR_START_MAX_ATTEMPTS)
    {
      ESP_LOGE("amber", "Compressor did not start within %lu seconds, %d attempts in a row failed.",
               (unsigned long) COMPRESSOR_START_TIMEOUT_S, failures);
      return true;
    }
    ESP_LOGW("amber", "Compressor did not start within %lu seconds (attempt %d of %lu), retrying after the minimum off time.",
             (unsigned long) COMPRESSOR_START_TIMEOUT_S, failures, (unsigned long) COMPRESSOR_START_MAX_ATTEMPTS);
    return false;
  }

  /// @brief True while the outdoor unit preheats the compressor (P07, about 30 min): it does not start the
  /// compressor then, so a start must not be commanded. The bit clears when the preheat ends.
  bool IsWaitingForPreheat()
  {
    return id(error_flag_p07).state;
  }

  void ArmStartWaitTimer()
  {
    start_wait_started_ms_ = App.get_loop_component_start_time();
  }

  void ClearStartWaitTimer()
  {
    start_wait_started_ms_ = 0;
  }

  uint32_t GetStartWaitStartedTime()
  {
    return start_wait_started_ms_;
  }

  void ApplyDefrostRecoveryMode()
  {
    auto current_compressor_mode = id(compressor_control_select).active_index().value();
    // Increase compressor mode by 3 steps to speed up recovery after defrost
    int defrost_recovery_mode = current_compressor_mode + 3;
    auto compressor_set_call = id(compressor_control_select).make_call();
    int capped_mode_index = std::min(defrost_recovery_mode, GetPowerCurveMaxLevel(PowerCurve::HEATING));
    capped_mode_index = ApplySilentModeLimit(capped_mode_index);
    capped_mode_index = CapToAmbientFrequencyLimit(capped_mode_index);
    capped_mode_index = ApplyDischargeSideLimit(capped_mode_index, current_compressor_mode);
    if (capped_mode_index == (int)current_compressor_mode)
    {
      return;
    }
    compressor_set_call.set_index(capped_mode_index);
    compressor_set_call.perform();
    last_compressor_mode_change_ms_ = App.get_loop_component_start_time();
  }
};
