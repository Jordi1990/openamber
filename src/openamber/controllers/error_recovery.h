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

#include <cstddef>
#include <cstdint>

#include "esphome.h"
#include "constants.h"

using namespace esphome;

/// @brief Resets OpenAmber's own latched errors (TO codes) automatically when a retry is safe, so one transient
/// fault does not block the heat pump until somebody presses "Reset systeem timeout fouten".
///
/// An error is reset once it has been active for the configured wait time (error_recovery_delay), at most
/// error_recovery_max_attempts times per error in ERROR_RECOVERY_WINDOW_S. When that budget is used up the error
/// stays latched until it is reset by hand; a fault that keeps coming back needs a person to look at it.
///
/// Not recovered automatically:
/// - TO04 (3-way valve position not confirmed): a valve in the wrong position can send DHW-temperature water into
///   the heating circuit, which a retry would repeat.
/// - TO11 (zone supply above its maximum): it protects floor heating against too hot water.
/// The outdoor and inside unit error codes (P, F, E) are not latched by OpenAmber; they clear when the unit clears them.
///
/// A reset only clears the error flag: the controllers then start again through their normal start sequence, which
/// checks the flow before the compressor starts (TO01) and runs every safety check again.
class ErrorRecovery
{
public:
  /// @param modbus_connected both units answer; TO05 (Modbus connection timeout) is only reset once they do.
  void Update(bool modbus_connected)
  {
    const uint32_t now_s = NowS();
    const bool enabled = id(error_recovery_enabled).state;
    const uint32_t wait_s = id(error_recovery_delay).has_state() ? (uint32_t) id(error_recovery_delay).state * 60U : 15U * 60U;
    uint32_t max_attempts = id(error_recovery_max_attempts).has_state() ? (uint32_t) id(error_recovery_max_attempts).state : 3U;
    if (max_attempts > ERROR_RECOVERY_MAX_ATTEMPTS_LIMIT)
      max_attempts = ERROR_RECOVERY_MAX_ATTEMPTS_LIMIT;

    for (size_t i = 0; i < COUNT; i++)
    {
      binary_sensor::BinarySensor *sensor = Sensor(i);
      if (!sensor->state)
      {
        // Cleared (by hand, by this class or by a reboot): a new occurrence starts a new wait.
        active_since_s_[i] = 0;
        given_up_[i] = false;
        continue;
      }
      if (active_since_s_[i] == 0)
      {
        active_since_s_[i] = now_s;
        continue;
      }
      if (!enabled || given_up_[i] || now_s - active_since_s_[i] < wait_s)
        continue;
      // TO05 raised again right after a reset while the connection is still down would only use up attempts.
      if (i == INDEX_TO05 && !modbus_connected)
        continue;

      const uint32_t attempts = AttemptsInWindow(i, now_s);
      if (attempts >= max_attempts)
      {
        given_up_[i] = true;
        ESP_LOGE("amber", "Error recovery: %s already reset %u times in 24 h, it stays active until it is reset by hand.",
                 Code(i), (unsigned) attempts);
        continue;
      }

      RecordAttempt(i, now_s);
      ESP_LOGW("amber", "Error recovery: %s active for %u min, resetting it (attempt %u of %u in 24 h).", Code(i),
               (unsigned) ((now_s - active_since_s_[i]) / 60U), (unsigned) (attempts + 1), (unsigned) max_attempts);
      if (i == INDEX_TO02)
      {
        // Same as the manual reset: the next start gets the full number of start attempts again.
        id(compressor_start_failures) = 0;
      }
      active_since_s_[i] = 0;
      sensor->publish_state(false);
    }
  }

private:
  static constexpr size_t COUNT = 9;
  static constexpr size_t INDEX_TO02 = 1;
  static constexpr size_t INDEX_TO05 = 3;

  // Second of the first update that saw the error active, 0 while it is not active.
  uint32_t active_since_s_[COUNT] = {};
  // The attempt budget was used up for the current occurrence; it stays latched until it clears.
  bool given_up_[COUNT] = {};
  // Seconds of the last automatic resets per error, 0 for an unused slot.
  uint32_t attempts_s_[COUNT][ERROR_RECOVERY_MAX_ATTEMPTS_LIMIT] = {};

  static uint32_t NowS()
  {
    // millis_64() never wraps; seconds in 32 bits last 136 years. Never 0, which marks an unused slot.
    return (uint32_t) (millis_64() / 1000ULL) + 1U;
  }

  static binary_sensor::BinarySensor *Sensor(size_t i)
  {
    switch (i)
    {
      case 0: return &id(error_pump_start_timeout);
      case 1: return &id(error_compressor_start_timeout);
      case 2: return &id(error_pump_stop_timeout);
      case 3: return &id(error_modbus_connection_timeout);
      case 4: return &id(error_inside_unit_failsafe);
      case 5: return &id(error_compressor_unexpected_stop);
      case 6: return &id(error_water_delta_t_too_high);
      case 7: return &id(error_pump_flow_missing);
      default: return &id(error_defrost_start_timeout);
    }
  }

  static const char *Code(size_t i)
  {
    static constexpr const char *CODES[COUNT] = {"TO01", "TO02", "TO03", "TO05", "TO06", "TO07", "TO08", "TO09", "TO10"};
    return CODES[i];
  }

  uint32_t AttemptsInWindow(size_t i, uint32_t now_s) const
  {
    uint32_t count = 0;
    for (uint32_t t : attempts_s_[i])
    {
      if (t != 0 && now_s - t < ERROR_RECOVERY_WINDOW_S)
        count++;
    }
    return count;
  }

  void RecordAttempt(size_t i, uint32_t now_s)
  {
    // Overwrite an unused slot, else the oldest one.
    size_t slot = 0;
    for (size_t s = 0; s < ERROR_RECOVERY_MAX_ATTEMPTS_LIMIT; s++)
    {
      if (attempts_s_[i][s] == 0)
      {
        slot = s;
        break;
      }
      if (attempts_s_[i][s] < attempts_s_[i][slot])
        slot = s;
    }
    attempts_s_[i][slot] = now_s;
  }
};
