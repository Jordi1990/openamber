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

#include <cstdint>

// ============================================================================
// TIMING CONSTANTS (in seconds)
// ============================================================================

static const uint32_t INITIALIZATION_DELAY_S = 10;

// Modbus connection
static const uint32_t MODBUS_CONNECTION_TIMEOUT_S = 2 * 60;

// Live update
// The state machine is held while an OTA update is busy. Every progress report extends the hold; release it after
// this time without progress (e.g. a web upload that disconnected without an abort/error event).
static const uint32_t OTA_HOLD_TIMEOUT_S = 2 * 60;
// After a restart, wait at most this long for the Modbus readbacks before deciding to take over the running units.
static const uint32_t RESUME_READBACK_TIMEOUT_S = 30;
// Firmware update via the display: download attempts before the update is reported as failed.
static const int FIRMWARE_UPDATE_ATTEMPTS = 3;

// Three-way valve
static const uint32_t THREE_WAY_VALVE_SWITCH_TIME_S = 1 * 60;
// During DHW, Tc above the maximum supply temperature of zone 1 for this time means the valve does not keep the
// DHW water out of the heating circuit: TO04.
static const uint32_t THREE_WAY_VALVE_PROTECTION_HIGH_TEMPERATURE_TIME_S = 2 * 60;
// A zone supply above its maximum supply temperature for this time while heating raises TO11.
static const uint32_t MAX_SUPPLY_TEMPERATURE_SAFETY_DELAY_S = 60;
// When Tc is already above the maximum as the DHW run starts, it must rise this much above its lowest value of the
// run (the heating water cools down with the valve on DHW).
static const float THREE_WAY_VALVE_PROTECTION_START_MARGIN_C = 3.0f;

// Water delta-T safety check: the difference across the plate heat exchanger, in the direction the unit heats or
// cools the water (heating and DHW: Tuo - Tui, cooling: Tui - Tuo), may not stay above this limit for
// WATER_DELTA_T_SAFETY_DELAY_S. Then the unit stops and raises TO08.
// The check catches missing flow (stuck pump, air, closed valves). While heating a large difference is no risk in
// itself: at full compressor power with a moderate pump speed it reaches 8 °C in normal operation, so heating uses
// the same limit as DHW. Cooling keeps 8 °C because of the freezing risk in the plate heat exchanger.
static const float HEATING_MAX_WATER_DELTA_T_C = 15.0f;
static const float COOLING_MAX_WATER_DELTA_T_C = 8.0f;
static const float DHW_MAX_WATER_DELTA_T_C = 15.0f;
// Tuo and Tui are read every 15 s, so this is about four readings in a row.
static const uint32_t WATER_DELTA_T_SAFETY_DELAY_S = 60;
// After a hot switch from DHW to heating the hot water still in the unit is flushed into the heating circuit.
static const uint32_t HOT_SWITCH_DELTA_T_GRACE_S = 2 * 60;

// Controlled stop: regulation resumes by itself after this time, so a forgotten stop cannot cool the house.
static const uint32_t CONTROLLED_STOP_AUTO_RESUME_S = 30 * 60;

// Compressor timing
// The outdoor unit firmware blocks a compressor restart for 180 s after a stop. It probably counts from the
// actual stop, which comes 20-30 s after the stop command, so this keeps some margin.
static const uint32_t COMPRESSOR_MIN_OFF_S = 200;
static const uint32_t COMPRESSOR_MIN_ON_S = 10 * 60;
static const uint32_t COMPRESSOR_SOFT_START_DURATION_S = 3 * 60;
static const uint32_t COMPRESSOR_START_TIMEOUT_S = 2 * 60;
// A start that times out is retried after the minimum off time. Only this many failed starts in a row raise TO02,
// which blocks all demand until it is reset, so a single refused start cannot stop heating for a whole night.
static const uint32_t COMPRESSOR_START_MAX_ATTEMPTS = 3;
static const uint32_t COMPRESSOR_MIN_TIME_PUMP_ON = 2 * 60;
static const uint32_t COMPRESSOR_SETTLE_TIME_AFTER_DEFROST_S = 5 * 60;
// A started compressor that reports 0 Hz this long, outside a defrost or oil return cycle, has been stopped by the
// outdoor unit itself (protection, power or communication loss).
// After a stop the outdoor unit blocks a new start for 165-180 s from the moment it reports 0 Hz, and a start then
// takes about 18 s. A stop the outdoor unit recovers from by itself therefore shows 0 Hz for up to ~200 s; this
// limit stays clear of that so only a compressor that does not come back raises the error.
static const uint32_t COMPRESSOR_UNEXPECTED_STOP_S = 5 * 60;
// The outdoor unit raises 2118 up to 300 s before the actual defrost when it decides itself (3274 = 1).
// The actual defrost starts once the compressor runs at the defrost standby frequency (3279).
static const uint32_t DEFROST_PREPHASE_MAX_S = 330;
static const float DEFROST_STANDBY_FREQUENCY_MARGIN_HZ = 5.0f;
// After 2118 drops the unit switches the 4-way valve back and restarts the fan within 30 s.
static const uint32_t DEFROST_RECOVERY_PHASE_S = 30;
// Defrost on water from the DHW tank ("Ontdooien via tapwatervat"), as the original controller: only when the
// heating circuit is too cold to defrost on (Tuo at the start of the defrost at or below this) ...
static const float DEFROST_DHW_TANK_MAX_START_TUO_C = 22.5f;
// ... and the tank is warm enough to help and not hotter than this.
static const float DEFROST_DHW_TANK_MIN_TEMPERATURE_C = 30.0f;
static const float DEFROST_DHW_TANK_MAX_TEMPERATURE_C = 60.0f;
// Tw can hide a cold tank (cold water below the sensor, or a tank with a loading module that takes its water from
// the cold side). The return temperature shows it: once the valve has had its travel time and the tank water has
// reached the unit, Tui must be above its value at the start of the defrost. If not, the defrost goes back to the
// heating circuit and the tank is not used again until after a DHW run.
static const uint32_t DEFROST_DHW_TANK_CHECK_TIME_S = 90;
// After using the DHW tank for a defrost the zone pumps wait this long before starting: the 3-way valve travel time
// plus one update, as the main component moves the valve back in its next update after the controller drops the tank.
static const uint32_t DEFROST_DHW_TANK_VALVE_RETURN_TIME_S = THREE_WAY_VALVE_SWITCH_TIME_S + 5;
static const uint32_t FREQUENCY_CHANGE_INTERVAL_DOWN_S = 10;
static const uint32_t FREQUENCY_CHANGE_INTERVAL_UP_S = 5 * 60;

// Ambient temperature limit (outdoor unit firmware v1.18, same as v1.10, registers 3282-3298). OpenAmber
// writes 3281 = 0 at start, which turns the unit's own level-based limit off, and applies the limit itself.
// A band is entered 1 K above and left 1 K below its boundary. Band 0 is below the first boundary, band N
// is at or above the last one.
static const float OUTDOOR_UNIT_HEATING_BAND_BOUNDS_C[] = {-25.0f, 12.0f, 20.0f, 24.0f, 28.0f, 46.0f};
static const float OUTDOOR_UNIT_COOLING_BAND_BOUNDS_C[] = {0.0f, 12.0f, 18.0f, 24.0f, 30.0f, 41.0f, 45.0f, 51.0f, 65.0f};
// Maximum frequency per band, so the limit does not move when OpenAmber's frequency table changes. The
// values are the stock v1.18 level limits (heating 0/10/8/5/3/2/0, cooling 0/2/3/6/10/10/7/4/1/0) looked up
// in the stock v1.18 frequency table (Amber parameter set, heating 30-90 Hz, cooling 30-79 Hz).
// 0 Hz is outside the operating range (P11 in the stock unit): OpenAmber caps to level 1 there, never to 0.
static const float OUTDOOR_UNIT_HEATING_BAND_MAX_HZ[] = {0.0f, 90.0f, 74.0f, 55.0f, 43.0f, 36.0f, 0.0f};
static const float OUTDOOR_UNIT_COOLING_BAND_MAX_HZ[] = {0.0f, 36.0f, 42.0f, 56.0f, 79.0f, 79.0f, 61.0f, 47.0f, 30.0f, 0.0f};
static const float OUTDOOR_UNIT_BAND_HYSTERESIS_C = 1.0f;
// Heating below the low ambient limit (-25 °C, 3498 - 3499 - 30) only restarts 3500 (4 K) higher on top of
// the normal hysteresis, around -20 °C.
static const float OUTDOOR_UNIT_HEATING_LOW_LIMIT_RESTART_C = 4.0f;
// OpenAmber moves to a band with a lower (non-zero) limit this much later in Ta than the stock unit.
// Moving to a band with a higher limit, and to a band outside the operating range, happen at the stock Ta.
static const float AMBIENT_LIMIT_TA_OFFSET_C = 1.0f;

// Discharge side limiter: stay below the outdoor unit's own Pd/Td protection instead of running
// into it. The limits are margins below the unit's "no further frequency increase" thresholds,
// read from 3269 (Pd) and 3262 (Td); the defaults are used until those are read (EEPROM 114).
// When 3269 holds no usable bar value the Pd fallback follows the refrigerant in 3497
// (0 = R32/R410A, 1 = R290): R32 runs at much higher pressures, and R32 units (e.g. HP-S 95) store
// 92/89/87 in 3267-3269 instead of bar, which would otherwise limit them at the R290 default.
static const float DISCHARGE_LIMIT_DEFAULT_UNIT_PD_BAR = 26.0f;
static const float DISCHARGE_LIMIT_DEFAULT_UNIT_PD_BAR_R32 = 36.0f;
static const int OUTDOOR_UNIT_REFRIGERANT_R32 = 0;
static const float DISCHARGE_LIMIT_DEFAULT_UNIT_TD_C = 95.0f;
static const float DISCHARGE_LIMIT_HOLD_PD_MARGIN_BAR = 2.0f;
static const float DISCHARGE_LIMIT_STEP_DOWN_PD_MARGIN_BAR = 1.0f;
static const float DISCHARGE_LIMIT_RELEASE_PD_MARGIN_BAR = 3.0f;
static const float DISCHARGE_LIMIT_HOLD_TD_MARGIN_C = 5.0f;
static const float DISCHARGE_LIMIT_STEP_DOWN_TD_MARGIN_C = 2.0f;
static const float DISCHARGE_LIMIT_RELEASE_TD_MARGIN_C = 8.0f;
static const uint32_t DISCHARGE_LIMIT_STEP_DOWN_INTERVAL_S = 60;
static const int DISCHARGE_LIMIT_MIN_MODE = 1;

// Frequency tables OpenAmber writes to the outdoor unit (levels 1..10, heating 3012-3021, cooling 3001-3010).
// Also used to turn a power curve frequency into a level while the table has not been read back yet.
static const float OPENAMBER_HEATING_FREQUENCY_TABLE_HZ[10] = {20.0f, 28.0f, 36.0f, 43.0f, 55.0f, 63.0f, 72.0f, 79.0f, 85.0f, 90.0f};
static const float OPENAMBER_COOLING_FREQUENCY_TABLE_HZ[10] = {20.0f, 26.0f, 30.0f, 36.0f, 43.0f, 48.0f, 55.0f, 69.0f, 74.0f, 82.0f};

// Power curve: maximum compressor frequency per outdoor temperature, one curve each for heating, cooling and DHW,
// POWER_CURVE_POINTS points of (Ta, Hz). Between points the frequency is interpolated linearly, outside the first
// and last point it stays flat. The curve value is recalculated only after Ta moved this far from the Ta it was
// last calculated for, so the limit does not go up and down with small Ta changes.
static const int POWER_CURVE_POINTS = 5;
static const float POWER_CURVE_TA_HYSTERESIS_C = 1.0f;

// Silent mode power option used when the select has no state yet ("Gemiddeld").
static const int SILENT_MODE_DEFAULT_OPTION_INDEX = 3;

// Pump timing
static const uint32_t PUMP_START_TIMEOUT_S = 2 * 60;
static const uint32_t PUMP_STOP_TIMEOUT_S = 2 * 60;

// Backup heater timing
static const uint32_t BACKUP_HEATER_LOOKAHEAD_S = 2 * 60;
static const uint32_t BACKUP_HEATER_PREDICTION_SETTLE_TIME_S = 5 * 60;
static const uint32_t BACKUP_HEATER_OFF_SETTLE_TIME_S = 2 * 60;
// The backup heater boost after a defrost only bridges the defrost dip: it ends once the control temperature is back
// at its value from the defrost start, and at the latest after this time.
static const uint32_t DEFROST_BACKUP_HEATER_BOOST_MAX_S = 15 * 60;
static const uint32_t DHW_BACKUP_HEATER_GRACE_PERIOD_S = 10 * 60;

// Dhw
static const uint32_t DHW_PUMP_TEMPERATURE_SETTLE_TIME_S = 2 * 60;
// Window over which the DHW heating rate (°C/min) is averaged. Tw is polled every 15s over Modbus
// with limited resolution, so a rate taken between two 5s controller updates is mostly 0 with
// occasional spikes; averaging over a few minutes gives the actual heating speed.
static const uint32_t DHW_HEATING_RATE_WINDOW_S = 3 * 60;


// ============================================================================
// WORKING MODES
// ============================================================================

static const uint32_t WORKING_MODE_STANDBY = 0;
static const uint32_t WORKING_MODE_COOLING = 1;
static const uint32_t WORKING_MODE_HEATING = 2;
static const uint32_t WORKING_MODE_MAINTENANCE = 3;
static const uint32_t WORKING_MODE_FORCED_DEFROST = 4;


// ============================================================================
// DHW PUMP START MODES
// ============================================================================

static const uint32_t DHW_START_PUMP_MODE_DELTA_T = 0;
static const uint32_t DHW_START_PUMP_MODE_DIRECT = 1;

// ============================================================================
// EEPROM VERSIONS
// ============================================================================
static const uint32_t EEPROM_VERSION_AMBER = 114;
static const uint32_t EEPROM_VERSION_HPS = 29184;

// ============================================================================
// DEAERATION ROUTINE
// ============================================================================

// Shared
static const uint32_t DEAERATION_HIGH_SPEED_PWM = 100;      // % pump speed high phase
static const uint32_t DEAERATION_LOW_SPEED_PWM = 30;        // % pump speed low phase
static const uint32_t DEAERATION_PUMP_START_TIMEOUT_S = 2 * 60;
static const uint32_t DEAERATION_PUMP_STOP_WAIT_S = 5;      // Timed wait instead of flow switch

// Short mode (~10 min total)
static const uint32_t DEAERATION_SHORT_CYCLES = 3;
static const uint32_t DEAERATION_SHORT_HIGH_SPEED_DURATION_S = 60;
static const uint32_t DEAERATION_SHORT_LOW_SPEED_DURATION_S = 30;

// Extended mode (~31 min total)
static const uint32_t DEAERATION_EXTENDED_CYCLES = 5;
static const uint32_t DEAERATION_EXTENDED_HIGH_SPEED_DURATION_S = 2 * 60;
static const uint32_t DEAERATION_EXTENDED_LOW_SPEED_DURATION_S = 60;

// ============================================================================
// FLOW CALIBRATION ROUTINE
// ============================================================================
// The backup element (EE) sits between Tui and Tuo, so with the compressor off and the element on,
// flow = P / (rho * c * (dT_on - dT_off)), where dT_off is Tuo - Tui with the pump only (sensor offset plus any
// heat loss in the condenser). Both are measured per pump step, so the offset and the loss drop out.

static const uint32_t FLOW_CAL_STEP_COUNT = 5;
static const float FLOW_CAL_STEP_PWM[FLOW_CAL_STEP_COUNT] = {100.0f, 85.0f, 70.0f, 55.0f, 40.0f};
static const uint32_t FLOW_CAL_PUMP_START_TIMEOUT_S = 2 * 60;
static const uint32_t FLOW_CAL_CIRCULATION_S = 3 * 60;       // Mix the water before the first offset step
static const uint32_t FLOW_CAL_OFFSET_SETTLE_S = 60;         // Pump only, per step
static const uint32_t FLOW_CAL_OFFSET_MEASURE_S = 90;
static const uint32_t FLOW_CAL_HEATER_SETTLE_S = 2 * 60;     // Element on, per step
static const uint32_t FLOW_CAL_HEATER_MEASURE_S = 90;
static const uint32_t FLOW_CAL_COOLDOWN_S = 60;              // Element off, pump runs on to carry the heat away
// Minimum pump PWM: from FLOW_CAL_MIN_PWM_SEARCH_START_PCT upwards in steps until the flow switch reports flow.
// The flow switch (1212) is read every 15 s, so each step waits long enough for a fresh reading.
static const float FLOW_CAL_MIN_PWM_SEARCH_START_PCT = 40.0f;
static const float FLOW_CAL_MIN_PWM_SEARCH_END_PCT = 70.0f;
static const float FLOW_CAL_MIN_PWM_SEARCH_STEP_PCT = 5.0f;
static const uint32_t FLOW_CAL_MIN_PWM_FIRST_STEP_S = 45;       // Long enough for the flow switch to drop out
static const uint32_t FLOW_CAL_MIN_PWM_STEP_S = 30;
static const float FLOW_CAL_MIN_PWM_MARGIN_PCT = 5.0f;          // Added before writing "Pomp P0 PID minimum PWM"
static const float FLOW_CAL_PID_MIN_PWM_FLOOR_PCT = 20.0f;      // Lowest value of "Pomp P0 PID minimum PWM"
static const uint32_t FLOW_CAL_MIN_PWM_SEARCH_ESTIMATE_S = 2 * 60;
static const uint32_t FLOW_CAL_SAMPLE_INTERVAL_S = 15;       // Tuo/Tui are read every 15 s
static const uint32_t FLOW_CAL_MIN_SAMPLES = 5;
static const float FLOW_CAL_MIN_HEATER_DELTA_T_K = 0.3f;     // Smaller rise: flow too high to measure
static const float FLOW_CAL_MAX_TUO_C = 55.0f;               // Abort above this supply temperature
// Electrical power of the backup element (nominal 3 kW at 230 V). Used for "Stroomverbruik" and the flow calibration.
static const float BACKUP_HEATER_POWER_W = 2600.0f;
// Option indexes of flow_source_select ("Debietbron").
static const uint8_t FLOW_SOURCE_NONE = 0;
static const uint8_t FLOW_SOURCE_GPIO = 1;           // External pulse flow sensor on GPIO
static const uint8_t FLOW_SOURCE_PUMP_CURVE = 2;     // Pump curve from the flow calibration
static const uint8_t FLOW_SOURCE_PUMP_FEEDBACK = 3;  // Pump PWM feedback (1221), medium/low estimate
// Same water constants as the "Thermisch vermogen" sensor: 998 kg/m3 * 4190 J/(kg K) / 60000 -> W per (L/min * K).
static const float FLOW_CAL_W_PER_LPM_K = 998.0f * 4190.0f / 60000.0f;

// ============================================================================
// CUSTOM DEFROST
// ============================================================================

// Defrost control mode (EEPROM 3274) select indices
static const uint32_t DEFROST_CONTROL_BY_MASTER = 0;
static const uint32_t DEFROST_CONTROL_BY_OUTDOOR_UNIT = 1;

// Custom defrost mode select indices
static const uint32_t CUSTOM_DEFROST_MODE_OUTDOOR_UNIT = 0;
static const uint32_t CUSTOM_DEFROST_MODE_OPENAMBER = 1;

// The coil must stay below CUSTOM_DEFROST_INTERVAL_TP_C this long before a defrost is requested.
// Long enough to ignore a short Tp dip when the compressor steps up in frequency.
static const uint32_t CUSTOM_DEFROST_CONFIRM_S = 10 * 60;
// No defrost above this outdoor temperature.
static const float CUSTOM_DEFROST_MAX_TA_C = 7.0f;
// After the adaptive interval a coil below this temperature defrosts.
static const float CUSTOM_DEFROST_INTERVAL_TP_C = -2.0f;
// Time the outdoor unit gets to raise 2118 after working mode 4 was written; without it error TO10 is raised.
static const uint32_t CUSTOM_DEFROST_CONFIRM_TIMEOUT_S = 120;
// After a forced defrost the outdoor unit only accepts a new one after 30 min compressor time.
static const uint32_t CUSTOM_DEFROST_OUTDOOR_UNIT_LOCK_S = 30 * 60;
// Interval between defrosts adapts to the duration of the last defrost, like the outdoor unit's Smart mode.
// The maximum is also the safety net: after it a coil below CUSTOM_DEFROST_INTERVAL_TP_C always defrosts.
static const uint32_t CUSTOM_DEFROST_INTERVAL_MAX_MIN = 120;
// With a valid humidity the ice counter decides; this long compressor time is only an emergency limit, for a sensor
// that gives a valid but wrong value.
static const uint32_t CUSTOM_DEFROST_HUMIDITY_EMERGENCY_MIN = 4 * 60;
// The coil 10 min above this temperature (compressor running or stopped): the frost has melted, the ice counter goes to 0
// and the runtime since the last defrost go to 0 (binary sensor custom_defrost_frost_melted).
static const float CUSTOM_DEFROST_ICE_MELT_TP_C = 1.0f;
// Adaptive ice threshold: after an ice counter defrost a short 2118 time (little ice) raises the threshold, a long one
// lowers it, within these limits around the setting. This also corrects a humidity sensor that reads too high.
static const float CUSTOM_DEFROST_ICE_THRESHOLD_STEP = 10.0f;
static const float CUSTOM_DEFROST_ICE_THRESHOLD_OFFSET_MIN = -30.0f;
static const float CUSTOM_DEFROST_ICE_THRESHOLD_OFFSET_MAX = 60.0f;
static const uint32_t CUSTOM_DEFROST_INTERVAL_STEP_UP_MIN = 20;
// The 2118 time of a forced defrost (no pre-phase) shows the amount of ice. With camera images of the coil: no frost
// 2:14-2:30, light frost 2:45-3:30, clearly white 3:45-4:15, a coil iced shut 5:15-5:30. Up to 3 min is short
// (interval +20 min). Over 4:30 is heavy: the interval was far too long, so it goes back to the minimum interval.
static const uint32_t CUSTOM_DEFROST_SHORT_DEFROST_S = 3 * 60;
static const uint32_t CUSTOM_DEFROST_HEAVY_DEFROST_S = 4 * 60 + 30;
// For the adaptive ice threshold: up to 2 min means a clean coil (the outdoor unit's minimal defrost), so the threshold
// goes up by the larger step. Up to 3 min (short) raises it by the normal step, over 4:30 (heavy) lowers it.
static const uint32_t CUSTOM_DEFROST_MINIMAL_DEFROST_S = 2 * 60;
static const float CUSTOM_DEFROST_ICE_THRESHOLD_STEP_CLEAN = 30.0f;
