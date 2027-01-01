#pragma once

// Home page and header. The widgets are defined in page_home.yaml and header_bar.yaml; this file decides which
// function is active, places the cards for it and fills in the values.
// Bindings only call mark_dirty(): a poll changes many sensors at once, and one refresh handles them all.
// Every setter compares with the current value first, because each LVGL change costs a layout pass and a redraw.

#include <cmath>
#include <cstdio>
#include <cstring>
#include "graph_page.h"

// Defined in controllers/flow_calibration_routine.h, which may be included later.
inline bool FlowSourceEnabled();

namespace openamber_home {

static constexpr uint32_t COLOR_HEATING = 0xEA580C;
static constexpr uint32_t COLOR_DHW = 0x0072CE;
static constexpr uint32_t COLOR_NAVY = 0x15457A;
static constexpr uint32_t COLOR_TEXT = 0x1F2933;
static constexpr uint32_t COLOR_MUTED = 0x64748B;
static constexpr uint32_t COLOR_OFF = 0x94A3B8;
static constexpr uint32_t COLOR_LINE = 0xD7E0EA;
static constexpr uint32_t COLOR_IDLE_PIPE = 0xB6C2D0;

enum class Mode : uint8_t { NONE, HEATING, COOLING, DHW };

// ── Setters that only touch LVGL on a change ──

inline void set_text(lv_obj_t *label, const char *text) {
  const char *current = lv_label_get_text(label);
  if (current == nullptr || strcmp(current, text) != 0)
    lv_label_set_text(label, text);
}

inline void set_visible(lv_obj_t *obj, bool visible) {
  if (visible == !lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN))
    return;
  if (visible)
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_HIDDEN);
  else
    lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
}

inline void set_text_color(lv_obj_t *obj, uint32_t color) {
  if (!lv_color_eq(lv_obj_get_style_text_color(obj, LV_PART_MAIN), lv_color_hex(color)))
    lv_obj_set_style_text_color(obj, lv_color_hex(color), LV_PART_MAIN);
}

inline void set_bg_color(lv_obj_t *obj, uint32_t color) {
  if (!lv_color_eq(lv_obj_get_style_bg_color(obj, LV_PART_MAIN), lv_color_hex(color)))
    lv_obj_set_style_bg_color(obj, lv_color_hex(color), LV_PART_MAIN);
}

inline void set_border(lv_obj_t *obj, uint32_t color, int width) {
  if (!lv_color_eq(lv_obj_get_style_border_color(obj, LV_PART_MAIN), lv_color_hex(color)))
    lv_obj_set_style_border_color(obj, lv_color_hex(color), LV_PART_MAIN);
  if (lv_obj_get_style_border_width(obj, LV_PART_MAIN) != width)
    lv_obj_set_style_border_width(obj, width, LV_PART_MAIN);
}

/// Text with an icon glyph in front of it, in one label.
inline void set_icon_text(lv_obj_t *label, const char *icon, const char *text) {
  char buf[64];
  snprintf(buf, sizeof(buf), "%s %s", icon, text);
  set_text(label, buf);
}

inline void set_temperature(lv_obj_t *label, float value, const char *missing = "-°C") {
  char buf[16];
  if (!std::isnan(value))
    snprintf(buf, sizeof(buf), "%.1f°C", value);
  set_text(label, std::isnan(value) ? missing : buf);
}

/// "Doel 35°", with a decimal only when the setpoint has one.
inline void set_target(lv_obj_t *label, float value) {
  char buf[32];
  if (std::isnan(value)) {
    set_text(label, "");
    return;
  }
  const bool whole = std::fabs(value - std::round(value)) < 0.05f;
  snprintf(buf, sizeof(buf), whole ? "%s %.0f°" : "%s %.1f°", oa_tr("Doel"), value);
  set_text(label, buf);
}

inline int text_width(lv_obj_t *label, const lv_font_t *font) {
  lv_point_t size;
  lv_text_get_size(&size, lv_label_get_text(label), font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
  return size.x;
}

inline int text_width(lv_obj_t *label) {
  return text_width(label, lv_obj_get_style_text_font(label, LV_PART_MAIN));
}

inline float target_room_temperature() {
  return id(climate_controller).mode == climate::CLIMATE_MODE_COOL ? id(climate_controller).target_temperature_high
                                                                   : id(climate_controller).target_temperature_low;
}

// ── Header ──

class Header {
 public:
  void refresh() {
    // The heat pump is out of operation after a controlled stop; maintenance mode only runs on top of it.
    const bool leaving_maintenance = id(amber_ctrl).is_leaving_maintenance();
    const char *stopped = nullptr;
    if (leaving_maintenance)
      // After maintenance mode the heat pump re-initializes (3-way valve included) before it is back in standby.
      stopped = oa_tr("Onderhoudsmodus wordt afgesloten...");
    else if (id(service_mode_enabled).state || id(amber_ctrl).is_standby())
      stopped = oa_tr("Warmtepomp gestopt");
    else if (id(controlled_stop_active))
      stopped = oa_tr("Warmtepomp wordt gestopt...");
    if (stopped != nullptr)
      set_text(&id(header_maintenance_badge_label), stopped);
    const bool emergency = stopped == nullptr && id(emergency_mode_enabled).state;
    set_visible(&id(header_maintenance_badge), stopped != nullptr);
    set_visible(&id(header_emergency_badge), emergency);

    // One alert has its text; an error or warning next to it shrinks to its icon, so the header always fits.
    // The long maintenance text leaves no room for a second alert, and only shows for a moment.
    const bool error = id(error_active).state && !leaving_maintenance;
    const bool warning = id(warning_active).state && !leaving_maintenance;
    const bool has_text = stopped != nullptr || emergency;
    this->set_alert_(&id(nav_status_error_btn), &id(nav_status_error_label), error, !has_text, oa_tr("Storing"));
    this->set_alert_(&id(nav_status_warning_btn), &id(nav_status_warning_label), warning, !has_text && !error,
                     oa_tr("Waarschuwing"));
  }

  void refresh_model() {
    const char *model = "Amber";
    if (!id(modbus_inside_online).state || !id(modbus_outside_online).state) {
      model = oa_tr("Verbinden...");
    } else if (id(model_identification_1).has_state()) {
      switch (static_cast<int>(id(model_identification_1).state)) {
        case 140: model = "Amber 65"; break;
        case 150: model = "Amber 95"; break;
        case 15: model = "Amber 120"; break;
        case 145:
        case 160: model = "HP-S 95"; break;
        default: model = oa_tr("Onbekend model"); break;
      }
    }
    set_text(&id(header_model_badge_label), model);
  }

  void refresh_clock() {
    auto now = id(my_time).now();
    set_visible(&id(header_clock), now.is_valid());
    if (!now.is_valid())
      return;
    char buf[8];
    snprintf(buf, sizeof(buf), "%02d:%02d", now.hour, now.minute);
    set_text(&id(header_clock), buf);
  }

 private:
  static void set_alert_(lv_obj_t *button, lv_obj_t *label, bool visible, bool with_text, const char *text) {
    set_visible(button, visible);
    set_visible(label, with_text);
    if (visible && with_text) {
      char buf[48];
      snprintf(buf, sizeof(buf), "%s \U000F0142", text);
      set_text(label, buf);
    }
  }
};

// ── Home page ──

class Page {
 public:
  void mark_dirty() { this->dirty_ = true; }

  void loop() {
    if (this->dirty_)
      this->refresh();
  }

  /// The history got a new sample (once per minute).
  void on_sample() {
    this->graph_dirty_ = true;
    this->dirty_ = true;
  }

  /// Another display language: the walk over the widgets skips texts that are composed here.
  void on_language() {
    this->placed_ = false;
    this->dirty_ = true;
  }

  void refresh() {
    // Stays dirty while another page is open, so it is up to date again when it opens.
    if (lv_obj_has_flag(&id(page_home), LV_OBJ_FLAG_HIDDEN))
      return;
    this->dirty_ = false;
    if (this->loop_size_ == 0)
      lv_obj_add_event_cb(&id(home_loop), on_draw_loop_, LV_EVENT_DRAW_MAIN_END, this);

    const Mode mode = read_mode();
    const bool dhw = id(dhw_enabled_switch).state;
    const bool room = !dhw && id(thermostat_mode_select).current_option() == "Intern";
    if (!this->placed_ || mode != this->mode_ || dhw != this->dhw_ || room != this->room_) {
      this->mode_ = mode;
      this->dhw_ = dhw;
      this->room_ = room;
      this->place_cards_();
      this->placed_ = true;
      this->graph_dirty_ = true;
    }
    this->update_bar_();
    this->update_heat_card_();
    if (dhw || mode == Mode::DHW)
      this->update_dhw_card_();
    else if (room)
      this->update_room_card_();
    else if (this->graph_dirty_)
      this->update_graph_card_();
    this->update_flow_();
    this->update_tiles_();
  }

  // ── Dialog for the heating curve compensation (zone 1) ──

  void open_curve_dialog() {
    this->curve_choice_ = id(heat_curve_shift).state;
    this->show_curve_choice_();
    set_visible(&id(home_curve_dialog), true);
  }

  void close_curve_dialog() { set_visible(&id(home_curve_dialog), false); }

  void step_curve_dialog(float step) {
    const auto &traits = id(heat_curve_shift).traits;
    this->curve_choice_ =
        std::min(std::max(this->curve_choice_ + step, traits.get_min_value()), traits.get_max_value());
    this->show_curve_choice_();
  }

  void apply_curve_dialog() { this->apply_curve_dialog(this->curve_choice_); }

  void apply_curve_dialog(float shift) {
    auto call = id(heat_curve_shift).make_call();
    call.set_value(shift);
    call.perform();
    this->close_curve_dialog();
  }

  /// The function the heat pump works for now. NONE: no demand, stopped, an error, or only frost protection.
  static Mode read_mode() {
    const std::string &main = id(state_machine_state_main).state;
    if (main == "Standby" || main == "Maintenance")
      return Mode::NONE;
    if (id(error_active).state && !(id(current_compressor_frequency).state > 0) && !id(backup_heater_active_sensor).state)
      return Mode::NONE;
    if (main == "DHW" || (main == "Waiting for 3-way valve" && id(dhw_demand_active_sensor).state))
      return Mode::DHW;
    // With a demand the working mode is standby while the compressor waits, and it stays on while the units run down.
    const int working_mode = id(working_mode_switch).active_index().value_or(WORKING_MODE_STANDBY);
    if (working_mode == WORKING_MODE_COOLING || id(cool_demand_active_sensor).state)
      return Mode::COOLING;
    if (id(heat_demand_active_sensor).state)
      return Mode::HEATING;
    const bool heating = working_mode == WORKING_MODE_HEATING || working_mode == WORKING_MODE_FORCED_DEFROST;
    return heating && !frost_condition_() ? Mode::HEATING : Mode::NONE;
  }

 private:
  static constexpr int CARD_LEFT = 14;
  static constexpr int LARGE_W = 620;
  static constexpr int SMALL_W = 314;
  static constexpr int EQUAL_W = 467;
  static constexpr int LARGE_TEXT_X = 264;
  static constexpr int LARGE_RIGHT = 606;
  static constexpr int GRAPH_MINUTES = 6 * 60;
  static constexpr int GRAPH_POINTS = 60;
  static constexpr int GRAPH_X = 48;
  static constexpr int GRAPH_Y = 72;
  static constexpr int GRAPH_H = 134;

  static bool frost_condition_() {
    return id(frost_protection_stage1_active).state || id(frost_protection_stage2_active).state;
  }

  bool frost_running_() const {
    return this->mode_ == Mode::NONE && frost_condition_() && id(pump_p0_current_pwm_sensor).state > 0;
  }

  static bool stopped_() {
    return id(error_active).state || id(service_mode_enabled).state || id(controlled_stop_active) ||
           id(amber_ctrl).is_standby();
  }

  uint32_t mode_color_() const {
    switch (this->mode_) {
      case Mode::HEATING: return COLOR_HEATING;
      case Mode::DHW: return COLOR_DHW;
      case Mode::COOLING: return 0x7FB8E0;
      default: return COLOR_LINE;
    }
  }

  static lv_obj_t *make_line_(lv_obj_t *parent, int width) {
    lv_obj_t *line = lv_line_create(parent);
    lv_obj_set_pos(line, 0, 0);
    lv_obj_set_style_line_width(line, width, 0);
    lv_obj_set_style_line_rounded(line, true, 0);
    lv_obj_remove_flag(line, LV_OBJ_FLAG_CLICKABLE);
    return line;
  }

  // ── Placement ──

  static void place_(lv_obj_t *obj, int x, int y) {
    if (lv_obj_get_style_x(obj, LV_PART_MAIN) != x || lv_obj_get_style_y(obj, LV_PART_MAIN) != y)
      lv_obj_set_pos(obj, x, y);
  }

  void place_cards_() {
    const Mode mode = this->mode_;
    const bool dhw_large = mode == Mode::DHW;
    const bool heat_large = mode == Mode::HEATING || mode == Mode::COOLING;
    const int large_w = mode == Mode::NONE ? EQUAL_W : LARGE_W;
    const int other_w = mode == Mode::NONE ? EQUAL_W : SMALL_W;
    const int other_x = CARD_LEFT + large_w + 10;

    // The active card is on the left; without an active mode heating is.
    lv_obj_t *heat = &id(home_heat_card);
    lv_obj_t *dhw = &id(dhw_tank_card);
    lv_obj_set_x(heat, dhw_large ? other_x : CARD_LEFT);
    lv_obj_set_width(heat, dhw_large ? other_w : large_w);
    lv_obj_set_x(dhw, dhw_large ? CARD_LEFT : other_x);
    lv_obj_set_width(dhw, dhw_large ? large_w : other_w);
    set_border(heat, heat_large ? this->mode_color_() : COLOR_LINE, heat_large ? 2 : 1);
    set_border(dhw, dhw_large ? this->mode_color_() : COLOR_LINE, dhw_large ? 2 : 1);

    this->place_heat_card_(heat_large, dhw_large);
    this->place_dhw_card_(dhw_large, heat_large, other_w);

    for (lv_obj_t *card : {&id(home_room_card), &id(home_graph_card)}) {
      lv_obj_set_x(card, other_x);
      lv_obj_set_width(card, other_w);
    }
    // Hot water can still be active for a moment after it was switched off: its card stays until it has stopped.
    const bool show_dhw = this->dhw_ || dhw_large;
    set_visible(dhw, show_dhw);
    set_visible(&id(home_room_card), !show_dhw && this->room_);
    set_visible(&id(home_graph_card), !show_dhw && !this->room_);

    // Status bar
    const bool active = mode != Mode::NONE;
    const bool cooling = mode == Mode::COOLING;
    lv_obj_t *bar = &id(home_bar);
    set_bg_color(bar, cooling ? 0xDCEFFB : active ? this->mode_color_() : 0xFFFFFF);
    set_border(bar, cooling ? 0xBBDDF3 : COLOR_LINE, active && !cooling ? 0 : 1);
    for (lv_obj_t *group : {&id(home_mode_group), &id(home_outdoor_group)})
      set_text_color(group, !active ? COLOR_TEXT : cooling ? COLOR_NAVY : 0xFFFFFF);
    set_visible(&id(home_mode_group), active);
    lv_obj_set_align(&id(home_outdoor_group), active ? LV_ALIGN_RIGHT_MID : LV_ALIGN_LEFT_MID);
    set_visible(&id(home_flow_group), active);
    if (active) {
      set_text(&id(home_mode_icon), dhw_large ? "\U000F058F" : cooling ? "\U000F0717" : "\U000F0238");
      set_text(&id(home_mode_text), dhw_large ? oa_tr("Tapwater") : cooling ? oa_tr("Koelen") : oa_tr("Verwarmen"));
      set_text_color(&id(water_aanvoer_value), cooling ? COLOR_NAVY : 0xE84A2A);
      set_text_color(&id(water_retour_value), cooling ? 0x3F87C6 : 0x1B61B8);
    }
  }

  static void set_font_(lv_obj_t *label, const lv_font_t *font) {
    if (lv_obj_get_style_text_font(label, LV_PART_MAIN) != font)
      lv_obj_set_style_text_font(label, font, LV_PART_MAIN);
  }

  void place_heat_card_(bool large, bool small) {
    const bool cooling = this->mode_ == Mode::COOLING;
    lv_obj_t *icon = &id(home_heat_icon);
    place_(icon, large ? LARGE_TEXT_X : 16, large ? 40 : 14);
    set_bg_color(icon, !large ? 0xE3EEFA : cooling ? COLOR_NAVY : COLOR_HEATING);
    set_text_color(icon, large ? 0xFFFFFF : COLOR_NAVY);
    set_text(&id(home_heat_title), cooling ? oa_tr("Koeling") : oa_tr("Verwarming"));
    place_(&id(home_heat_title), large ? LARGE_TEXT_X + 50 : 66, large ? 45 : 19);

    if (large)
      this->place_loop_(24, 25, 210);
    else if (small)
      this->place_loop_(16, 76, 112);
    else
      this->place_loop_(18, 74, 170);
    set_font_(&id(water_tc_value), large ? id(font_value_huge).get_lv_font() : id(font_value_big).get_lv_font());
    set_font_(&id(water_aanvoer_target_value), large ? id(font_text_24).get_lv_font() : id(font_text_20).get_lv_font());
    set_visible(&id(home_heat_paused), small);
    place_(&id(home_curve_btn), large ? 562 : small ? 258 : 411, large ? 24 : 14);
    lv_obj_set_y(&id(home_flow_group), 84 + (large ? 158 : this->boost_shown_ ? 82 : 108));
  }

  void place_dhw_card_(bool large, bool small, int width) {
    set_visible(&id(home_dhw_icon), !large);
    set_visible(&id(home_dhw_title), !large);
    place_(&id(home_dhw_icon), 16, 14);
    place_(&id(home_dhw_title), 66, 19);
    set_font_(&id(dhw_tank_temp_value), large ? id(font_value_huge).get_lv_font() : id(font_value_big).get_lv_font());
    set_font_(&id(dhw_tank_target_value), large ? id(font_text_24).get_lv_font() : id(font_text_20).get_lv_font());

    // Same box as the floor loop; the tank is narrower than high.
    if (large)
      this->place_tank_(24, 23, 214);
    else if (small)
      this->place_tank_(16, 76, 112);
    else
      this->place_tank_(18, 74, 170);
    lv_obj_t *button = &id(dhw_boost_btn);
    const int x = large ? LARGE_TEXT_X : small ? 16 : 208;
    place_(button, x, small ? 198 : large ? 196 : 171);
    lv_obj_set_width(button, (large ? 330 : width - x - 18));
  }

  void place_loop_(int x, int y, int size) {
    lv_obj_t *tile = &id(home_loop);
    this->loop_size_ = size;
    place_(tile, x, y);
    lv_obj_set_size(tile, size, size * 194 / 210);
    lv_obj_set_style_radius(tile, size * 18 / 210, LV_PART_MAIN);
    set_border(tile, COLOR_LINE, size > 150 ? 3 : 2);
  }

  static void on_draw_loop_(lv_event_t *event) {
    static_cast<Page *>(lv_event_get_user_data(event))->draw_loop_(lv_event_get_layer(event));
  }

  // Draws the pipe on the tile itself: five straight pipes with four bends in between. That needs no widgets, and
  // arcs are smoother than a line with many points.
  void draw_loop_(lv_layer_t *layer) {
    static constexpr uint32_t PIPES[][3] = {
        {COLOR_IDLE_PIPE, COLOR_IDLE_PIPE, COLOR_IDLE_PIPE},
        {0xE84A2A, 0xB0527A, 0x1B61B8},
        {COLOR_NAVY, 0x3F87C6, 0x9CCBEE},
        {0x7FB2DD, 0x7FB2DD, 0x7FB2DD},
    };
    const uint32_t *colors = PIPES[this->pipe_colors_];
    lv_area_t tile;
    lv_obj_get_coords(&id(home_loop), &tile);
    const int size = this->loop_size_;
    // Even sizes, so the arcs meet the straight pipes on whole pixels.
    const int width = (size * 13 / 210 + 1) / 2 * 2;
    const int pitch = size * 36 / 210 / 2 * 2;
    const int left = tile.x1 + size * 50 / 210, right = tile.x1 + size * 160 / 210, middle = tile.x1 + size / 2;
    const int top = tile.y1 + (lv_area_get_height(&tile) - 4 * pitch - width) / 2;

    auto pipe = [&](int row, int x1, int x2, uint32_t color) {
      lv_draw_rect_dsc_t dsc;
      lv_draw_rect_dsc_init(&dsc);
      dsc.bg_color = lv_color_hex(color);
      dsc.radius = LV_RADIUS_CIRCLE;
      lv_area_t area = {x1 - width / 2, top + row * pitch, x2 + width / 2 - 1, top + row * pitch + width - 1};
      lv_draw_rect(layer, &dsc, &area);
    };
    // From this row down to the next one.
    auto bend = [&](int row, bool on_right, uint32_t color) {
      lv_draw_arc_dsc_t dsc;
      lv_draw_arc_dsc_init(&dsc);
      dsc.color = lv_color_hex(color);
      dsc.width = width;
      dsc.radius = (pitch + width) / 2;
      dsc.center.x = on_right ? right : left;
      dsc.center.y = top + row * pitch + dsc.radius;
      dsc.start_angle = on_right ? 270 : 90;
      dsc.end_angle = on_right ? 90 : 270;
      lv_draw_arc(layer, &dsc);
    };
    // Cold end first: the warmer part lies over the joint.
    pipe(4, left, tile.x1 + size * 180 / 210, colors[2]);
    bend(3, false, colors[2]);
    pipe(3, left, middle, colors[2]);
    pipe(3, middle, right, colors[1]);
    bend(2, true, colors[1]);
    pipe(2, left, right, colors[1]);
    bend(1, false, colors[1]);
    pipe(1, left, middle, colors[1]);
    pipe(1, middle, right, colors[0]);
    bend(0, true, colors[0]);
    pipe(0, tile.x1 + size * 30 / 210, right, colors[0]);
  }

  void place_tank_(int x, int y, int size) {
    lv_obj_t *tank = &id(home_tank);
    const float k = size / 210.0f;
    this->tank_h_ = static_cast<int>(194 * k);
    this->tank_y_ = y;
    this->tank_pos_ = -1;
    place_(tank, x + static_cast<int>(43 * k), y);
    lv_obj_set_size(tank, static_cast<int>(124 * k), this->tank_h_);
    lv_obj_set_style_radius(tank, static_cast<int>(30 * k), LV_PART_MAIN);
    set_border(tank, this->mode_ == Mode::DHW ? COLOR_DHW : COLOR_IDLE_PIPE, size > 150 ? 4 : 2);
    lv_obj_set_x(&id(home_tank_target), x + static_cast<int>(34 * k));
    lv_obj_set_width(&id(home_tank_target), static_cast<int>(142 * k));
  }

  /// The temperature with its target: next to it on the large card, below it on the others.
  static void place_temperature_(lv_obj_t *value, lv_obj_t *target, bool large, int x, int y) {
    place_(value, x, y);
    if (large)
      place_(target, x + text_width(value) + 16, y + 21);
    else
      place_(target, x, y + 40);
  }

  // ── Values ──

  void update_bar_() {
    char buf[24];
    set_temperature(&id(header_outdoor), id(temperature_outside_ta).state, "-.-°C");
    const float humidity = id(outdoor_humidity).state;
    set_visible(&id(header_outdoor_humidity), !std::isnan(humidity));
    if (!std::isnan(humidity)) {
      snprintf(buf, sizeof(buf), "%.0f%%", humidity);
      set_text(&id(header_outdoor_humidity), buf);
    }

    const bool frost = this->frost_running_();
    set_visible(&id(home_frost_pill), frost);
    if (frost)
      set_icon_text(&id(home_frost_pill), "\U000F0717", oa_tr("Vorstbescherming"));
    const bool defrost = this->mode_ != Mode::NONE && id(defrost_active_sensor).state;
    set_visible(&id(home_defrost_pill), defrost);
    if (defrost)
      set_icon_text(&id(home_defrost_pill), "\U000F12CB", oa_tr("Ontdooien"));

    float efficiency = NAN;
    if (FlowSourceEnabled()) {
      if (this->mode_ == Mode::DHW)
        efficiency = id(cop_hour_dhw).state;
      else if (this->mode_ == Mode::COOLING)
        efficiency = id(eer_hour_cooling).state;
      else if (this->mode_ == Mode::HEATING)
        efficiency = id(cop_hour_heating).state;
    }
    set_visible(&id(home_efficiency_text), !std::isnan(efficiency));
    if (!std::isnan(efficiency)) {
      snprintf(buf, sizeof(buf), "%s %.1f", this->mode_ == Mode::COOLING ? "EER" : "COP", efficiency);
      set_text(&id(home_efficiency_text), buf);
    }
  }

  void update_heat_card_() {
    const uint8_t colors =
        this->mode_ == Mode::HEATING ? 1 : this->mode_ == Mode::COOLING ? 2 : this->frost_running_() ? 3 : 0;
    if (colors != this->pipe_colors_) {
      this->pipe_colors_ = colors;
      lv_obj_invalidate(&id(home_loop));
    }

    set_temperature(&id(water_tc_value), id(heat_cool_control_temperature).state);
    set_target(&id(water_aanvoer_target_value), id(current_setpoint).state);
    const bool large = this->mode_ == Mode::HEATING || this->mode_ == Mode::COOLING;
    if (large)
      place_temperature_(&id(water_tc_value), &id(water_aanvoer_target_value), true, LARGE_TEXT_X, 88);
    else if (this->mode_ == Mode::DHW)
      place_temperature_(&id(water_tc_value), &id(water_aanvoer_target_value), false, 142, 96);
    else
      place_temperature_(&id(water_tc_value), &id(water_aanvoer_target_value), false, 212, 120);
    this->update_curve_(large);
  }

  // ── Heating curve compensation ──

  static bool curve_mode_() { return id(heat_mode_select).current_option() == "Stooklijn"; }

  /// Shift of the zone that current_setpoint follows, so the badge belongs to the target next to it.
  static float shown_shift_() {
    const bool demand_1 = id(heat_demand_active_sensor_zone_1).state;
    const bool demand_2 = id(heat_demand_active_sensor_zone_2).state;
    const bool valve_1 = id(mixing_valve_zone1_enabled).state;
    const bool valve_2 = id(mixing_valve_zone2_enabled).state;
    const float setpoint_1 = curve_mode_() ? id(heat_curve_calculated_setpoint).state : id(manual_setpoint).state;
    const bool both = (demand_1 && demand_2) || (!demand_1 && !demand_2 && valve_1 && valve_2);
    const bool zone_2 = both                     ? id(heat_curve_z2_calculated_setpoint).state > setpoint_1
                        : demand_1 || demand_2 ? demand_2
                                                 : valve_2;
    if (zone_2)
      return id(heat_curve_z2_shift).state;
    return curve_mode_() ? id(heat_curve_shift).state : 0.0f;
  }

  /// "+3°" or "-2.5°".
  static void set_shift_(lv_obj_t *label, float shift) {
    char buf[16];
    const bool whole = std::fabs(shift - std::round(shift)) < 0.05f;
    snprintf(buf, sizeof(buf), shift == 0.0f ? "%.0f°" : whole ? "%+.0f°" : "%+.1f°", shift);
    set_text(label, buf);
  }

  void update_curve_(bool large) {
    const bool heating = this->mode_ != Mode::COOLING;
    lv_obj_t *button = &id(home_curve_btn);
    set_visible(button, heating && curve_mode_());
    const bool adjusted = id(heat_curve_shift).state != 0.0f;
    set_bg_color(button, adjusted ? 0xFFEDD5 : 0xE3EEFA);
    set_text_color(button, adjusted ? 0xC2410C : COLOR_NAVY);

    lv_obj_t *badge = &id(home_curve_badge);
    lv_obj_t *target = &id(water_aanvoer_target_value);
    const float shift = heating ? shown_shift_() : 0.0f;
    const bool visible = shift != 0.0f && !std::isnan(shift);
    set_visible(badge, visible);
    const lv_font_t *large_font = id(font_text_24).get_lv_font();
    if (!visible) {
      if (large)
        set_font_(target, large_font);
      return;
    }
    set_shift_(badge, shift);
    set_bg_color(badge, shift > 0 ? 0xFFEDD5 : 0xE3EEFA);
    set_text_color(badge, shift > 0 ? 0xC2410C : COLOR_NAVY);

    // Next to the target. Long values: a smaller target on the large card, below the target on the small one.
    const int x = lv_obj_get_style_x(target, LV_PART_MAIN), y = lv_obj_get_style_y(target, LV_PART_MAIN);
    const int badge_w = text_width(badge) + 20;
    const int right = large ? LARGE_RIGHT : this->mode_ == Mode::DHW ? SMALL_W - 10 : EQUAL_W - 10;
    if (large) {
      const bool fits = x + text_width(target, large_font) + 10 + badge_w <= right;
      set_font_(target, fits ? large_font : id(font_text_20).get_lv_font());
    }
    const int badge_x = x + text_width(target) + 10;
    if (large || badge_x + badge_w <= right)
      place_(badge, badge_x, y - (large ? 1 : 4));
    else
      place_(badge, x, y + 30);
  }

  void show_curve_choice_() const {
    set_shift_(&id(home_curve_value), this->curve_choice_);
    set_text_color(&id(home_curve_value), this->curve_choice_ > 0   ? COLOR_HEATING
                                          : this->curve_choice_ < 0 ? COLOR_DHW
                                                                    : COLOR_TEXT);
    // Same limits as heat_curve_calculated_setpoint.
    set_target(&id(home_curve_target),
               std::min(std::max(id(heat_curve_unshifted_setpoint) + this->curve_choice_, 15.0f), 45.0f));
  }

  void update_dhw_card_() {
    const bool large = this->mode_ == Mode::DHW;
    const float temperature = id(dhw_temperature_tw_sensor).state;
    const float target = id(current_dhw_setpoint_sensor).state;
    set_temperature(&id(dhw_tank_temp_value), temperature);
    set_target(&id(dhw_tank_target_value), target);
    this->update_tank_(temperature, target);

    // Boost
    const bool boost = id(dhw_boost_switch).state;
    const bool boost_shown = large && boost;
    if (boost_shown != this->boost_shown_) {
      this->boost_shown_ = boost_shown;
      lv_obj_set_y(&id(home_flow_group), 84 + (boost_shown ? 82 : 108));
    }
    set_visible(&id(home_boost_status), boost_shown);
    set_visible(&id(home_boost_remaining), boost_shown);
    if (boost_shown) {
      char buf[48];
      const unsigned minutes = (id(amber_ctrl).get_dhw_boost_remaining_s() + 59) / 60;
      snprintf(buf, sizeof(buf), oa_tr("Nog max. %u:%02u"), minutes / 60, minutes % 60);
      set_icon_text(&id(home_boost_status), "\U000F14DE", oa_tr("Boost actief"));
      set_text(&id(home_boost_remaining), buf);
      place_(&id(home_boost_remaining), LARGE_TEXT_X + text_width(&id(home_boost_status)) + 16, 152);
    }
    place_temperature_(&id(dhw_tank_temp_value), &id(dhw_tank_target_value), large,
                       large ? LARGE_TEXT_X : this->mode_ == Mode::NONE ? 212 : 142,
                       large ? (boost_shown ? 18 : 36) : this->mode_ == Mode::NONE ? 88 : 96);

    // A running boost can always be stopped; a new one cannot start while the heat pump is stopped or in error.
    lv_obj_t *button = &id(dhw_boost_btn);
    const bool enabled = boost || !stopped_();
    if (enabled == lv_obj_has_state(button, LV_STATE_DISABLED))
      lvgl::LvglComponent::lv_obj_set_state_value(button, LV_STATE_DISABLED, !enabled);
    set_border(button, enabled ? COLOR_HEATING : COLOR_LINE, 2);
    set_text_color(button, boost ? 0xFFFFFF : enabled ? COLOR_HEATING : COLOR_OFF);
    if (lv_obj_get_style_bg_opa(button, LV_PART_MAIN) != (boost ? LV_OPA_COVER : LV_OPA_TRANSP))
      lv_obj_set_style_bg_opa(button, boost ? LV_OPA_COVER : LV_OPA_TRANSP, LV_PART_MAIN);
    set_icon_text(&id(dhw_boost_btn_label), "\U000F14DE", boost ? oa_tr("Boost stoppen") : "Boost");
  }

  // Tank from 10 to 70 °C.
  static float level_(float temperature) {
    return std::isnan(temperature) ? 0.0f : std::min(std::max((temperature - 10.0f) / 60.0f, 0.0f), 1.0f);
  }

  void update_tank_(float temperature, float target) {
    lv_obj_t *line = &id(home_tank_target);
    set_visible(line, !std::isnan(target));
    const int y = this->tank_y_ + static_cast<int>((1.0f - level_(target)) * this->tank_h_) - 2;
    if (lv_obj_get_style_y(line, LV_PART_MAIN) != y)
      lv_obj_set_y(line, y);

    const int pos = static_cast<int>(std::lround((1.0f - level_(temperature)) * 250));
    if (pos == this->tank_pos_)
      return;
    this->tank_pos_ = pos;
    const bool active = this->mode_ == Mode::DHW || this->mode_ == Mode::HEATING || this->mode_ == Mode::COOLING;
    // Two stops at the water level make a hard edge between the empty and the filled part.
    lv_grad_dsc_t *grad = &id(home_tank_gradient);
    grad->stops[0].frac = pos;
    grad->stops[1].frac = pos + 1;
    grad->stops[1].color = lv_color_hex(active ? COLOR_DHW : 0x8DBBDF);
    grad->stops[2].color = lv_color_hex(active ? 0x5BA8E8 : 0xB4D3EA);
    lv_obj_set_style_bg_grad(&id(home_tank), grad, LV_PART_MAIN);
    lv_obj_invalidate(&id(home_tank));
  }

  void update_room_card_() {
    set_temperature(&id(home_room_value), id(effective_room_temperature).state, "-.-°C");
    set_temperature(&id(home_room_setpoint), target_room_temperature());
  }

  void update_flow_() {
    if (this->mode_ == Mode::NONE)
      return;
    set_temperature(&id(water_aanvoer_value), id(outlet_temperature_tuo).state);
    set_temperature(&id(water_retour_value), id(inlet_temperature_tui).state);
    // Tuo - Tui is negative while cooling works as it should.
    const float delta = id(heat_exchanger_delta_t).state;
    set_temperature(&id(water_delta_value), this->mode_ == Mode::COOLING ? -delta : delta);
  }

  static void set_tile_(lv_obj_t *tile, lv_obj_t *name, lv_obj_t *value, bool on, const char *text) {
    set_text_color(tile, on ? COLOR_NAVY : COLOR_OFF);
    set_text_color(name, on ? COLOR_MUTED : COLOR_OFF);
    set_text(value, text);
  }

  static void set_tile_(lv_obj_t *tile, lv_obj_t *name, lv_obj_t *value, float number, const char *format) {
    char buf[16];
    const bool on = number > 0;
    if (on)
      snprintf(buf, sizeof(buf), format, number);
    set_tile_(tile, name, value, on, on ? buf : oa_tr("Uit"));
  }

  void update_tiles_() {
    set_tile_(&id(tile_fan), &id(tile_fan_name), &id(tile_fan_value), id(fan_rpm_sensor).state, "%.0f RPM");
    set_tile_(&id(tile_pump), &id(tile_pump_name), &id(tile_pump_state), id(pump_p0_current_pwm_sensor).state, "%.0f%%");
    set_tile_(&id(tile_compressor), &id(tile_compressor_name), &id(tile_compressor_value),
              id(current_compressor_frequency).state, "%.0f Hz");
    auto on_off = [](bool on) { return on ? oa_tr("Aan") : oa_tr("Uit"); };
    const bool defrost = id(defrost_active_sensor).state;
    const bool heater = id(backup_heater_active_sensor).state;
    const bool baseplate = id(bottom_heater_active_sensor).state;
    set_tile_(&id(tile_defrost), &id(tile_defrost_name), &id(tile_defrost_state), defrost, on_off(defrost));
    set_tile_(&id(tile_backup_heater), &id(tile_backup_heater_name), &id(tile_backup_state), heater, on_off(heater));
    set_tile_(&id(tile_baseplate), &id(tile_baseplate_name), &id(tile_baseplate_state), baseplate, on_off(baseplate));

    // With a flow source a running pump shows the flow instead of its name.
    const float flow = id(active_water_flow).state;
    if (FlowSourceEnabled() && !std::isnan(flow) && id(pump_p0_current_pwm_sensor).state > 0) {
      char buf[24];
      snprintf(buf, sizeof(buf), oa_tr("%.0f l/u"), flow * 60.0f);
      set_text(&id(tile_pump_name), buf);
    } else {
      set_text(&id(tile_pump_name), oa_tr("Pomp"));
    }
  }

  // ── Graph card ──

  static lv_obj_t *make_axis_label_(lv_obj_t *card) {
    lv_obj_t *label = lv_label_create(card);
    lv_obj_set_style_text_font(label, id(font_text_20).get_lv_font(), 0);
    lv_obj_set_style_text_color(label, lv_color_hex(COLOR_MUTED), 0);
    return label;
  }

  // Created when the card is first shown: most installations have hot water and never need it.
  bool create_graph_() {
    if (this->graph_points_ != nullptr)
      return true;
    esphome::RAMAllocator<lv_point_precise_t> allocator;
    this->graph_points_ = allocator.allocate(GRAPH_POINTS + 6);
    if (this->graph_points_ == nullptr)
      return false;
    lv_obj_t *card = &id(home_graph_card);
    for (auto &line : this->graph_lines_) {
      line = make_line_(card, 1);
      lv_obj_set_style_line_rounded(line, false, 0);
      lv_obj_set_style_line_color(line, lv_color_hex(0xE3E8EF), 0);
      lv_obj_set_pos(line, GRAPH_X, GRAPH_Y);
    }
    lv_obj_set_style_line_color(this->graph_lines_[2], lv_color_hex(COLOR_OFF), 0);
    lv_obj_set_style_line_width(this->graph_lines_[2], 2, 0);
    lv_obj_set_style_line_dash_width(this->graph_lines_[2], 6, 0);
    lv_obj_set_style_line_dash_gap(this->graph_lines_[2], 6, 0);
    lv_obj_set_style_line_width(this->graph_lines_[3], 4, 0);
    lv_obj_set_style_line_rounded(this->graph_lines_[3], true, 0);
    for (auto &label : this->graph_labels_)
      label = make_axis_label_(card);
    lv_obj_set_pos(this->graph_labels_[0], 16, GRAPH_Y - 6);
    lv_obj_set_pos(this->graph_labels_[1], 16, GRAPH_Y + GRAPH_H - 18);
    lv_obj_set_pos(this->graph_labels_[2], GRAPH_X, GRAPH_Y + GRAPH_H + 10);
    lv_obj_set_align(this->graph_labels_[3], LV_ALIGN_BOTTOM_RIGHT);
    lv_obj_set_pos(this->graph_labels_[3], -16, -22);
    return true;
  }

  void update_graph_card_() {
    if (!this->create_graph_())
      return;
    this->graph_dirty_ = false;
    auto &history = openamber_graph::page().history();
    const int visible = std::min(history.size(), GRAPH_MINUTES);
    const float setpoint = id(current_setpoint).state;
    const int width = (this->mode_ == Mode::NONE ? EQUAL_W : SMALL_W) - GRAPH_X - 18;

    // Average per bucket, on a scale in steps of 10 °C.
    float low = std::isnan(setpoint) ? 1000 : setpoint, high = std::isnan(setpoint) ? -1000 : setpoint;
    lv_point_precise_t *points = this->graph_points_ + 6;
    float values[GRAPH_POINTS];
    int count = 0;
    constexpr int BUCKET = GRAPH_MINUTES / GRAPH_POINTS;
    for (int bucket = (visible - 1) / BUCKET; bucket >= 0 && visible > 0; bucket--) {
      int sum = 0, n = 0;
      for (int age = bucket * BUCKET; age < std::min((bucket + 1) * BUCKET, visible); age++) {
        const int16_t tc = history.at_age(age).tc;
        if (tc != openamber_graph::MISSING) {
          sum += tc;
          n++;
        }
      }
      if (n == 0)
        continue;
      values[count] = sum / 10.0f / n;
      low = std::min(low, values[count]);
      high = std::max(high, values[count]);
      points[count].x = width - 1 - bucket * (width - 1) / (GRAPH_POINTS - 1);
      count++;
    }
    if (low > high) {
      low = 20;
      high = 40;
    }
    low = std::floor(low / 10.0f) * 10.0f;
    high = std::max(low + 10.0f, std::ceil(high / 10.0f) * 10.0f);
    auto y_of = [&](float value) { return static_cast<lv_value_precise_t>((high - value) / (high - low) * GRAPH_H); };
    for (int i = 0; i < count; i++)
      points[i].y = y_of(values[i]);

    auto horizontal = [&](int index, float value) {
      lv_point_precise_t *p = this->graph_points_ + index * 2;
      p[0] = {0, y_of(value)};
      p[1] = {static_cast<lv_value_precise_t>(width - 1), y_of(value)};
      lv_line_set_points(this->graph_lines_[index], p, 2);
    };
    horizontal(0, high);
    horizontal(1, low);
    set_visible(this->graph_lines_[2], !std::isnan(setpoint));
    if (!std::isnan(setpoint))
      horizontal(2, setpoint);
    lv_obj_t *line = this->graph_lines_[3];
    set_visible(line, count >= 2);
    if (count >= 2)
      lv_line_set_points(line, points, count);
    const uint32_t color = this->mode_ == Mode::NONE ? 0x8A97A8 : this->mode_ == Mode::COOLING ? COLOR_NAVY : COLOR_HEATING;
    lv_obj_set_style_line_color(line, lv_color_hex(color), 0);

    char buf[16];
    snprintf(buf, sizeof(buf), "%.0f", high);
    set_text(this->graph_labels_[0], buf);
    snprintf(buf, sizeof(buf), "%.0f", low);
    set_text(this->graph_labels_[1], buf);
    snprintf(buf, sizeof(buf), oa_tr("-%d u"), GRAPH_MINUTES / 60);
    set_text(this->graph_labels_[2], buf);
    set_text(this->graph_labels_[3], oa_tr("nu"));
  }

  Mode mode_{Mode::NONE};
  bool dhw_{true};
  bool room_{false};
  bool dirty_{true};
  bool placed_{false};
  bool graph_dirty_{true};
  bool boost_shown_{false};
  int tank_h_{0}, tank_y_{0}, tank_pos_{-1};
  int loop_size_{0};
  uint8_t pipe_colors_{0};
  float curve_choice_{0.0f};
  lv_point_precise_t *graph_points_{nullptr};
  // Upper and lower grid line, setpoint, Tc.
  lv_obj_t *graph_lines_[4]{};
  // Upper and lower temperature, start and end of the time axis.
  lv_obj_t *graph_labels_[4]{};
};

inline Page &page() {
  static Page instance;
  return instance;
}

inline Header &header() {
  static Header instance;
  return instance;
}

}  // namespace openamber_home
