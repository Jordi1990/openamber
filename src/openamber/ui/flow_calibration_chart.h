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
#include <cstdio>
#include <cstring>

/// Pump curve chart on the flow calibration service page: flow (L/min) against pump P0 PWM (%).
/// The measured steps are dots with their flow above them, the curve between them is the interpolation the "Pompcurve" flow source uses, and the
/// part below the lowest measured step (extrapolated, down to the minimum PWM) is drawn lighter. A dashed vertical
/// line marks the minimum PWM at which the flow switch made.
namespace openamber_flow_cal_chart {

static constexpr float X_MIN_PCT = 30.0f;
static constexpr float X_MAX_PCT = 100.0f;
static constexpr int X_TICK_PCT = 10;
static constexpr int PAD_LEFT = 52;    // Room for the Y tick labels
static constexpr int PAD_RIGHT = 14;
static constexpr int PAD_TOP = 30;    // Room for the value of the highest step
static constexpr int PAD_BOTTOM = 30;  // Room for the X tick labels
static constexpr int MAX_STEPS = 8;
static constexpr int MAX_Y_TICKS = 7;
static constexpr int X_TICKS = static_cast<int>((X_MAX_PCT - X_MIN_PCT) / X_TICK_PCT) + 1;
static constexpr int CURVE_POINTS = MAX_STEPS + 1;

static constexpr uint32_t COLOR_AXIS = 0x9CA3AF;
static constexpr uint32_t COLOR_GRID = 0xE5E7EB;
static constexpr uint32_t COLOR_TICK = 0x6B7280;
static constexpr uint32_t COLOR_CURVE = 0x1F3B68;
static constexpr uint32_t COLOR_EXTRAPOLATED = 0x9DB0CF;
static constexpr uint32_t COLOR_MIN_PWM = 0xC2410C;

class Chart {
 public:
  /// Draws the chart into `plot`. pwm/flow hold the calibration steps (flow <= 0: no valid measurement), min_pwm is
  /// NAN when not measured, flow_at gives the interpolated flow at a PWM. Skips the work when nothing changed.
  void draw(lv_obj_t *plot, const float *pwm, const float *flow, int count, float min_pwm, float (*flow_at)(float)) {
    if (plot == nullptr || flow_at == nullptr)
      return;
    count = std::min(count, MAX_STEPS);
    lv_obj_update_layout(plot);
    const int width = lv_obj_get_content_width(plot);
    const int height = lv_obj_get_content_height(plot);
    if (width <= PAD_LEFT + PAD_RIGHT + 10 || height <= PAD_TOP + PAD_BOTTOM + 10)
      return;
    if (!this->changed_(plot, pwm, flow, count, min_pwm, width, height))
      return;
    this->create_(plot);

    const float plot_w = static_cast<float>(width - PAD_LEFT - PAD_RIGHT);
    const float plot_h = static_cast<float>(height - PAD_TOP - PAD_BOTTOM);
    const float y_bottom = static_cast<float>(height - PAD_BOTTOM);

    // Y axis: 0 up to the highest flow, rounded up to a whole tick.
    float max_flow = 0.0f;
    float lowest_pwm = NAN;
    for (int i = 0; i < count; i++) {
      if (!(flow[i] > 0.0f))
        continue;
      max_flow = std::max(max_flow, flow[i]);
      if (!std::isfinite(lowest_pwm) || pwm[i] < lowest_pwm)
        lowest_pwm = pwm[i];
    }
    float tick = 1.0f;
    for (float candidate : {1.0f, 2.0f, 5.0f, 10.0f, 20.0f, 50.0f}) {
      tick = candidate;
      if (std::ceil(max_flow / candidate) <= MAX_Y_TICKS - 1)
        break;
    }
    const int y_ticks = std::max(1, static_cast<int>(std::ceil(max_flow / tick)));
    const float y_max = y_ticks * tick;

    auto x_of = [&](float p) {
      const float clamped = std::max(X_MIN_PCT, std::min(X_MAX_PCT, p));
      return PAD_LEFT + (clamped - X_MIN_PCT) / (X_MAX_PCT - X_MIN_PCT) * plot_w;
    };
    auto y_of = [&](float f) {
      const float clamped = std::max(0.0f, std::min(y_max, f));
      return y_bottom - clamped / y_max * plot_h;
    };

    // Horizontal grid lines and Y tick labels.
    for (int i = 0; i < MAX_Y_TICKS; i++) {
      if (i > y_ticks) {
        lv_obj_add_flag(this->grid_[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(this->y_labels_[i], LV_OBJ_FLAG_HIDDEN);
        continue;
      }
      const float y = y_of(i * tick);
      this->grid_pts_[i][0] = {static_cast<lv_value_precise_t>(PAD_LEFT), static_cast<lv_value_precise_t>(y)};
      this->grid_pts_[i][1] = {static_cast<lv_value_precise_t>(width - PAD_RIGHT), static_cast<lv_value_precise_t>(y)};
      lv_line_set_points(this->grid_[i], this->grid_pts_[i], 2);
      lv_obj_set_style_line_color(this->grid_[i], lv_color_hex(i == 0 ? COLOR_AXIS : COLOR_GRID), 0);
      lv_obj_set_style_line_width(this->grid_[i], i == 0 ? 2 : 1, 0);
      lv_obj_remove_flag(this->grid_[i], LV_OBJ_FLAG_HIDDEN);

      lv_label_set_text_fmt(this->y_labels_[i], "%d", static_cast<int>(std::lround(i * tick)));
      lv_obj_update_layout(this->y_labels_[i]);
      lv_obj_set_pos(this->y_labels_[i], PAD_LEFT - 8 - lv_obj_get_width(this->y_labels_[i]),
                     static_cast<int>(y) - lv_obj_get_height(this->y_labels_[i]) / 2);
      lv_obj_remove_flag(this->y_labels_[i], LV_OBJ_FLAG_HIDDEN);
    }

    // Y axis and X tick labels.
    this->axis_pts_[0] = {static_cast<lv_value_precise_t>(PAD_LEFT), static_cast<lv_value_precise_t>(PAD_TOP)};
    this->axis_pts_[1] = {static_cast<lv_value_precise_t>(PAD_LEFT), static_cast<lv_value_precise_t>(y_bottom)};
    lv_line_set_points(this->y_axis_, this->axis_pts_, 2);
    for (int i = 0; i < X_TICKS; i++) {
      const int p = static_cast<int>(X_MIN_PCT) + i * X_TICK_PCT;
      if (i == X_TICKS - 1)
        lv_label_set_text_fmt(this->x_labels_[i], "%d%%", p);
      else
        lv_label_set_text_fmt(this->x_labels_[i], "%d", p);
      lv_obj_update_layout(this->x_labels_[i]);
      const int label_w = lv_obj_get_width(this->x_labels_[i]);
      int x = static_cast<int>(x_of(static_cast<float>(p))) - label_w / 2;
      x = std::min(x, width - label_w);
      lv_obj_set_pos(this->x_labels_[i], x, static_cast<int>(y_bottom) + 4);
    }

    // Curve: the flow source interpolates linearly between the measured steps, so the steps themselves are the
    // corner points. Below the lowest measured step it extrapolates, down to the minimum PWM.
    uint32_t curve_n = 0, extra_n = 0;
    if (std::isfinite(lowest_pwm)) {
      if (std::isfinite(min_pwm) && min_pwm < lowest_pwm) {
        const float start = std::max(X_MIN_PCT, min_pwm);
        const float f = flow_at(start);
        if (std::isfinite(f)) {
          this->extra_pts_[extra_n++] = {static_cast<lv_value_precise_t>(x_of(start)),
                                         static_cast<lv_value_precise_t>(y_of(f))};
          this->extra_pts_[extra_n++] = {static_cast<lv_value_precise_t>(x_of(lowest_pwm)),
                                         static_cast<lv_value_precise_t>(y_of(flow_at(lowest_pwm)))};
        }
      }
      // Valid steps in ascending PWM order.
      int order[MAX_STEPS];
      int valid = 0;
      for (int i = 0; i < count; i++)
        if (flow[i] > 0.0f)
          order[valid++] = i;
      std::sort(order, order + valid, [&](int a, int b) { return pwm[a] < pwm[b]; });
      for (int k = 0; k < valid; k++)
        this->curve_pts_[curve_n++] = {static_cast<lv_value_precise_t>(x_of(pwm[order[k]])),
                                       static_cast<lv_value_precise_t>(y_of(flow[order[k]]))};
      // Above the highest step the flow stays at that step's flow.
      const float highest_pwm = valid > 0 ? pwm[order[valid - 1]] : X_MAX_PCT;
      if (valid > 0 && highest_pwm < X_MAX_PCT)
        this->curve_pts_[curve_n++] = {static_cast<lv_value_precise_t>(x_of(X_MAX_PCT)),
                                       static_cast<lv_value_precise_t>(y_of(flow[order[valid - 1]]))};
    }
    set_line_(this->extra_line_, this->extra_pts_, extra_n);
    set_line_(this->curve_line_, this->curve_pts_, curve_n);

    // Measured steps.
    for (int i = 0; i < MAX_STEPS; i++) {
      if (i >= count || !(flow[i] > 0.0f)) {
        lv_obj_add_flag(this->dots_[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(this->values_[i], LV_OBJ_FLAG_HIDDEN);
        continue;
      }
      lv_obj_set_pos(this->dots_[i], static_cast<int>(x_of(pwm[i])) - DOT_SIZE / 2,
                     static_cast<int>(y_of(flow[i])) - DOT_SIZE / 2);
      lv_obj_remove_flag(this->dots_[i], LV_OBJ_FLAG_HIDDEN);

      lv_label_set_text_fmt(this->values_[i], "%.1f", static_cast<double>(flow[i]));
      lv_obj_update_layout(this->values_[i]);
      const int value_w = lv_obj_get_width(this->values_[i]);
      int value_x = static_cast<int>(x_of(pwm[i])) - value_w / 2;
      value_x = std::max(PAD_LEFT + 2, std::min(value_x, width - value_w));
      lv_obj_set_pos(this->values_[i], value_x,
                     static_cast<int>(y_of(flow[i])) - DOT_SIZE / 2 - 2 - lv_obj_get_height(this->values_[i]));
      lv_obj_remove_flag(this->values_[i], LV_OBJ_FLAG_HIDDEN);
    }

    // Minimum PWM marker.
    if (std::isfinite(min_pwm)) {
      const float x = x_of(min_pwm);
      this->min_pts_[0] = {static_cast<lv_value_precise_t>(x), static_cast<lv_value_precise_t>(PAD_TOP)};
      this->min_pts_[1] = {static_cast<lv_value_precise_t>(x), static_cast<lv_value_precise_t>(y_bottom)};
      lv_line_set_points(this->min_line_, this->min_pts_, 2);
      lv_obj_remove_flag(this->min_line_, LV_OBJ_FLAG_HIDDEN);
      lv_label_set_text_fmt(this->min_label_, "Min. %.0f%%", static_cast<double>(min_pwm));
      lv_obj_set_pos(this->min_label_, static_cast<int>(x) + 6, 0);
      lv_obj_remove_flag(this->min_label_, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_add_flag(this->min_line_, LV_OBJ_FLAG_HIDDEN);
      lv_obj_add_flag(this->min_label_, LV_OBJ_FLAG_HIDDEN);
    }
  }

 private:
  static constexpr int DOT_SIZE = 12;

  static void set_line_(lv_obj_t *line, lv_point_precise_t *points, uint32_t count) {
    if (count >= 2) {
      lv_line_set_points(line, points, count);
      lv_obj_remove_flag(line, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_add_flag(line, LV_OBJ_FLAG_HIDDEN);
    }
  }

  static lv_obj_t *make_line_(lv_obj_t *parent, uint32_t color, int width) {
    lv_obj_t *line = lv_line_create(parent);
    lv_obj_set_pos(line, 0, 0);
    lv_obj_set_style_line_color(line, lv_color_hex(color), 0);
    lv_obj_set_style_line_width(line, width, 0);
    lv_obj_set_style_line_rounded(line, true, 0);
    lv_obj_remove_flag(line, LV_OBJ_FLAG_CLICKABLE);
    return line;
  }

  static lv_obj_t *make_label_(lv_obj_t *parent, uint32_t color) {
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_style_text_font(label, id(font_text_20).get_lv_font(), 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    return label;
  }

  bool changed_(lv_obj_t *plot, const float *pwm, const float *flow, int count, float min_pwm, int width, int height) {
    bool changed = !this->created_ || plot != this->plot_ || width != this->width_ || height != this->height_ ||
                   count != this->count_;
    for (int i = 0; i < count && !changed; i++)
      changed = pwm[i] != this->pwm_[i] || flow[i] != this->flow_[i];
    if (!changed)
      changed = std::isfinite(min_pwm) != std::isfinite(this->min_pwm_) ||
                (std::isfinite(min_pwm) && min_pwm != this->min_pwm_);
    if (changed) {
      this->width_ = width;
      this->height_ = height;
      this->count_ = count;
      this->min_pwm_ = min_pwm;
      for (int i = 0; i < count; i++) {
        this->pwm_[i] = pwm[i];
        this->flow_[i] = flow[i];
      }
    }
    return changed;
  }

  void create_(lv_obj_t *plot) {
    if (this->created_ && plot == this->plot_)
      return;
    this->plot_ = plot;
    for (int i = 0; i < MAX_Y_TICKS; i++) {
      this->grid_[i] = make_line_(plot, COLOR_GRID, 1);
      lv_obj_set_style_line_rounded(this->grid_[i], false, 0);
      this->y_labels_[i] = make_label_(plot, COLOR_TICK);
    }
    this->y_axis_ = make_line_(plot, COLOR_AXIS, 2);
    for (int i = 0; i < X_TICKS; i++)
      this->x_labels_[i] = make_label_(plot, COLOR_TICK);

    this->min_line_ = make_line_(plot, COLOR_MIN_PWM, 2);
    lv_obj_set_style_line_rounded(this->min_line_, false, 0);
    lv_obj_set_style_line_dash_width(this->min_line_, 6, 0);
    lv_obj_set_style_line_dash_gap(this->min_line_, 5, 0);
    this->min_label_ = make_label_(plot, COLOR_MIN_PWM);

    this->extra_line_ = make_line_(plot, COLOR_EXTRAPOLATED, 4);
    this->curve_line_ = make_line_(plot, COLOR_CURVE, 4);
    for (int i = 0; i < MAX_STEPS; i++) {
      lv_obj_t *dot = lv_obj_create(plot);
      lv_obj_remove_style_all(dot);
      lv_obj_set_size(dot, DOT_SIZE, DOT_SIZE);
      lv_obj_set_style_radius(dot, LV_RADIUS_CIRCLE, 0);
      lv_obj_set_style_bg_color(dot, lv_color_hex(0xFFFFFF), 0);
      lv_obj_set_style_bg_opa(dot, LV_OPA_COVER, 0);
      lv_obj_set_style_border_color(dot, lv_color_hex(COLOR_CURVE), 0);
      lv_obj_set_style_border_width(dot, 3, 0);
      lv_obj_remove_flag(dot, LV_OBJ_FLAG_CLICKABLE);
      lv_obj_remove_flag(dot, LV_OBJ_FLAG_SCROLLABLE);
      this->dots_[i] = dot;
      this->values_[i] = make_label_(plot, COLOR_CURVE);
    }
    this->created_ = true;
  }

  bool created_ = false;
  lv_obj_t *plot_ = nullptr;
  int width_ = 0, height_ = 0, count_ = 0;
  float pwm_[MAX_STEPS] = {};
  float flow_[MAX_STEPS] = {};
  float min_pwm_ = NAN;

  lv_obj_t *grid_[MAX_Y_TICKS] = {};
  lv_obj_t *y_labels_[MAX_Y_TICKS] = {};
  lv_obj_t *x_labels_[X_TICKS] = {};
  lv_obj_t *y_axis_ = nullptr;
  lv_obj_t *curve_line_ = nullptr;
  lv_obj_t *extra_line_ = nullptr;
  lv_obj_t *min_line_ = nullptr;
  lv_obj_t *min_label_ = nullptr;
  lv_obj_t *dots_[MAX_STEPS] = {};
  lv_obj_t *values_[MAX_STEPS] = {};

  lv_point_precise_t grid_pts_[MAX_Y_TICKS][2];
  lv_point_precise_t axis_pts_[2];
  lv_point_precise_t min_pts_[2];
  lv_point_precise_t curve_pts_[CURVE_POINTS];
  lv_point_precise_t extra_pts_[2];
};

inline Chart &chart() {
  static Chart instance;
  return instance;
}

}  // namespace openamber_flow_cal_chart
