#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace esphome::bike_controller {
// Resistance controller core without hardware dependencies. Output is a
// target actuator position in percent of the calibrated travel; the actuator
// package maps it to pulses or steps. All defaults are starting points for
// commissioning, not calibrated values.
//
// Three modes, each with its own state:
// - Manual: LEVELS resistance levels, evenly spaced over the travel; local
//   buttons step one level. Used without Zwift.
// - Simulation: Zwift's grade on top of a gear. The gearbox is Zwift's 24
//   virtual-shifting ratios (x10000): on the flat a gear's position is linear
//   in log(ratio) between gear_low (gear 1) and gear_high (gear 24), and each
//   grade % adds sim_gain. Local buttons shift gears; Zwift's virtual
//   shifting can set the gear from its ratio instead.
// - ERG: follows Zwift's power target with a learned model of the brake
//   (see ErgModel): the actuator goes straight to the position the model
//   gives for the target at the current cadence, and each time the power has
//   settled away from the target the model is corrected where the actuator
//   stands. Only ERG teaches the model: in Manual the rider's cadence and
//   effort wander too much for the power to belong to the position.
//   Local buttons do nothing, so they cannot fight Zwift.
// The base mode, Manual or Simulation, is chosen locally (Manual by default).
// Zwift's power target switches to ERG; when Zwift leaves ERG (it sends
// simulation parameters instead, or stops) the base mode returns. Zwift's
// grade is applied only in Simulation.
constexpr int LEVELS = 24;
constexpr int GEARS = 24;
constexpr uint16_t GEAR_RATIOS[GEARS] = {7500, 8700, 9900, 11100, 12300, 13800, 15300, 16800,
                                         18600, 20400, 22200, 24000, 26100, 28200, 30300, 32400,
                                         34900, 37400, 39900, 42400, 45400, 48400, 51400, 54900};
// The brake as ERG sees it: ln(power) at REFERENCE_CADENCE at ERG_POINTS
// evenly spaced positions, rising along the travel. Power grows with cadence
// to erg_cadence_exponent (about 1.25 measured on this bike: less than the
// square of an ideal eddy brake), which is how measurements and targets are
// moved to the reference cadence. Each point also has a confidence: measured near
// it (1) or never (0). Points without confidence follow the measured ones
// (interpolated between them, or the starting shape beyond them), so two
// measurements already give a usable slope and corrections stay local. Each
// point also counts the steady measurements near it: the more it has, the
// less one more moves it, so a learned model only drifts slowly. Errors while
// riding are taken by a fast trim on top of the model instead, which is never
// stored. The model reaches past the calibrated end, to MODEL_TOP % of the
// travel, so the range in use can be widened at runtime (set_range) while the
// model's points stay where they are.
constexpr int ERG_POINTS = 29;
constexpr float ERG_STEP = 5;                              // % of travel between model points
constexpr float MODEL_TOP = (ERG_POINTS - 1) * ERG_STEP;  // 140 %
constexpr float REFERENCE_CADENCE = 80;
struct ErgModel {
  std::array<float, ERG_POINTS> level{};
  std::array<float, ERG_POINTS> confidence{};
  std::array<float, ERG_POINTS> samples{};
  bool operator==(const ErgModel &other) const {
    return level == other.level && confidence == other.confidence && samples == other.samples;
  }
};

struct Settings {
  float min_position{0}, max_position{100};  // range in use, within 0 to MODEL_TOP
  float gear_low{0}, gear_high{75};    // % at gear 1 and gear 24 on the flat
  float sim_gain{4};                   // % per grade %
  int start_gear{8};                   // Zwift's starting gear
  // Starting model before anything is learned: power at REFERENCE_CADENCE at
  // every tenth of the travel, exponential in between and continuing the
  // last tenth's rise past 100 %.
  std::array<float, 11> erg_model{20, 27, 37, 50, 67, 90, 122, 164, 221, 298, 400};
  float erg_learn{0.15f};              // share of a model error corrected per step, at first
  float erg_settle{4};                 // s at one position before its power counts
  float erg_deadband{0.04f};           // relative power error left alone
  float erg_rate{30};                  // max % per second
  float erg_min_cadence{30};           // RPM; below this ERG holds position
  float erg_cadence_exponent{1.25f};   // power ~ cadence^this at one position
  float power_filter_s{1.0f};          // power low-pass time constant
  uint32_t stale_ms{3000};             // measurements older than this are ignored
};

enum class Mode : uint8_t { MANUAL, SIMULATION, ERG };

class Controller {
 public:
  explicit Controller(const Settings &settings = {}) : s_(settings), position_(settings.min_position),
                                                         gear_(std::clamp(settings.start_gear, 1, GEARS)) {
    reset_erg_model();
  }

  // The actuator stays disabled (NaN output) until its position is known.
  void set_homed(bool homed) { homed_ = homed; }
  bool enabled() const { return homed_; }

  // Local buttons: one level (Manual) or one gear (Simulation); ignored in ERG.
  void shift(int direction) {
    if (mode_ == Mode::MANUAL) level_ = std::clamp(level_ + direction, 1, LEVELS);
    else if (mode_ == Mode::SIMULATION) gear_ = std::clamp(gear_ + direction, 1, GEARS);
  }
  // Zwift's virtual shifting: its current gear ratio (e.g. 1.68 = gear 8).
  void set_gear_ratio(float ratio) {
    if (!(ratio > 0)) return;
    int best = 1;
    for (int g = 2; g <= GEARS; ++g)
      if (std::fabs(std::log(GEAR_RATIOS[g - 1] / 10000.0f / ratio)) <
          std::fabs(std::log(GEAR_RATIOS[best - 1] / 10000.0f / ratio))) best = g;
    gear_ = best;
  }
  // The part of the travel Manual's levels, ERG and Simulation use, in % of
  // the calibrated travel: 0 to MODEL_TOP, above 100 % pulling past the
  // calibrated end. The model and the Manual level stay. Refused (false)
  // outside 0 to MODEL_TOP or narrower than 10 %.
  bool set_range(float min_position, float max_position) {
    if (!(min_position >= 0 && max_position <= MODEL_TOP && max_position - min_position >= 10)) return false;
    s_.min_position = min_position;
    s_.max_position = max_position;
    return true;
  }
  float min_position() const { return s_.min_position; }
  float max_position() const { return s_.max_position; }
  // Position of a Manual level (1-LEVELS).
  float level_position(int level) const {
    return s_.min_position + span_() * (std::clamp(level, 1, LEVELS) - 1) / (LEVELS - 1);
  }
  // Flat-road position of a gear (1-GEARS).
  float gear_position(int gear) const {
    gear = std::clamp(gear, 1, GEARS);
    float span = std::log(float(GEAR_RATIOS[GEARS - 1]) / GEAR_RATIOS[0]);
    return s_.gear_low + (s_.gear_high - s_.gear_low) * std::log(float(GEAR_RATIOS[gear - 1]) / GEAR_RATIOS[0]) / span;
  }

  // Manual at the level nearest to a position (%); NaN keeps the current load.
  void set_manual(float position) { enter_manual_(position); }
  // The base mode (MANUAL or SIMULATION); takes effect now unless in ERG.
  void set_base_mode(Mode base) {
    if (base == Mode::ERG) return;
    base_ = base;
    if (mode_ != Mode::ERG) enter_base_();
  }
  Mode base_mode() const { return base_; }
  // Grade for Simulation without Zwift (testing); Zwift's grade overrides it.
  void set_grade(float grade) { if (std::isfinite(grade)) grade_ = grade; }

  // Zwift (FTMS) commands.
  void target_resistance(float level) { enter_manual_(s_.min_position + level / 100.0f * span_()); }
  void simulation(float grade) {
    set_grade(grade);
    if (mode_ == Mode::ERG) enter_base_();  // Zwift's ERG toggle went off
  }
  void target_power(float watts) {
    if (!std::isfinite(watts) || watts < 0) return;
    if (mode_ != Mode::ERG) {
      mode_ = Mode::ERG;
      entering_ = true;
    }
    // A big drop (an interval ending) starts a recovery; a rise ends it.
    if (watts < target_power_ * RECOVERY_DROP) recovery_pending_ = true;
    else if (watts > target_power_) recovery_pending_ = recovering_ = false;
    float jump = std::log(std::max(watts, 1.0f) / std::max(target_power_, 1.0f));
    if (std::fabs(jump) > TARGET_JUMP) {
      target_jumped_ = true;
      jumped_down_ = jump < 0;
    }
    target_power_ = watts;
  }
  // Zwift stopped or disconnected: back to the base mode.
  void control_stop() { if (mode_ == Mode::ERG) enter_base_(); }

  // Measurements from the power meter; NaN marks a lost source.
  void measurement(float watts, float cadence, uint32_t now) {
    if (!std::isfinite(watts)) { measured_ = false; return; }
    float dt = measured_ ? (now - measured_ms_) / 1000.0f : 0;
    float alpha = dt > 0 ? 1 - std::exp(-dt / s_.power_filter_s) : 1;
    power_ = measured_ ? power_ + alpha * (watts - power_) : watts;
    cadence_ = cadence;
    // Targets follow the cadence through the same filter, without jitter.
    if (!std::isfinite(cadence) || !measured_ || !std::isfinite(smooth_cadence_)) smooth_cadence_ = cadence;
    else smooth_cadence_ += alpha * (cadence - smooth_cadence_);
    if (!std::isfinite(cadence) || !std::isfinite(slow_cadence_) || dt <= 0) slow_cadence_ = cadence;
    else slow_cadence_ += (1 - std::exp(-dt / SLOW_CADENCE_S)) * (cadence - slow_cadence_);
    if (!(std::fabs(cadence - slow_cadence_) <= TRIM_RPM) || dt <= 0) cadence_steady_from_ = now;
    measured_ = true;
    measured_ms_ = now;
    window_.add(watts, cadence, now - settled_from_ >= static_cast<uint32_t>(s_.erg_settle * 500));
  }

  // Advances the controller; call periodically (e.g. every 250 ms).
  float update(uint32_t now) {
    float dt = updated_ ? std::min((now - updated_ms_) / 1000.0f, 1.0f) : 0;
    updated_ = true;
    updated_ms_ = now;
    switch (mode_) {
      case Mode::MANUAL: position_ = clamp_(level_position(level_)); break;
      case Mode::SIMULATION: position_ = clamp_(gear_position(gear_) + grade_ * s_.sim_gain); break;
      case Mode::ERG: regulate_(dt, now); break;
    }
    return position();
  }

  float position() const { return homed_ ? position_ : NAN; }
  Mode mode() const { return mode_; }
  int level() const { return level_; }
  int gear() const { return gear_; }
  // The step the buttons move in the current mode: level or gear (0 in ERG).
  int step() const { return mode_ == Mode::MANUAL ? level_ : mode_ == Mode::SIMULATION ? gear_ : 0; }
  float grade() const { return grade_; }
  float target_power() const { return mode_ == Mode::ERG ? target_power_ : NAN; }
  float filtered_power(uint32_t now) const { return fresh_(now) ? power_ : NAN; }
  // True while ERG holds position because feedback is missing or too slow.
  bool erg_holding() const { return mode_ == Mode::ERG && holding_; }

  // The learned brake model, for keeping it between rides. A stored model
  // that is not finite and rising, has confidences outside 0-1 or negative
  // sample counts, is refused (returns false).
  const ErgModel &erg_model() const { return model_; }
  uint32_t erg_model_version() const { return model_version_; }
  bool set_erg_model(const ErgModel &model) {
    for (int i = 0; i < ERG_POINTS; ++i) {
      if (!std::isfinite(model.level[i]) || (i > 0 && !(model.level[i] > model.level[i - 1]))) return false;
      if (!(model.confidence[i] >= 0 && model.confidence[i] <= 1)) return false;
      if (!(model.samples[i] >= 0 && std::isfinite(model.samples[i]))) return false;
    }
    model_ = model;
    return true;
  }
  // A model stored by older firmware with fewer points (`n`, from 0 % on the
  // same grid): the points past them follow as if never measured.
  bool set_erg_model_prefix(const float *level, const float *confidence, const float *samples, int n) {
    if (n < 2 || n > ERG_POINTS) return false;
    for (int i = 0; i < n; ++i) {
      if (!std::isfinite(level[i]) || (i > 0 && !(level[i] > level[i - 1]))) return false;
      if (!(confidence[i] >= 0 && confidence[i] <= 1) || !(samples[i] >= 0 && std::isfinite(samples[i]))) return false;
    }
    for (int i = 0; i < ERG_POINTS; ++i) {
      model_.level[i] = i < n ? level[i] : starting_level_(i);
      model_.confidence[i] = i < n ? confidence[i] : 0;
      model_.samples[i] = i < n ? samples[i] : 0;
    }
    follow_();
    for (int j = n; j < ERG_POINTS; ++j) model_.level[j] = std::max(model_.level[j], model_.level[j - 1] + MODEL_STEP);
    ++model_version_;
    return true;
  }
  void reset_erg_model() {
    for (int i = 0; i < ERG_POINTS; ++i) {
      model_.level[i] = starting_level_(i);
      model_.confidence[i] = 0;
      model_.samples[i] = 0;
    }
    ++model_version_;
  }
  // The model's power (W) at a position (%) and cadence, and the position
  // that gives a power at a cadence.
  float model_power(float position, float cadence) const { return std::exp(model_at_(position) + cadence_term_(cadence)); }
  float model_position(float watts, float cadence) const { return position_for_(normalised_(watts, cadence)); }
  // The trim on top of the model while riding ERG (ln of power: +0.1 means
  // the brake gives about 10 % more than the model says).
  float erg_trim() const { return trim_; }
  // The last model correction, for logging: where, from what measurement,
  // and the model's power there before and after (W at the measured cadence).
  struct Correction { float position, watts, cadence, before, after; };
  const Correction &last_correction() const { return correction_; }

 private:
  float span_() const { return s_.max_position - s_.min_position; }
  float clamp_(float position) const { return std::clamp(position, s_.min_position, s_.max_position); }
  bool fresh_(uint32_t now) const { return measured_ && now - measured_ms_ <= s_.stale_ms; }
  // Manual continues at about the current load; Simulation keeps its gear.
  void enter_base_() {
    holding_ = false;
    if (base_ == Mode::SIMULATION) mode_ = Mode::SIMULATION;
    else if (mode_ != Mode::MANUAL) enter_manual_(position_);
  }
  void enter_manual_(float position) {
    mode_ = Mode::MANUAL;
    holding_ = false;
    if (!std::isfinite(position)) position = position_;
    level_ = 1 + static_cast<int>(std::lround((clamp_(position) - s_.min_position) / span_() * (LEVELS - 1)));
  }
  static constexpr float MODEL_STEP = 0.01f;   // least rise of ln(power) between points
  static constexpr float SETTLED_BAND = 1.0f;  // % of movement that still counts as standing
  static constexpr float LEARN_WIDTH = 0.9f;   // model points a correction reaches (Gaussian)
  static constexpr float SURE = 0.5f;          // confidence of a measured point
  // A settled position only teaches the model when the rider was steady:
  // while the cadence swings (an interval starting, a sprint spinning the
  // flywheel up) the pedals' power does not belong to the position. Cadence
  // counts over the whole settling time, power over its second half, after
  // the pedals have caught up with the last move; the correction uses the
  // mean power of that half. One correction moves the model by at most
  // MAX_CORRECTION. Nothing is learned for JUMP_HOLD_MS after the target
  // jumps by more than TARGET_JUMP (ln): the rider spins up into an interval
  // or the flywheel carries the legs out of one, and the pedals' power then
  // has little to do with the brake even while it looks steady.
  static constexpr float STEADY_RPM = 6, STEADY_POWER = 1.3f, MAX_CORRECTION = 0.5f, TARGET_JUMP = 0.2f;
  static constexpr uint32_t JUMP_HOLD_MS = 15000;
  // A point's learning share is erg_learn * LEARN_SAMPLES / (LEARN_SAMPLES +
  // its steady measurements), but not below LEARN_FLOOR.
  static constexpr float LEARN_SAMPLES = 20, LEARN_FLOOR = 0.02f;
  // The trim follows the model's error with time constant TRIM_TAU_S: the
  // power against the model at the position TRIM_DELAY_MS ago (the actuator
  // and the power meter lag behind), from TRIM_HOLD_MS after a target jump
  // (the spin-up), and once the cadence has stayed within TRIM_RPM of its
  // slow mean for TRIM_STEADY_MS (a surge or a slowdown shows the flywheel, not
  // the brake, until the power meter has caught up with its end). A target
  // jump starts it again from 0, since the error
  // is a different one elsewhere on the travel; it rests during a recovery,
  // where the legs' power does not belong to the brake. After a jump down it
  // waits TRIM_DOWN_HOLD_MS: the legs ease off out of the hard step and the
  // power dips below the brake for some 10 s; trimming that dip away left
  // the brake too heavy once the legs came back.
  static constexpr float TRIM_TAU_S = 6, TRIM_LIMIT = 0.5f, TRIM_RPM = 3, SLOW_CADENCE_S = 3;
  static constexpr uint32_t TRIM_DELAY_MS = 3000, TRIM_HOLD_MS = 4000, TRIM_STEADY_MS = 3000;
  static constexpr uint32_t TRIM_DOWN_HOLD_MS = 12000;
  static constexpr int PAST = 20;  // positions kept, one per update (250 ms)
  // For RECOVERY_MS after the target drops below RECOVERY_DROP of what it
  // was, the brake is set as if the cadence were at least REFERENCE_CADENCE:
  // tired legs slowing down then lose some power instead of meeting a brake
  // that tightens as they slow (and slows them further). Over the next
  // RECOVERY_FADE_MS that floor fades out, so a cadence still low then does
  // not snap the brake shut.
  static constexpr float RECOVERY_DROP = 0.6f;
  static constexpr uint32_t RECOVERY_MS = 30000, RECOVERY_FADE_MS = 30000;
  struct Window {
    float power_min, power_max, power_sum, cadence_min, cadence_max;
    int samples, late_samples;
    void clear() {
      power_min = cadence_min = INFINITY;
      power_max = cadence_max = -INFINITY;
      power_sum = 0;
      samples = late_samples = 0;
    }
    float late_power() const { return late_samples ? power_sum / late_samples : NAN; }
    void add(float watts, float cadence, bool late) {
      cadence_min = std::min(cadence_min, cadence);
      cadence_max = std::max(cadence_max, cadence);
      ++samples;
      if (!late) return;
      power_min = std::min(power_min, watts);
      power_max = std::max(power_max, watts);
      power_sum += watts;
      ++late_samples;
    }
    bool steady() const {
      return late_samples >= 1 && cadence_max - cadence_min <= STEADY_RPM &&
             power_max <= std::max(power_min, 1.0f) * STEADY_POWER;
    }
  };
  void restart_(uint32_t now) {
    settled_from_ = now;
    window_.clear();
  }
  void correct_(float watts, float share) {
    float before = model_power(position_, smooth_cadence_);
    float delta = share * (normalised_(watts, smooth_cadence_) - model_at_(position_));
    float was = model_at_(position_);
    learn_(position_, std::clamp(delta, -MAX_CORRECTION, MAX_CORRECTION));
    trim_ -= model_at_(position_) - was;  // the model now holds that part
    correction_ = {position_, watts, smooth_cadence_, before, model_power(position_, smooth_cadence_)};
  }

  // ln(power) moved to the reference cadence.
  float cadence_term_(float cadence) const {
    return s_.erg_cadence_exponent * std::log(std::max(cadence, 1.0f) / REFERENCE_CADENCE);
  }
  float normalised_(float watts, float cadence) const { return std::log(std::max(watts, 1.0f)) - cadence_term_(cadence); }
  // Fractional model point (0 to ERG_POINTS - 1) of a position.
  float point_(float position) const { return std::clamp(position, 0.0f, MODEL_TOP) / ERG_STEP; }
  // The starting model: exponential between the configured powers, kept
  // rising by at least MODEL_STEP per point.
  float starting_level_(int i) const {
    constexpr int N = std::tuple_size<decltype(Settings::erg_model)>::value;
    float level = 0;
    for (int j = 0; j <= i; ++j) {
      float u = j * ERG_STEP * (N - 1) / 100;
      int k = std::min(static_cast<int>(u), N - 2);
      float a = std::log(std::max(s_.erg_model[k], 1.0f)), b = std::log(std::max(s_.erg_model[k + 1], 1.0f));
      float here = a + (b - a) * (u - k);
      level = j == 0 ? here : std::max(here, level + MODEL_STEP);
    }
    return level;
  }
  float model_at_(float position) const {
    const auto &m = model_.level;
    float u = point_(position);
    int i = std::min(static_cast<int>(u), ERG_POINTS - 2);
    return m[i] + (m[i + 1] - m[i]) * (u - i);
  }
  float position_for_(float level) const {
    const auto &m = model_.level;
    if (level <= m.front()) return s_.min_position;
    if (level >= m.back()) return s_.max_position;
    int i = 0;
    while (level >= m[i + 1]) ++i;
    return clamp_((i + (level - m[i]) / (m[i + 1] - m[i])) * ERG_STEP);
  }
  // Moves the model by `delta` at a position, at the nearest points (so a
  // correction does not undo what is known further away), raises their
  // confidence, lets the points without confidence follow, and keeps the
  // model rising.
  void learn_(float position, float delta) {
    if (!std::isfinite(delta) || delta == 0) return;
    auto &m = model_.level;
    auto &sure = model_.confidence;
    float u = point_(position), weights[ERG_POINTS];
    for (int j = 0; j < ERG_POINTS; ++j) weights[j] = std::exp(-(j - u) * (j - u) / (LEARN_WIDTH * LEARN_WIDTH));
    int i = std::min(static_cast<int>(u), ERG_POINTS - 2);
    float here = weights[i] + (weights[i + 1] - weights[i]) * (u - i);
    for (int j = 0; j < ERG_POINTS; ++j) {
      m[j] = std::clamp(m[j] + delta * weights[j] / here, 0.0f, 9.0f);
      sure[j] = std::min(1.0f, sure[j] + weights[j]);
    }
    follow_();
    // Keep the point nearest to the position and push the others apart from
    // it: anchoring on the lower point let a point just above the position
    // be pushed back up, so a correction could move the model the wrong way.
    int k = std::clamp(static_cast<int>(std::lround(u)), 0, ERG_POINTS - 1);
    for (int j = k + 1; j < ERG_POINTS; ++j) m[j] = std::max(m[j], m[j - 1] + MODEL_STEP);
    for (int j = k - 1; j >= 0; --j) m[j] = std::min(m[j], m[j + 1] - MODEL_STEP);
    ++model_version_;
  }
  // Points without confidence follow the measured ones: between two they
  // are interpolated; beyond the last one they take its shift from the
  // starting model, fading over FOLLOW_POINTS, since the starting model was
  // measured too and nearby riding says little about the far end.
  static constexpr float FOLLOW_POINTS = 2;
  void follow_() {
    auto &m = model_.level;
    auto &sure = model_.confidence;
    for (int j = 0; j < ERG_POINTS; ++j) {
      if (sure[j] >= SURE) continue;
      int left = j - 1, right = j + 1;
      while (left >= 0 && sure[left] < SURE) --left;
      while (right < ERG_POINTS && sure[right] < SURE) ++right;
      if (left >= 0 && right < ERG_POINTS) m[j] = m[left] + (m[right] - m[left]) * (j - left) / (right - left);
      else if (left >= 0)
        m[j] = starting_level_(j) + (m[left] - starting_level_(left)) * std::exp(-(j - left) / FOLLOW_POINTS);
      else if (right < ERG_POINTS)
        m[j] = starting_level_(j) + (m[right] - starting_level_(right)) * std::exp(-(right - j) / FOLLOW_POINTS);
    }
  }
  // Steady measurements near a position (interpolated between points).
  float samples_at_(float position) const {
    const auto &n = model_.samples;
    float u = point_(position);
    int i = std::min(static_cast<int>(u), ERG_POINTS - 2);
    return n[i] + (n[i + 1] - n[i]) * (u - i);
  }
  void count_(float position) {
    float u = point_(position);
    for (int j = 0; j < ERG_POINTS; ++j)
      model_.samples[j] = std::min(1e6f, model_.samples[j] + std::exp(-(j - u) * (j - u) / (LEARN_WIDTH * LEARN_WIDTH)));
  }
  // Learns from riding ERG at a settled position: while the power is away
  // from the model's power there, the model is corrected by a share of its
  // error, smaller the more steady measurements the position already has.
  // A share well below 1 lets the model settle on the brake instead of
  // swinging around it, and keeps one odd measurement from spoiling it.
  void observe_(uint32_t now) {
    if (!homed_ || !fresh_(now) || !std::isfinite(cadence_) || cadence_ < s_.erg_min_cadence ||
        std::fabs(position_ - anchor_) > SETTLED_BAND) {
      anchor_ = position_;
      restart_(now);
      return;
    }
    if (now - settled_from_ < static_cast<uint32_t>(s_.erg_settle * 1000)) return;
    float watts = window_.late_power();
    if (now - jumped_from_ >= JUMP_HOLD_MS && window_.steady()) {
      float share = std::max(LEARN_FLOOR, s_.erg_learn * LEARN_SAMPLES / (LEARN_SAMPLES + samples_at_(position_)));
      if (std::fabs(normalised_(watts, smooth_cadence_) - model_at_(position_)) > s_.erg_deadband)
        correct_(watts, share);
      count_(position_);
    }
    restart_(now);
  }
  void regulate_(float dt, uint32_t now) {
    // No feedback or no pedalling: hold position; afterwards the power has
    // to settle again before it counts.
    holding_ = !homed_ || !fresh_(now) || !std::isfinite(cadence_) || cadence_ < s_.erg_min_cadence;
    if (holding_ || dt <= 0 || entering_) {
      restart_(now);
      anchor_ = position_;
      if (entering_) {
        trim_ = 0;
        for (auto &p : past_) p.position = NAN;
      }
      if (!holding_) entering_ = false;
      if (holding_) return;
    }
    float target = std::max(target_power_, 1.0f);
    if (target_jumped_) {
      target_jumped_ = false;
      jumped_from_ = now;
      trim_ = 0;
    }
    observe_(now);
    if (recovery_pending_) {
      recovery_pending_ = false;
      recovering_ = true;
      recovery_from_ = now;
    }
    float cadence = smooth_cadence_;
    if (recovering_) {
      uint32_t elapsed = now - recovery_from_;
      float floor = elapsed <= RECOVERY_MS ? 1 : 1 - static_cast<float>(elapsed - RECOVERY_MS) / RECOVERY_FADE_MS;
      if (floor <= 0) recovering_ = false;
      else cadence += floor * std::max(REFERENCE_CADENCE - cadence, 0.0f);
    }
    float then = past_position_(now - TRIM_DELAY_MS);
    if (!recovering_ && std::isfinite(then) && now - jumped_from_ >= (jumped_down_ ? TRIM_DOWN_HOLD_MS : TRIM_HOLD_MS) &&
        now - cadence_steady_from_ >= TRIM_STEADY_MS) {
      float error = std::log(std::max(power_, 1.0f)) - cadence_term_(smooth_cadence_) - model_at_(then);
      trim_ = std::clamp(trim_ + (error - trim_) * (1 - std::exp(-dt / TRIM_TAU_S)), -TRIM_LIMIT, TRIM_LIMIT);
    }
    float wanted = position_for_(normalised_(target, cadence) - trim_);
    float step = s_.erg_rate * dt;
    float next = std::clamp(wanted, position_ - step, position_ + step);
    if (std::fabs(next - anchor_) > SETTLED_BAND) {
      anchor_ = next;
      restart_(now);
    }
    position_ = next;
    past_[past_next_] = {now, position_};
    past_next_ = (past_next_ + 1) % PAST;
  }
  // The ERG position at a time, or NaN when not kept (too old, or ERG just
  // started).
  float past_position_(uint32_t when) const {
    float found = NAN;
    uint32_t best = UINT32_MAX;
    for (const auto &p : past_) {
      if (!std::isfinite(p.position) || static_cast<int32_t>(p.ms - when) > 0) continue;
      if (when - p.ms < best) best = when - p.ms, found = p.position;
    }
    return best <= 500 ? found : NAN;
  }

  Settings s_;
  Mode mode_{Mode::MANUAL}, base_{Mode::MANUAL};
  float position_, grade_{0}, target_power_{0}, anchor_{0};
  float power_{0}, cadence_{NAN}, smooth_cadence_{NAN}, slow_cadence_{NAN}, trim_{0};
  int level_{1}, gear_;
  uint32_t measured_ms_{0}, updated_ms_{0}, settled_from_{0}, model_version_{0}, jumped_from_{0}, recovery_from_{0};
  uint32_t cadence_steady_from_{0};
  bool homed_{false}, measured_{false}, updated_{false}, holding_{false}, entering_{false};
  bool recovery_pending_{false}, recovering_{false}, target_jumped_{false}, jumped_down_{false};
  ErgModel model_{};
  Window window_{};
  struct Past { uint32_t ms; float position; };
  std::array<Past, PAST> past_{};
  int past_next_{0};
  Correction correction_{};
};
}  // namespace esphome::bike_controller
