#pragma once
#include "protocol.h"
#include <algorithm>
#include <cstdio>

namespace vaxor {
struct Limits {
  double targetDeg = 5, travelDeg = 30, commandRpm = 10, feedbackRpm = 30;
  double feedforwardA = .1, feedbackA = .5, kp = .008, kd = 1;
  uint32_t maxTestMs = 3000, sessionMs = 10000, feedbackMs = 150;
  uint32_t transitionMs = 600, periodMs = 5;
  // Live (continuous) control: own deadline, host heartbeat, per-period target slew,
  // and a model-predicted MIT current ceiling as a fraction of feedbackA.
  uint32_t liveMaxMs = 60000, hostTimeoutMs = 500;
  double liveStepDeg = 40, livePredictedFrac = 0.85;
  // Apps saturate to this fraction of the predicted ceiling instead of tripping.
  double liveBudgetFrac = 0.8;
  // MIT target period during live runs. The drive holds p_des between updates, so
  // its current saw-tooths with peak-to-peak Kp*speed*period (bench 2026-11-27:
  // 0.94 A at 250 rpm, 5 ms); a shorter period shrinks it proportionally.
  uint32_t livePeriodMs = 5;
  // Speed-mode tests ramp the target at this rate (rpm/s); 0 = step. A 0->1000 rpm
  // step drew 1.1-1.8 A from the drive's own speed loop in 4 of 13 bench runs.
  double speedRampRpmS = 0;
};
// MIT current model verified on the bench (manual V20260204 gain scaling).
inline double mitKpAmpsPerRad(double kp) { return kp / 0.001115; }
inline double mitKdAmpsPerRadS(double kd) { return kd / 85.636; }
constexpr double RPM_TO_RADS = 3.14159265358979323846 / 30.0;
inline double predictedMitCurrent(const Target &t, const Feedback &m) {
  const double perr = protocolDegrees(int64_t(t.position) - m.position) * 3.14159265358979323846 / 180.0;
  return mitKpAmpsPerRad(t.kp) * perr + mitKdAmpsPerRadS(t.kd) * (t.rpm - m.rpm) * RPM_TO_RADS + t.current;
}
// Live prediction of the current right after the drive applies the target, i.e. the
// PEAK of the per-period saw-tooth. The reply position is `horizonMs` old by then
// (feedback age), so it is advanced at the filtered speed; the damping term uses that
// filtered speed too. Using the raw sample compared a target already one period ahead
// with a stale position and cogging-noisy speed (over-predicted 0.3-0.5 A, 2026-11-25).
inline double predictedLiveCurrent(const Target &t, const Feedback &m, double rpmFilt, double horizonMs) {
  const double ahead = protocolDegrees(m.position) + rpmFilt * 0.006 * horizonMs;
  const double perr = (protocolDegrees(t.position) - ahead) * 3.14159265358979323846 / 180.0;
  return mitKpAmpsPerRad(t.kp) * perr + mitKdAmpsPerRadS(t.kd) * (t.rpm - rpmFilt) * RPM_TO_RADS + t.current;
}
class Transport {
public:
  virtual bool send(const Frame &) = 0; // True = queued, NOT motor acknowledgement.
  virtual ~Transport() = default;
};
enum class Stage { Idle, WaitStop, WaitSeed, WaitRun, Armed, Stopping, Fault };
inline const char *stageName(Stage s) {
  switch (s) {
  case Stage::Idle: return "IDLE";
  case Stage::WaitStop: return "WAIT_STOP";
  case Stage::WaitSeed: return "WAIT_SEED";
  case Stage::WaitRun: return "WAIT_RUN";
  case Stage::Armed: return "ARMED";
  case Stage::Stopping: return "STOPPING";
  case Stage::Fault: return "FAULT";
  }
  return "?";
}
// Observation only: retain both frame sources without changing the feedback
// selection, state machine, or per-frame protection checks below.
struct FeedbackSample {
  Feedback value{};
  Frame raw{};
  uint32_t rxMs = 0, count = 0;
  bool seen = false;
  uint32_t age(uint32_t now) const { return now - rxMs; }
  bool fresh(uint32_t now, uint32_t maxAge) const { return seen && age(now) <= maxAge; }
};
// Per-test extremes from every accepted frame; 100 ms STAT snapshots miss step transients.
struct TestPeaks {
  double rpm = 0, current = 0, deltaDeg = 0; // Absolute maxima, protocol units.
  uint32_t samples = 0;
};
// Values of the first feedback frame that tripped a current/speed limit.
struct TripSample {
  bool valid = false;
  double rpm = 0, current = 0, deltaDeg = 0;
  bool isStatus = false;
};
enum class Run { None, Test, Live };
// What a live target source sees each period. `reply` is the 200 Hz reply stream
// (not the reply/status-mixed measurement); dtMs is measured, not assumed.
struct LiveContext {
  const FeedbackSample &reply;
  const Feedback &status;
  int32_t anchor;
  uint32_t now, dtMs, elapsedMs;
  const Target &previous;
  double rpmFilt;    // low-passed reply speed (cogging ripple removed), rotor rpm
  double horizonMs;  // age of the reply when this target is applied
  double budgetA;    // apps saturate predicted current to this instead of tripping
  double predict(const Target &t) const { return predictedLiveCurrent(t, reply.value, rpmFilt, horizonMs); }
};
enum class LiveStep { Send, Stop, Fault };
class TargetSource {
public:
  // Fill `out` for this period. Stop = normal end; Fault = trip with faultReason().
  virtual LiveStep next(const LiveContext &ctx, Target &out) = 0;
  virtual const char *faultReason() const { return "live source fault"; }
  virtual ~TargetSource() = default;
};
class Controller {
public:
  Controller(uint8_t node, Transport &transport, Limits limits = {}, Family family = FAMILY)
      : node_(node), tx_(transport), limits_(limits), family_(family) {}
  Family family() const { return family_; }

  // Two-argument form is for directly delivered samples / host tests only.
  bool receive(const Frame &frame, uint32_t now) { return receive(frame, now, now); }
  bool receive(const Frame &frame, uint32_t now, uint32_t rxMs) {
    Feedback f;
    if (!decode(node_, frame, f, family_)) return false;
    if (now - rxMs > limits_.feedbackMs) {
      if (active()) trip("feedback timeout", now);
      return false; // Old queue entries cannot refresh state or acknowledge requests.
    }
    auto &sample = f.isStatus ? statusSample_ : replySample_;
    sample.value = f; sample.raw = frame; sample.rxMs = rxMs;
    ++sample.count; sample.seen = true;
    measurement_ = f; lastMeasurement_ = rxMs; haveMeasurement_ = true;
    if (f.isStatus) { status_ = f; lastStatus_ = rxMs; haveStatus_ = true; ++statusSeq_; }
    else {
      // Time-based low-pass (~20 ms) so the filter is the same at 200 Hz or 1 kHz replies.
      const double dt = replySeq_ ? double(rxMs - lastReplyRx_) : RPM_TAU_MS;
      rpmFilt_ += dt / (RPM_TAU_MS + dt) * (f.rpm - rpmFilt_);
      ++replySeq_; lastReplyRx_ = rxMs;
    }
    if (run_ != Run::None) {
      peaks_.rpm = std::max(peaks_.rpm, std::abs(f.rpm));
      peaks_.current = std::max(peaks_.current, std::abs(f.current));
      if (anchorValid_) peaks_.deltaDeg = std::max(peaks_.deltaDeg, std::abs(deltaDeg(f)));
      ++peaks_.samples;
    }
    if (active() && f.isStatus && (f.fault || f.state == 5 || !typeOk(f)))
      trip("motor fault/state/type", now);
    // Check every sample, before another frame can overwrite an excursion.
    if (active()) tripOnFeedbackLimit(f, now);
    if (active() && anchorValid_ && pendingArm_ &&
        std::abs(protocolDegrees(int64_t(f.position) - anchor_)) > limits_.travelDeg)
      trip("travel limit", now);
    return true;
  }

  bool fresh(uint32_t now) const {
    return haveStatus_ && haveMeasurement_ && now - lastStatus_ <= limits_.feedbackMs &&
           now - lastMeasurement_ <= limits_.feedbackMs;
  }
  bool mode(Mode m, uint32_t now) {
    if (stage_ != Stage::Idle || fault_ || !validMode(m) || !fresh(now) ||
        status_.fault || !typeOk(status_) || !calibrationOk(status_)) return false;
    selected_ = m; pendingArm_ = false; beginWaitStop(now); return true;
  }
  bool arm(uint32_t now) {
    if (stage_ != Stage::Idle || fault_ || !fresh(now) || status_.fault ||
        status_.state != 3 || !typeOk(status_) || !calibrationOk(status_) ||
        status_.mode != selected_) return false;
    pendingArm_ = true; anchorValid_ = false; peaks_ = TestPeaks{}; beginWaitStop(now); return true;
  }
  void stop(uint32_t now) { beginStop(now); }
  void trip(const char *why, uint32_t now) {
    if (!fault_) { fault_ = true; reason_ = cause_ = why; }
    if (stage_ != Stage::Stopping && stage_ != Stage::Fault) beginStop(now);
  }
  bool clear(uint32_t now) {
    if (stage_ != Stage::Fault || !fresh(now) || status_.fault || status_.state != 3 ||
        !typeOk(status_)) return false;
    fault_ = false; reason_ = cause_ = "none"; composed_ = false; stopConfirmed_ = true;
    selected_ = status_.mode; stage_ = Stage::Idle;
    tripSample_ = TripSample{};
    return true;
  }
  bool setTarget(const Target &t, uint32_t durationMs, uint32_t now) {
    Frame check;
    (void)check;
    if (stage_ != Stage::Armed || run_ != Run::None || !fresh(now) ||
        durationMs < 100 || durationMs > limits_.maxTestMs || !validTarget(t)) return false;
    target_ = t; testStarted_ = now; testDuration_ = durationMs; run_ = Run::Test;
    peaks_ = TestPeaks{};
    finalRpm_ = t.rpm;
    if (selected_ == Mode::Speed && limits_.speedRampRpmS > 0) target_.rpm = 0; // ramp from rest
    return true;
  }
  // Common envelope for one-shot tests and live targets.
  bool validTarget(const Target &t) const {
    Frame check;
    if (!anchorValid_ ||
        std::abs(protocolDegrees(int64_t(t.position) - anchor_)) > limits_.targetDeg ||
        std::abs(t.rpm) > limits_.commandRpm || t.kp < 0 || t.kp > limits_.kp ||
        t.kd < 0 || t.kd > limits_.kd || std::abs(t.current) > limits_.feedforwardA ||
        !encodeTarget(node_, t, check, family_)) return false;
    return selected_ == Mode::Mit || (t.kp == 0 && t.kd == 0 && t.current == 0);
  }
  // Continuous MIT control from `source` until stop, fault, heartbeat loss or liveMaxMs.
  bool startLive(TargetSource *source, uint32_t now) {
    if (!source || stage_ != Stage::Armed || run_ != Run::None || selected_ != Mode::Mit ||
        !fresh(now) || !anchorValid_ || !replySample_.fresh(now, limits_.feedbackMs)) return false;
    source_ = source; run_ = Run::Live; liveStart_ = lastHost_ = lastLiveSend_ = now;
    peaks_ = TestPeaks{}; rpmFilt_ = replySample_.value.rpm; overBudget_ = 0; lastPredicted_ = 0;
    return true;
  }
  void hostAlive(uint32_t now) { lastHost_ = now; }
  // Only while nothing is active; limits never change under a running motor.
  bool setLimits(const Limits &l) {
    if (stage_ != Stage::Idle && stage_ != Stage::Fault) return false;
    limits_ = l; return true;
  }
  const Limits &limits() const { return limits_; }
  bool targetAtDelta(double deltaDeg, Target &out) const {
    int32_t delta;
    if (!anchorValid_ || !countsFromDegrees(deltaDeg, delta)) return false;
    const int64_t sum = int64_t(anchor_) + delta;
    if (std::abs(sum) > MAX_POSITION) return false;
    out = Target{}; out.position = static_cast<int32_t>(sum); return true;
  }

  // Safety-only pass before draining queues: it may stop, but never sends targets.
  void checkSafety(uint32_t now) {
    if (active()) {
      if (!fresh(now)) { trip("feedback timeout", now); }
      else if (status_.fault || status_.state == 5 || !typeOk(status_)) {
        trip("motor fault/state/type", now);
      } else if (tripOnFeedbackLimit(measurement_, now)) {
        // Reason and values recorded by tripOnFeedbackLimit.
      } else if (anchorValid_ && pendingArm_ &&
                 std::abs(protocolDegrees(int64_t(measurement_.position) - anchor_)) > limits_.travelDeg) {
        trip("travel limit", now);
      }
    }
    if (stage_ == Stage::Armed && run_ == Run::Live) {
      if (now - lastHost_ > limits_.hostTimeoutMs) trip("host heartbeat lost", now);
      else if (now - liveStart_ >= limits_.liveMaxMs) beginStop(now);
    } else if (stage_ == Stage::Armed &&
        ((run_ == Run::Test && now - testStarted_ >= testDuration_) || now - armedAt_ >= limits_.sessionMs)) {
      beginStop(now);
    } else if (active() && stage_ != Stage::Armed && now - entered_ > limits_.transitionMs) {
      trip("transition timeout", now);
    }
  }

  void tick(uint32_t now) {
    checkSafety(now);
    if (stage_ == Stage::Stopping) {
      if (stopConfirmedNow(now)) {
        stopConfirmed_ = true; stage_ = fault_ ? Stage::Fault : Stage::Idle;
      } else if (now - entered_ > limits_.transitionMs) {
        if (!fault_) cause_ = "stop request";
        fault_ = true; stage_ = Stage::Fault;
        compose("STOP UNCONFIRMED (", "): remove motor power");
      } else if (now - lastTx_ >= STOP_RESEND_MS) {
        sendStopBurst(now);
      }
      return;
    }
    // The drive has no CAN timeout and keeps the last target, so an unconfirmed stop
    // is never given up: keep sending stop + neutral target until a stopped status
    // arrives (e.g. after the CAN controller is re-initialised).
    if (stage_ == Stage::Fault && !stopConfirmed_) {
      if (stopConfirmedNow(now)) {
        stopConfirmed_ = true; compose("", " (stop confirmed late)");
      } else if (now - lastTx_ >= STOP_RESEND_MS) {
        sendStopBurst(now);
      }
      return;
    }
    if (stage_ == Stage::Idle || stage_ == Stage::Fault) return;
    if (stage_ == Stage::WaitStop) {
      if (statusSeq_ != baselineStatus_ && after(lastStatus_, entered_) &&
          status_.state == 3 && status_.mode == selected_) {
        if (!pendingArm_) { stage_ = Stage::Idle; return; }
        anchor_ = measurement_.position; anchorValid_ = true;
        target_ = Target{}; target_.position = anchor_;
        // Zero gains/current/velocity: neutral target in all three modes.
        baselineReply_ = replySeq_; stage_ = Stage::WaitSeed; entered_ = now;
        if (!sendTarget()) { trip("seed TX rejected", now); return; }
        lastTx_ = now;
      } else if (now - lastTx_ >= 20) {
        if (!sendControl(false)) { trip("stop TX rejected", now); return; }
        lastTx_ = now;
      }
      return;
    }
    if (stage_ == Stage::WaitSeed && replySeq_ != baselineReply_ && after(replySample_.rxMs, entered_)) {
      if (status_.state != 3 || status_.mode != selected_) {
        trip("unexpected state/mode during seed", now); return;
      }
      baselineStatus_ = statusSeq_;
      if (!sendControl(true)) { trip("enable TX rejected", now); return; }
      stage_ = Stage::WaitRun; entered_ = now; lastTx_ = now; return;
    }
    if (stage_ == Stage::WaitRun && statusSeq_ != baselineStatus_ && after(lastStatus_, entered_) &&
        status_.state == 4 && status_.mode == selected_) {
      stage_ = Stage::Armed; armedAt_ = now;
    }
    if (stage_ == Stage::Armed) {
      if (status_.state != 4 || status_.mode != selected_) { trip("unexpected state/mode", now); return; }
    }
    const bool live = stage_ == Stage::Armed && run_ == Run::Live;
    if (now - lastTx_ >= (live ? limits_.livePeriodMs : limits_.periodMs)) {
      if (live && !nextLiveTarget(now)) return;
      if (run_ == Run::Test && selected_ == Mode::Speed && limits_.speedRampRpmS > 0) {
        const double step = limits_.speedRampRpmS * double(now - lastTx_) / 1000.0;
        const double d = finalRpm_ - target_.rpm;
        target_.rpm = std::abs(d) <= step ? finalRpm_ : target_.rpm + (d > 0 ? step : -step);
      }
      if (!sendTarget()) { trip("target TX rejected", now); return; }
      lastTx_ = now;
    }
  }

  Stage stage() const { return stage_; }
  Mode selected() const { return selected_; }
  const Feedback &status() const { return status_; }
  const Feedback &measurement() const { return measurement_; }
  const FeedbackSample &replySample() const { return replySample_; }
  const FeedbackSample &statusSample() const { return statusSample_; }
  bool hasStatus() const { return haveStatus_; }
  uint32_t statusAge(uint32_t now) const { return now - lastStatus_; }
  const char *reason() const { return composed_ ? reasonBuf_ : reason_; }
  // First trip reason (or "stop request"), never overwritten by the stop outcome.
  const char *cause() const { return cause_; }
  // False from a stop request until a newer stopped status (state 3) confirms it.
  bool stopConfirmed() const { return stopConfirmed_; }
  bool testing() const { return run_ != Run::None; }
  Run run() const { return run_; }
  const Target &target() const { return target_; }
  double rpmFiltered() const { return rpmFilt_; }
  double lastPredicted() const { return lastPredicted_; } // live only
  int32_t anchor() const { return anchor_; }
  const TestPeaks &peaks() const { return peaks_; }
  const TripSample &tripSample() const { return tripSample_; }

private:
  double deltaDeg(const Feedback &f) const { return protocolDegrees(int64_t(f.position) - anchor_); }
  bool tripOnFeedbackLimit(const Feedback &f, uint32_t now) {
    const bool overCurrent = std::abs(f.current) > limits_.feedbackA;
    const bool overSpeed = std::abs(f.rpm) > limits_.feedbackRpm;
    if (!overCurrent && !overSpeed) return false;
    if (!fault_) {
      tripSample_.valid = true; tripSample_.rpm = f.rpm; tripSample_.current = f.current;
      tripSample_.deltaDeg = anchorValid_ ? deltaDeg(f) : 0; tripSample_.isStatus = f.isStatus;
    }
    trip(overCurrent && overSpeed ? "feedback current+speed limit"
         : overCurrent            ? "feedback current limit"
                                  : "feedback speed limit", now);
    return true;
  }
  static bool after(uint32_t sample, uint32_t request) {
    const uint32_t elapsed = sample - request;
    return elapsed != 0 && elapsed < 0x80000000UL; // Strict, wrap-safe; same-ms samples wait.
  }
  bool active() const {
    return stage_ == Stage::WaitStop || stage_ == Stage::WaitSeed ||
           stage_ == Stage::WaitRun || stage_ == Stage::Armed;
  }
  // Ask the live source for this period's target and apply the live-only envelope.
  bool nextLiveTarget(uint32_t now) {
    if (!replySample_.fresh(now, limits_.feedbackMs)) { trip("live feedback stale", now); return false; }
    const double horizon = double(now - replySample_.rxMs);
    const double ceiling = limits_.livePredictedFrac * limits_.feedbackA;
    const LiveContext ctx{replySample_, status_, anchor_, now, now - lastLiveSend_, now - liveStart_, target_,
                          rpmFilt_, horizon, limits_.liveBudgetFrac * ceiling};
    Target t = target_;
    const LiveStep step = source_->next(ctx, t);
    if (step == LiveStep::Stop) { beginStop(now); return false; }
    if (step == LiveStep::Fault) { trip(source_->faultReason(), now); return false; }
    if (!validTarget(t)) { trip("live target outside limits", now); return false; }
    if (std::abs(protocolDegrees(int64_t(t.position) - target_.position)) > limits_.liveStepDeg) {
      trip("live target step too large", now); return false;
    }
    lastPredicted_ = ctx.predict(t);
    // ~6 ms of consecutive excess (at least 2 periods): one cogging-noise sample is not
    // an overload; the measured-current trip (feedbackA) still acts on every frame.
    const uint32_t needed = std::max<uint32_t>(2, (6 + limits_.livePeriodMs - 1) / limits_.livePeriodMs);
    overBudget_ = std::abs(lastPredicted_) > ceiling ? overBudget_ + 1 : 0;
    if (overBudget_ >= needed) { trip("live predicted current too high", now); return false; }
    target_ = t; lastLiveSend_ = now;
    return true;
  }
  bool sendControl(bool run) {
    Frame f; return encodeControl(node_, selected_, run, f, family_) && tx_.send(f);
  }
  bool sendTarget() {
    Frame f; return encodeTarget(node_, target_, f, family_) && tx_.send(f);
  }
  void beginWaitStop(uint32_t now) {
    baselineStatus_ = statusSeq_; entered_ = lastTx_ = now; stage_ = Stage::WaitStop;
    if (!sendControl(false)) trip("stop TX rejected", now);
  }
  void beginStop(uint32_t now) {
    run_ = Run::None; source_ = nullptr; pendingArm_ = false; anchorValid_ = false;
    baselineStatus_ = statusSeq_; entered_ = lastTx_ = now; stage_ = Stage::Stopping;
    stopConfirmed_ = false;
    // Best effort; repeat until a newer stopped status confirms it.
    stopAfter_ = now; stopQueued_ = sendControl(false);
    sendNeutral();
  }
  bool stopConfirmedNow(uint32_t now) const {
    return stopQueued_ && statusSeq_ != baselineStatus_ && after(lastStatus_, stopAfter_) &&
           fresh(now) && status_.state == 3 && status_.mode == selected_;
  }
  // Stop first (high-priority TXQ), then a neutral target in case the stop is lost.
  void sendStopBurst(uint32_t now) {
    if (sendControl(false) && !stopQueued_) { stopQueued_ = true; stopAfter_ = now; }
    sendNeutral();
    lastTx_ = now;
  }
  // Zero gains/current/velocity at the last measured position: no torque in MIT and
  // zero speed in speed mode. Never in position mode, where a stale position would be
  // a move command with an unconfirmed speed-limit meaning. Rejection is harmless.
  void sendNeutral() {
    if (selected_ == Mode::Position) return;
    target_ = Target{};
    target_.position = haveMeasurement_ ? measurement_.position : 0;
    sendTarget();
  }
  // reason() = prefix + cause + suffix; STAT is comma-separated, causes contain none.
  void compose(const char *prefix, const char *suffix) {
    std::snprintf(reasonBuf_, sizeof(reasonBuf_), "%s%s%s", prefix, cause_, suffix);
    composed_ = true;
  }
  bool typeOk(const Feedback &s) const { return s.motorType == expectedMotorType(family_); }
  // 16-20mm drives need an encoder calibration before they can run; never enable
  // while one is running (1) or failed (3). 25-30mm drives ship calibrated.
  bool calibrationOk(const Feedback &s) const {
    return family_ != Family::Vaxor1620 || (s.calibration != 1 && s.calibration != 3);
  }
  uint8_t node_;
  Transport &tx_;
  Limits limits_;
  Family family_;
  Stage stage_ = Stage::Idle;
  Mode selected_ = Mode::Mit;
  Feedback measurement_{}, status_{};
  FeedbackSample replySample_{}, statusSample_{};
  Target target_{};
  TestPeaks peaks_{};
  TripSample tripSample_{};
  bool haveStatus_ = false, haveMeasurement_ = false, pendingArm_ = false;
  bool anchorValid_ = false, fault_ = false, stopQueued_ = false;
  Run run_ = Run::None;
  TargetSource *source_ = nullptr;
  uint32_t liveStart_ = 0, lastHost_ = 0, lastLiveSend_ = 0, overBudget_ = 0;
  double rpmFilt_ = 0, lastPredicted_ = 0, finalRpm_ = 0;
  uint32_t lastReplyRx_ = 0;
  static constexpr double RPM_TAU_MS = 15;
  uint32_t stopAfter_ = 0;
  int32_t anchor_ = 0;
  uint32_t lastStatus_ = 0, lastMeasurement_ = 0, statusSeq_ = 0, replySeq_ = 0;
  uint32_t baselineStatus_ = 0, baselineReply_ = 0, entered_ = 0, lastTx_ = 0;
  uint32_t armedAt_ = 0, testStarted_ = 0, testDuration_ = 0;
  const char *reason_ = "none", *cause_ = "none";
  bool stopConfirmed_ = true, composed_ = false;
  char reasonBuf_[112]{};
  static constexpr uint32_t STOP_RESEND_MS = 20;
};
} // namespace vaxor
