#pragma once
#include "protocol.h"
#include <algorithm>

namespace vaxor {
struct Limits {
  double targetDeg = 5, travelDeg = 30, commandRpm = 10, feedbackRpm = 30;
  double feedforwardA = .1, feedbackA = .5, kp = .008, kd = 1;
  uint32_t maxTestMs = 3000, sessionMs = 10000, feedbackMs = 150;
  uint32_t transitionMs = 600, periodMs = 5;
};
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
class Controller {
public:
  Controller(uint8_t node, Transport &transport, Limits limits = {})
      : node_(node), tx_(transport), limits_(limits) {}

  // Two-argument form is for directly delivered samples / host tests only.
  bool receive(const Frame &frame, uint32_t now) { return receive(frame, now, now); }
  bool receive(const Frame &frame, uint32_t now, uint32_t rxMs) {
    Feedback f;
    if (!decode(node_, frame, f)) return false;
    if (now - rxMs > limits_.feedbackMs) {
      if (active()) trip("feedback timeout", now);
      return false; // Old queue entries cannot refresh state or acknowledge requests.
    }
    auto &sample = f.isStatus ? statusSample_ : replySample_;
    sample.value = f; sample.raw = frame; sample.rxMs = rxMs;
    ++sample.count; sample.seen = true;
    measurement_ = f; lastMeasurement_ = rxMs; haveMeasurement_ = true;
    if (f.isStatus) { status_ = f; lastStatus_ = rxMs; haveStatus_ = true; ++statusSeq_; }
    else ++replySeq_;
    if (testing_) {
      peaks_.rpm = std::max(peaks_.rpm, std::abs(f.rpm));
      peaks_.current = std::max(peaks_.current, std::abs(f.current));
      if (anchorValid_) peaks_.deltaDeg = std::max(peaks_.deltaDeg, std::abs(deltaDeg(f)));
      ++peaks_.samples;
    }
    if (active() && f.isStatus && (f.fault || f.state == 5 || f.motorType != 2))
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
        status_.fault || status_.motorType != 2) return false;
    selected_ = m; pendingArm_ = false; beginWaitStop(now); return true;
  }
  bool arm(uint32_t now) {
    if (stage_ != Stage::Idle || fault_ || !fresh(now) || status_.fault ||
        status_.state != 3 || status_.motorType != 2 || status_.mode != selected_) return false;
    pendingArm_ = true; anchorValid_ = false; peaks_ = TestPeaks{}; beginWaitStop(now); return true;
  }
  void stop(uint32_t now) { beginStop(now); }
  void trip(const char *why, uint32_t now) {
    if (!fault_) { fault_ = true; reason_ = why; }
    if (stage_ != Stage::Stopping && stage_ != Stage::Fault) beginStop(now);
  }
  bool clear(uint32_t now) {
    if (stage_ != Stage::Fault || !fresh(now) || status_.fault || status_.state != 3 ||
        status_.motorType != 2) return false;
    fault_ = false; reason_ = "none"; selected_ = status_.mode; stage_ = Stage::Idle;
    tripSample_ = TripSample{};
    return true;
  }
  bool setTarget(const Target &t, uint32_t durationMs, uint32_t now) {
    Frame check;
    if (stage_ != Stage::Armed || testing_ || !fresh(now) || !anchorValid_ ||
        durationMs < 100 || durationMs > limits_.maxTestMs ||
        std::abs(protocolDegrees(int64_t(t.position) - anchor_)) > limits_.targetDeg ||
        std::abs(t.rpm) > limits_.commandRpm || t.kp > limits_.kp || t.kd > limits_.kd ||
        std::abs(t.current) > limits_.feedforwardA || !encodeTarget(node_, t, check)) return false;
    if (selected_ != Mode::Mit && (t.kp != 0 || t.kd != 0 || t.current != 0)) return false;
    target_ = t; testStarted_ = now; testDuration_ = durationMs; testing_ = true;
    peaks_ = TestPeaks{};
    return true;
  }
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
      else if (status_.fault || status_.state == 5 || status_.motorType != 2) {
        trip("motor fault/state/type", now);
      } else if (tripOnFeedbackLimit(measurement_, now)) {
        // Reason and values recorded by tripOnFeedbackLimit.
      } else if (anchorValid_ && pendingArm_ &&
                 std::abs(protocolDegrees(int64_t(measurement_.position) - anchor_)) > limits_.travelDeg) {
        trip("travel limit", now);
      }
    }
    if (stage_ == Stage::Armed &&
        ((testing_ && now - testStarted_ >= testDuration_) || now - armedAt_ >= limits_.sessionMs)) {
      beginStop(now);
    } else if (active() && stage_ != Stage::Armed && now - entered_ > limits_.transitionMs) {
      trip("transition timeout", now);
    }
  }

  void tick(uint32_t now) {
    checkSafety(now);
    if (stage_ == Stage::Stopping) {
      if (stopQueued_ && statusSeq_ != baselineStatus_ && after(lastStatus_, stopAfter_) &&
          fresh(now) && status_.state == 3 && status_.mode == selected_) {
        stage_ = fault_ ? Stage::Fault : Stage::Idle;
      } else if (now - entered_ > limits_.transitionMs) {
        fault_ = true; reason_ = "STOP UNCONFIRMED: remove motor power"; stage_ = Stage::Fault;
      } else if (now - lastTx_ >= 20) {
        if (sendControl(false) && !stopQueued_) { stopQueued_ = true; stopAfter_ = now; }
        lastTx_ = now;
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
    if (now - lastTx_ >= limits_.periodMs) {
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
  const char *reason() const { return reason_; }
  bool testing() const { return testing_; }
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
  bool sendControl(bool run) {
    Frame f; return encodeControl(node_, selected_, run, f) && tx_.send(f);
  }
  bool sendTarget() {
    Frame f; return encodeTarget(node_, target_, f) && tx_.send(f);
  }
  void beginWaitStop(uint32_t now) {
    baselineStatus_ = statusSeq_; entered_ = lastTx_ = now; stage_ = Stage::WaitStop;
    if (!sendControl(false)) trip("stop TX rejected", now);
  }
  void beginStop(uint32_t now) {
    testing_ = false; pendingArm_ = false; anchorValid_ = false;
    baselineStatus_ = statusSeq_; entered_ = lastTx_ = now; stage_ = Stage::Stopping;
    // Best effort; repeat until a newer stopped status confirms it.
    stopAfter_ = now; stopQueued_ = sendControl(false);
  }
  uint8_t node_;
  Transport &tx_;
  Limits limits_;
  Stage stage_ = Stage::Idle;
  Mode selected_ = Mode::Mit;
  Feedback measurement_{}, status_{};
  FeedbackSample replySample_{}, statusSample_{};
  Target target_{};
  TestPeaks peaks_{};
  TripSample tripSample_{};
  bool haveStatus_ = false, haveMeasurement_ = false, pendingArm_ = false;
  bool anchorValid_ = false, fault_ = false, testing_ = false, stopQueued_ = false;
  uint32_t stopAfter_ = 0;
  int32_t anchor_ = 0;
  uint32_t lastStatus_ = 0, lastMeasurement_ = 0, statusSeq_ = 0, replySeq_ = 0;
  uint32_t baselineStatus_ = 0, baselineReply_ = 0, entered_ = 0, lastTx_ = 0;
  uint32_t armedAt_ = 0, testStarted_ = 0, testDuration_ = 0;
  const char *reason_ = "none";
};
} // namespace vaxor
