#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace yumi_velocity_controller
{
using Nanoseconds = std::uint64_t;
using Joints = std::array<double, 14>;
constexpr double rad = 0.017453292519943295;
constexpr Nanoseconds ms = 1000000;
constexpr double startup_range_deg = 0.1;
constexpr double stop_range_deg = 0.03;

struct Sample
{
  Nanoseconds stamp = 0;
  Nanoseconds received = 0;
  std::uint64_t sequence = 0;
  Joints velocity{};
};

enum class Request { None, Enable, Stop, Reset };
enum class State { Inactive, Settling, Disabled, Ready, Running, Stopping, Braking, Fault };
enum class Reason { None, Timeout, InvalidVelocity, InvalidFeedback, WriteFailure };

// Only the control thread mutates this state. All times use the same host monotonic clock.
class Guard
{
public:
  explicit Guard(Nanoseconds timeout = 100 * ms, double limit = rad, double startup_range = startup_range_deg * rad)
  : timeout_(timeout), limit_(limit), startup_range_(startup_range) {}

  State state() const {return state_;}
  Reason reason() const {return reason_;}
  const Joints & output() const {return output_;}

  void activate()
  {
    // A lifecycle restart alone must never arm a previously faulted controller.
    halt(reason_);
    if (reason_ == Reason::None) {state_ = State::Settling;}
  }

  void halt(Reason reason)
  {
    output_.fill(0.);
    if (reason_ == Reason::None) {reason_ = reason;}
    state_ = reason_ == Reason::None ? State::Stopping : State::Braking;
    quiet_since_ = 0;
  }

  void tick(Nanoseconds now, const Joints & position, const Sample & sample, Request action)
  {
    for (double value : position) {
      if (!std::isfinite(value)) {
        halt(Reason::InvalidFeedback);
        return;
      }
    }
    if (action == Request::Stop) {
      halt(Reason::None);
      return;
    }
    if (state_ != State::Ready && state_ != State::Running) {
      if (!quiet(now, position)) {
        if (reason_ != Reason::None) {state_ = State::Braking;}
        else if (state_ != State::Stopping) {state_ = State::Settling;}
        return;
      }
      if (reason_ != Reason::None) {
        if (state_ == State::Fault && action == Request::Reset) {
          reason_ = Reason::None;
          state_ = State::Disabled;
        } else {
          state_ = State::Fault;
        }
        return;
      }
      if (state_ == State::Disabled && action == Request::Enable) {
        // Discard all commands generated before this explicit enable.
        last_stamp_ = now;
        last_sequence_ = 0;
        state_ = State::Ready;
      } else {
        state_ = State::Disabled;
      }
      return;
    }

    // Expire before considering replacements. A late frame must not mask a gap.
    if (now - last_stamp_ >= timeout_) {
      halt(Reason::Timeout);
      return;
    }
    if (sample.sequence <= last_sequence_ || sample.stamp <= last_stamp_ ||
      sample.stamp > sample.received || sample.received > now)
    {
      return;
    }
    for (double value : sample.velocity) {
      if (!std::isfinite(value) || std::abs(value) > limit_) {
        halt(Reason::InvalidVelocity);
        return;
      }
    }
    if (state_ == State::Ready &&
      std::any_of(sample.velocity.begin(), sample.velocity.end(), [](double v) {return v != 0.;}))
    {
      return;  // First accepted frame after enable must be all zeros.
    }
    last_stamp_ = sample.stamp;
    last_sequence_ = sample.sequence;
    output_ = sample.velocity;
    state_ = State::Running;
  }

private:
  bool quiet(Nanoseconds now, const Joints & position)
  {
    // Missing samples cannot count towards the measured stillness window.
    // Only admission uses the trial range. Stops and faults keep the original threshold.
    const double range = (state_ == State::Settling || state_ == State::Disabled) ?
      startup_range_ : stop_range_deg * rad;
    bool restart = quiet_since_ == 0 || now - previous_feedback_ > 20 * ms;
    previous_feedback_ = now;
    for (size_t i = 0; i < position.size(); ++i) {
      lo_[i] = std::min(lo_[i], position[i]);
      hi_[i] = std::max(hi_[i], position[i]);
      restart |= hi_[i] - lo_[i] >= range;
    }
    if (restart) {
      lo_ = hi_ = position;
      quiet_since_ = now;
    }
    return now - quiet_since_ >= 300 * ms;
  }

  Nanoseconds timeout_, last_stamp_ = 0, quiet_since_ = 0;
  Nanoseconds previous_feedback_ = 0;
  std::uint64_t last_sequence_ = 0;
  double limit_, startup_range_;
  State state_ = State::Settling;
  Reason reason_ = Reason::None;
  Joints output_{}, lo_{}, hi_{};
};
}  // namespace yumi_velocity_controller
