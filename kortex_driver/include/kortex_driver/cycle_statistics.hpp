// Copyright 2026 b»robotized GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef KORTEX_DRIVER__CYCLE_STATISTICS_HPP_
#define KORTEX_DRIVER__CYCLE_STATISTICS_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace kortex_driver
{
/// Cycle times and reply counters of the real-time loop, collected in time windows. A non
/// real-time thread logs each window in one line. The real-time side does not lock or allocate.
class CycleStatistics
{
public:
  using Clock = std::chrono::steady_clock;

  /// Counters of the driver, read at the start and the end of each window
  struct Counters
  {
    std::uint64_t sent_frames = 0;
    std::uint64_t replies = 0;
    std::uint64_t caught_exceptions = 0;
  };

  /// window_s: 0 switches the statistics off. cycle_limit_us: limit of read + update + write.
  /// overrun_period_us: a longer time between two read() calls counts as an overrun.
  void configure(double window_s, double cycle_limit_us, double overrun_period_us);
  bool enabled() const { return window_s_ > 0.0; }

  // Real-time side
  /// Do not count the time until the next read() as a period, for example after on_configure.
  void restart();
  void addRead(Clock::time_point start, Clock::time_point end, const Counters & counters);
  void addWrite(Clock::time_point start, Clock::time_point end);
  void addFeedbackAge(std::uint64_t age_cycles);
  void addLateReply(std::uint64_t delay_cycles);

  // Non real-time side
  /// Text of the last complete window, or nothing if no window is complete.
  std::optional<std::string> takeWindow();

private:
  /// Durations rounded to 10 us. The last bin holds all longer durations.
  struct Histogram
  {
    static constexpr double BIN_US = 10.0;
    static constexpr std::size_t BINS = 400;
    std::array<std::uint32_t, BINS> counts{};
    std::uint64_t count = 0;
    double max_us = 0.0;

    void add(double us);
    /// Duration below or at which the given fraction of the samples is, rounded to 10 us
    double percentile(double fraction) const;
    std::string format() const;
  };

  struct Window
  {
    double duration_s = 0.0;
    std::uint64_t cycles = 0;
    Histogram period;
    Histogram read;
    Histogram update;  // end of read() to start of write()
    Histogram write;
    Histogram cycle;  // start of read() to end of write()
    std::uint64_t over_limit = 0;
    std::uint64_t overruns = 0;
    std::uint64_t late_reply_cycles = 0;
    std::uint64_t late_replies = 0;
    std::uint64_t max_reply_delay = 0;
    std::uint64_t max_feedback_age = 0;
    Counters first;
    Counters last;
  };

  double window_s_ = 0.0;
  double cycle_limit_us_ = 1000.0;
  double overrun_period_us_ = 1500.0;

  // Real-time loop only
  Window window_;
  Clock::time_point window_start_{};
  Clock::time_point last_read_start_{};
  Clock::time_point read_start_{};
  Clock::time_point read_end_{};

  // Complete window: the real-time loop writes it while done_ready_ is false, the logging
  // thread reads it while done_ready_ is true
  Window done_;
  std::atomic<bool> done_ready_ = false;
};

}  // namespace kortex_driver

#endif  // KORTEX_DRIVER__CYCLE_STATISTICS_HPP_
