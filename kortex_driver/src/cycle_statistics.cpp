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

#include "kortex_driver/cycle_statistics.hpp"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>

namespace kortex_driver
{
namespace
{
double elapsedUs(CycleStatistics::Clock::time_point start, CycleStatistics::Clock::time_point end)
{
  return std::chrono::duration<double, std::micro>(end - start).count();
}
}  // namespace

void CycleStatistics::Histogram::add(double us)
{
  const auto bin = static_cast<std::size_t>(std::lround(std::max(0.0, us) / BIN_US));
  ++counts[std::min(bin, BINS - 1)];
  ++count;
  max_us = std::max(max_us, us);
}

double CycleStatistics::Histogram::percentile(double fraction) const
{
  const auto target = static_cast<std::uint64_t>(fraction * static_cast<double>(count));
  std::uint64_t sum = 0;
  for (std::size_t i = 0; i < BINS - 1; ++i)
  {
    sum += counts[i];
    if (sum > target)
    {
      return std::min(static_cast<double>(i) * BIN_US, max_us);
    }
  }
  return max_us;
}

std::string CycleStatistics::Histogram::format() const
{
  if (count == 0)
  {
    return "-";
  }
  char text[64];
  std::snprintf(text, sizeof(text), "%.0f/%.0f/%.0f", percentile(0.5), percentile(0.99), max_us);
  return text;
}

void CycleStatistics::configure(double window_s, double cycle_limit_us, double overrun_period_us)
{
  window_s_ = window_s;
  cycle_limit_us_ = cycle_limit_us;
  overrun_period_us_ = overrun_period_us;
}

void CycleStatistics::restart()
{
  last_read_start_ = {};
  read_end_ = {};
}

void CycleStatistics::addRead(
  Clock::time_point start, Clock::time_point end, const Counters & counters)
{
  if (window_start_ == Clock::time_point{})
  {
    window_start_ = start;
    window_.first = counters;
  }
  ++window_.cycles;
  window_.read.add(elapsedUs(start, end));
  if (last_read_start_ != Clock::time_point{})
  {
    const double period_us = elapsedUs(last_read_start_, start);
    window_.period.add(period_us);
    if (period_us > overrun_period_us_)
    {
      ++window_.overruns;
    }
  }
  last_read_start_ = start;
  read_start_ = start;
  read_end_ = end;
  window_.last = counters;

  // Give the window to the logging thread. While it still logs the last one, go on with this one.
  if (
    elapsedUs(window_start_, start) >= window_s_ * 1e6 &&
    !done_ready_.load(std::memory_order_acquire))
  {
    window_.duration_s = elapsedUs(window_start_, start) * 1e-6;
    done_ = window_;
    done_ready_.store(true, std::memory_order_release);
    // The next window starts where this one ends
    window_ = Window{};
    window_start_ = start;
    window_.first = counters;
  }
}

void CycleStatistics::addWrite(Clock::time_point start, Clock::time_point end)
{
  // Only a write() that follows a read() in the same cycle
  if (read_end_ == Clock::time_point{})
  {
    return;
  }
  window_.update.add(elapsedUs(read_end_, start));
  window_.write.add(elapsedUs(start, end));
  const double cycle_us = elapsedUs(read_start_, end);
  window_.cycle.add(cycle_us);
  if (cycle_us > cycle_limit_us_)
  {
    ++window_.over_limit;
  }
  read_end_ = {};
}

void CycleStatistics::addFeedbackAge(std::uint64_t age_cycles)
{
  window_.max_feedback_age = std::max(window_.max_feedback_age, age_cycles);
  if (age_cycles > 0)
  {
    ++window_.late_reply_cycles;
  }
}

void CycleStatistics::addLateReply(std::uint64_t delay_cycles)
{
  ++window_.late_replies;
  window_.max_reply_delay = std::max(window_.max_reply_delay, delay_cycles);
}

std::optional<std::string> CycleStatistics::takeWindow()
{
  if (!done_ready_.load(std::memory_order_acquire))
  {
    return std::nullopt;
  }
  const Window & w = done_;
  // Frames without a reply. A frame on its way at the end of a window counts in the next one.
  const auto lost = static_cast<std::int64_t>(w.last.sent_frames - w.first.sent_frames) -
                    static_cast<std::int64_t>(w.last.replies - w.first.replies);
  char text[512];
  std::snprintf(
    text, sizeof(text),
    "Cycle statistics, %.1f s, %" PRIu64
    " cycles. Median/p99/max (us): period %s, read %s, "
    "update %s, write %s, read to write end %s. Over %.0f us: %" PRIu64 ". Overruns: %" PRIu64
    ". Replies: late cycles %" PRIu64 ", late %" PRIu64 " (max delay %" PRIu64
    " cycles), lost %" PRId64 ", max feedback age %" PRIu64 ". Caught exceptions: %" PRIu64 ".",
    w.duration_s, w.cycles, w.period.format().c_str(), w.read.format().c_str(),
    w.update.format().c_str(), w.write.format().c_str(), w.cycle.format().c_str(), cycle_limit_us_,
    w.over_limit, w.overruns, w.late_reply_cycles, w.late_replies, w.max_reply_delay, lost,
    w.max_feedback_age, w.last.caught_exceptions - w.first.caught_exceptions);
  done_ready_.store(false, std::memory_order_release);
  return std::string(text);
}

}  // namespace kortex_driver
