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

#include <gmock/gmock.h>

#include <chrono>
#include <string>

#include "kortex_driver/cycle_statistics.hpp"

using kortex_driver::CycleStatistics;
using std::chrono::microseconds;
using testing::HasSubstr;

class CycleStatisticsTest : public testing::Test
{
protected:
  void SetUp() override { stats_.configure(0.1, 910.0, 1500.0); }

  /// One cycle: read, update, write. One frame sent per cycle, one reply unless lost.
  void cycle(int read_us, int update_us, int write_us, bool lost = false, int period_us = 1000)
  {
    const auto read_start = now_;
    const auto read_end = read_start + microseconds(read_us);
    stats_.addRead(read_start, read_end, counters_);
    const auto write_start = read_end + microseconds(update_us);
    stats_.addWrite(write_start, write_start + microseconds(write_us));
    ++counters_.sent_frames;
    if (!lost)
    {
      ++counters_.replies;
    }
    now_ += microseconds(period_us);
  }

  CycleStatistics stats_;
  CycleStatistics::Clock::time_point now_ = CycleStatistics::Clock::time_point{} + microseconds(1);
  CycleStatistics::Counters counters_;
};

TEST_F(CycleStatisticsTest, WindowEndsAfterThePeriod)
{
  for (int i = 0; i < 100; ++i)
  {
    cycle(100, 300, 100);
  }
  EXPECT_FALSE(stats_.takeWindow());

  cycle(100, 300, 100);
  const auto text = stats_.takeWindow();
  ASSERT_TRUE(text);
  EXPECT_THAT(*text, HasSubstr("0.1 s, 101 cycles"));
  EXPECT_THAT(*text, HasSubstr("period 1000/1000/1000"));
  EXPECT_THAT(*text, HasSubstr("read 100/100/100"));
  EXPECT_THAT(*text, HasSubstr("update 300/300/300"));
  EXPECT_THAT(*text, HasSubstr("write 100/100/100"));
  EXPECT_THAT(*text, HasSubstr("read to write end 500/500/500"));
  EXPECT_THAT(*text, HasSubstr("Over 910 us: 0. Overruns: 0."));
  EXPECT_THAT(*text, HasSubstr("lost 0"));
  EXPECT_FALSE(stats_.takeWindow());
}

TEST_F(CycleStatisticsTest, CountsLongCyclesAndLostReplies)
{
  stats_.addFeedbackAge(2);
  stats_.addLateReply(1);
  for (int i = 0; i < 100; ++i)
  {
    // Cycle 10: 950 us from read to write end. Cycle 20: next read 2 ms later. 3 replies lost.
    cycle(100, i == 10 ? 750 : 300, 100, i == 30 || i == 31 || i == 32, i == 20 ? 2000 : 1000);
  }
  const auto text = stats_.takeWindow();
  ASSERT_TRUE(text);
  EXPECT_THAT(*text, HasSubstr("100 cycles"));
  EXPECT_THAT(*text, HasSubstr("read to write end 500/950/950"));
  EXPECT_THAT(*text, HasSubstr("period 1000/2000/2000"));
  EXPECT_THAT(*text, HasSubstr("Over 910 us: 1. Overruns: 1."));
  EXPECT_THAT(*text, HasSubstr("late cycles 1, late 1 (max delay 1 cycles), lost 3"));
  EXPECT_THAT(*text, HasSubstr("max feedback age 2"));
}

TEST_F(CycleStatisticsTest, KeepsCollectingWhileTheLastWindowIsNotTaken)
{
  for (int i = 0; i < 101; ++i)
  {
    cycle(100, 300, 100);
  }
  for (int i = 0; i < 150; ++i)
  {
    cycle(100, 300, 100);
  }
  const auto first = stats_.takeWindow();
  ASSERT_TRUE(first);
  EXPECT_THAT(*first, HasSubstr("101 cycles"));
  // The second window is already longer than the period: it ends at the next read()
  cycle(100, 300, 100);
  const auto second = stats_.takeWindow();
  ASSERT_TRUE(second);
  EXPECT_THAT(*second, HasSubstr("0.2 s, 151 cycles"));
}

TEST_F(CycleStatisticsTest, NoPeriodOverRestartAndNoWriteWithoutRead)
{
  cycle(100, 300, 100);
  stats_.restart();
  now_ += microseconds(50000);
  // write() without read() since the restart is not counted
  stats_.addWrite(now_, now_ + microseconds(100));
  for (int i = 0; i < 60; ++i)
  {
    cycle(100, 300, 100);
  }
  const auto text = stats_.takeWindow();
  ASSERT_TRUE(text);
  EXPECT_THAT(*text, HasSubstr("period 1000/1000/1000"));
  EXPECT_THAT(*text, HasSubstr("Overruns: 0."));
}

TEST_F(CycleStatisticsTest, InactiveHardwareHasNoWriteTimes)
{
  for (int i = 0; i < 101; ++i)
  {
    stats_.addRead(now_, now_ + microseconds(100), counters_);
    now_ += microseconds(1000);
  }
  const auto text = stats_.takeWindow();
  ASSERT_TRUE(text);
  EXPECT_THAT(*text, HasSubstr("update -, write -, read to write end -"));
}
