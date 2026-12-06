/*
 *             Copyright 2020 by Morgan
 *
 * This software BSD-new. See the included COPYING file for details.
 *
 * License: BSD-new
 * ==============================================================================
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the \<organization\> nor the
 *       names of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
 * IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 */

#include "zzenotimersynch.h"
#include "zdebug.h"
#include <algorithm>
#include <cmath>

ZZenoTimerSynch::ZZenoTimerSynch(uint64_t _TIMER_wrap_around_mask,
                                 uint64_t _TIMER_wrap_around_step)
    : TIMER_wrap_around_mask(_TIMER_wrap_around_mask),
      TIMER_wrap_around_step(_TIMER_wrap_around_step)
{
    /* no op */
}

ZZenoTimerSynch::~ZZenoTimerSynch()
{
    /*  no op */
}

void ZZenoTimerSynch::initializeDeviceTimeDrift()
{
    synch_offset = ZTimeVal();
    last_device_timestamp_in_us = ZTimeVal();
}

int64_t ZZenoTimerSynch::unwrapTimestampInUs(uint64_t timestamp_in_ticks,
                                             uint32_t tick_divisor,
                                             unsigned timestamp_bits,
                                             uint64_t reference_timestamp_in_us,
                                             uint64_t timestamp_offset_in_us)
{
    if (tick_divisor == 0) {
        tick_divisor = 1;
    }
    if (timestamp_bits == 0 || timestamp_bits >= 64) {
        return static_cast<int64_t>(timestamp_in_ticks / tick_divisor +
                                    timestamp_offset_in_us);
    }

    uint64_t wrap_ticks = uint64_t(1) << timestamp_bits;
    uint64_t mask = wrap_ticks - 1;
    uint64_t timestamp_low = timestamp_in_ticks & mask;
    uint64_t reference_before_offset = reference_timestamp_in_us > timestamp_offset_in_us
        ? reference_timestamp_in_us - timestamp_offset_in_us : 0;
    uint64_t reference_ticks = reference_before_offset * tick_divisor;
    uint64_t reference_epoch = reference_ticks & ~mask;
    uint64_t candidate = reference_epoch | timestamp_low;
    uint64_t best = candidate;
    uint64_t best_distance = candidate > reference_ticks
        ? candidate - reference_ticks : reference_ticks - candidate;

    if (candidate >= wrap_ticks) {
        uint64_t earlier = candidate - wrap_ticks;
        uint64_t distance = earlier > reference_ticks
            ? earlier - reference_ticks : reference_ticks - earlier;
        if (distance < best_distance) {
            best = earlier;
            best_distance = distance;
        }
    }
    if (candidate <= UINT64_MAX - wrap_ticks) {
        uint64_t later = candidate + wrap_ticks;
        uint64_t distance = later > reference_ticks
            ? later - reference_ticks : reference_ticks - later;
        if (distance < best_distance) {
            best = later;
        }
    }
    return static_cast<int64_t>(best / tick_divisor + timestamp_offset_in_us);
}

int64_t ZZenoTimerSynch::convertToUTC(int64_t timestamp_in_us,
                                      double drift_factor,
                                      int64_t utc_offset_in_us)
{
    timestamp_in_us -= int64_t(double(timestamp_in_us) * drift_factor);
    return timestamp_in_us + utc_offset_in_us;
}


void ZZenoTimerSynch::synchToTimerOffset(ZZenoTimerSynch::ZTimeVal t)
{
    zDebug("Synch to %ld", t.count());
    synch_offset = t;
}

void ZZenoTimerSynch::adjustDeviceTimerWrapAround(int64_t& timer_timestamp_in_us)
{
    uint64_t mask = TIMER_wrap_around_mask;
    uint64_t step = TIMER_wrap_around_step;
    uint64_t low = static_cast<uint64_t>(timer_timestamp_in_us) & mask;
    uint64_t previous = static_cast<uint64_t>(last_device_timestamp_in_us.count()) & mask;

    if (low < previous && previous - low > step / 2) {
        last_device_timestamp_in_us += ZTimeVal(step);
    }
    last_device_timestamp_in_us = ZTimeVal(
        (static_cast<uint64_t>(last_device_timestamp_in_us.count()) & ~mask) | low);
    timer_timestamp_in_us = last_device_timestamp_in_us.count();
}

ZZenoTimerSynch::ZTimeVal ZZenoTimerSynch::systemTimeNow() const
{
    return std::chrono::time_point_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()).time_since_epoch();
}
