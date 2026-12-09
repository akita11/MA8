#pragma once
// Recording schedule (local time), kept in NVS. Up to SCHED_MAX entries:
//   on, day-of-week mask (bit0 = Sunday .. bit6 = Saturday), start [min after 00:00], length [min]
// A window may run past midnight (it belongs to the day it starts on).
// Text form (web UI / serial): "on,days,start,len;on,days,start,len;..."

#include <stddef.h>
#include <stdint.h>
#include <time.h>

#include "config.h"

namespace schedule {

struct Entry {
    uint8_t on;
    uint8_t days;
    uint16_t start;  // minutes 0..1439
    uint16_t len;    // minutes 1..1440
};

struct Table {
    uint8_t enabled;
    uint8_t n;
    Entry e[SCHED_MAX];
};

void load();
bool save();
const Table& table();

// true: `now` (UTC time_t, local time by TZ) is inside a window; *end = end of that window
bool active(time_t now, time_t* end = nullptr);
// start of the next window after now (0: none)
time_t next(time_t now);

void toText(char* buf, size_t len);
bool fromText(const char* s, bool enabled);  // replaces the table (not saved)

}  // namespace schedule
