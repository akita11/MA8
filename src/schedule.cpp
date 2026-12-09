#include "schedule.h"

#include <Preferences.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace schedule {

static Table s_tab = {};
static constexpr long kWeek = 7L * 86400;

void load() {
    Preferences p;
    memset(&s_tab, 0, sizeof(s_tab));
    if (p.begin("ma8", true)) {
        if (p.getBytesLength("sched") == sizeof(s_tab)) p.getBytes("sched", &s_tab, sizeof(s_tab));
        p.end();
    }
    if (s_tab.n > SCHED_MAX) s_tab.n = 0;
}

bool save() {
    Preferences p;
    if (!p.begin("ma8", false)) return false;
    bool ok = p.putBytes("sched", &s_tab, sizeof(s_tab)) == sizeof(s_tab);
    p.end();
    return ok;
}

const Table& table() { return s_tab; }

// seconds since Sunday 00:00 (local)
static long weekSec(time_t t) {
    struct tm lt;
    localtime_r(&t, &lt);
    return lt.tm_wday * 86400L + lt.tm_hour * 3600L + lt.tm_min * 60L + lt.tm_sec;
}

bool active(time_t now, time_t* end) {
    if (!s_tab.enabled) return false;
    long ws = weekSec(now);
    bool act = false;
    time_t e_max = 0;
    for (int i = 0; i < s_tab.n; i++) {
        const Entry& e = s_tab.e[i];
        if (!e.on || !e.len) continue;
        for (int d = 0; d < 7; d++) {
            if (!(e.days & (1 << d))) continue;
            long st = d * 86400L + e.start * 60L;
            long delta = ((ws - st) % kWeek + kWeek) % kWeek;  // seconds since that start
            if (delta < e.len * 60L) {
                act = true;
                time_t t_end = now + (e.len * 60L - delta);
                if (t_end > e_max) e_max = t_end;
            }
        }
    }
    if (end) *end = e_max;
    return act;
}

time_t next(time_t now) {
    if (!s_tab.enabled) return 0;
    long ws = weekSec(now);
    long best = -1;
    for (int i = 0; i < s_tab.n; i++) {
        const Entry& e = s_tab.e[i];
        if (!e.on || !e.len) continue;
        for (int d = 0; d < 7; d++) {
            if (!(e.days & (1 << d))) continue;
            long st = d * 86400L + e.start * 60L;
            long ahead = ((st - ws) % kWeek + kWeek) % kWeek;
            if (ahead == 0) ahead = kWeek;
            if (best < 0 || ahead < best) best = ahead;
        }
    }
    return best < 0 ? 0 : now + best;
}

void toText(char* buf, size_t len) {
    size_t k = 0;
    buf[0] = 0;
    for (int i = 0; i < s_tab.n && k < len; i++) {
        const Entry& e = s_tab.e[i];
        k += snprintf(buf + k, len - k, "%s%u,%u,%u,%u", i ? ";" : "", e.on, e.days, e.start, e.len);
    }
}

bool fromText(const char* s, bool enabled) {
    Table t = {};
    t.enabled = enabled;
    const char* p = s;
    while (p && *p && t.n < SCHED_MAX) {
        unsigned on, days, start, len;
        if (sscanf(p, "%u,%u,%u,%u", &on, &days, &start, &len) != 4) return false;
        if (days > 127 || start > 1439 || len < 1 || len > 1440) return false;
        t.e[t.n++] = {(uint8_t)(on ? 1 : 0), (uint8_t)days, (uint16_t)start, (uint16_t)len};
        p = strchr(p, ';');
        if (p) p++;
    }
    s_tab = t;
    return true;
}

}  // namespace schedule
