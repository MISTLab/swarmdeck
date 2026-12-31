// SwarmDeck: a measurement gate for time that must move forward.
//
// FAST-LIVO2 upstream queues a lidar scan stamped at or before the previous
// one (it only clears the queue on a "loop back"), and the filter state, and
// with odom_stamp_state_time the published odometry stamp, then takes that
// scan's time: a duplicate or reordered scan republishes an earlier or equal
// time for a later pose. With the gate enabled a measurement passes only if
// both its start and its end are later than the last one that passed; a
// refused one is dropped whole, never re-stamped. Disabled (the default) it
// passes everything, the upstream behaviour.
#pragma once

#include <limits>

struct StampGate {
  explicit StampGate(bool enabled = false) : enabled(enabled) {}

  bool accept(double begin, double end) {
    if (!enabled) return true;
    if (!(begin > last_begin) || !(end > last_end)) {
      ++rejected;
      return false;
    }
    last_begin = begin;
    last_end = end;
    return true;
  }

  bool enabled;
  double last_begin = -std::numeric_limits<double>::infinity();
  double last_end = -std::numeric_limits<double>::infinity();
  unsigned long rejected = 0;
};
