// lino_xrce_time.h -- clock-offset maths for Micro-XRCE-DDS time sync.
//
// Verified against the pinned Micro-XRCE-DDS-Client source
// (firmware/xrce_pins.env), not against the TimeSyncWithCb example:
// process_timestamp_reply() in src/c/core/session/session.c calls the
// on_time callback as
//   on_time(session, uxr_nanos(),                          // current
//           receive_timestamp,  // agent epoch when it got the request
//           transmit_timestamp, // agent epoch when it sent the reply
//           originate_timestamp // echoed client send timestamp)
// i.e. the callback's `transmit_timestamp` argument carries the agent's
// *receive* time (t1) and `received_timestamp` carries the agent's
// *transmit* time (t2), while `originate_timestamp` is the client's own
// send time (t0) and `current_timestamp` is the client clock at reply
// reception (t3). The no-callback default in the same function computes
//   session->time_offset = ((t0 + t3) - (t1 + t2)) / 2;
// and uxr_epoch_nanos() returns uxr_nanos() - session->time_offset, so
// time_offset must be (client clock - server clock). The
// TimeSyncWithCb example's ((current - originate) - (transmit - received)) / 2
// is instead (t3 - t0) - (t1 - t2) over 2, i.e. half the round trip, and
// leaves uxr_epoch_nanos() on client uptime. Do not copy the example.
#ifndef LINO_XRCE_TIME_H
#define LINO_XRCE_TIME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Subsequent time-sync samples further than this from the running
 * estimate are treated as outliers and dropped (without advancing the
 * sample count, so the running average stays unbiased). 10 ms is well
 * above serial/Wi-Fi delay asymmetry for a TIMESTAMP_REPLY, and well
 * below a clock step, which a fresh session re-acquires from scratch
 * on its first sample anyway. */
#define LINO_XRCE_TIME_OFFSET_GUARD_NS 10000000LL

static inline int64_t lino_xrce_compute_time_offset(int64_t current_timestamp,
                                                    int64_t transmit_timestamp,
                                                    int64_t received_timestamp,
                                                    int64_t originate_timestamp)
{
    /* ((originate - transmit) + (current - received)) / 2 avoids summing
     * two ~1.8e18 ns epoch timestamps, with the callback argument mapping
     * documented above: transmit is the agent's receive time, received is
     * the agent's transmit time. */
    int64_t d1 = originate_timestamp - transmit_timestamp;
    int64_t d2 = current_timestamp - received_timestamp;
    return (d1 / 2) + (d2 / 2) + ((d1 % 2) + (d2 % 2)) / 2;
}

#ifdef __cplusplus
}
#endif
#endif /* LINO_XRCE_TIME_H */
