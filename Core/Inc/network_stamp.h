#ifndef NETWORK_STAMP_H
#define NETWORK_STAMP_H
/* A SEDSnet network stamp (time_epoch, timestamp ms) as one ordered 64-bit
 * key: the epoch in the top 16 bits, the stamp in the low 48. Keys order
 * exactly like seds_stamp_cmp, so stored marks (recovery floor, command
 * cutoff, last applied stamp) keep their 8-byte fields; a mark stored before
 * SEDSnet 6 reads as epoch 0. 0 is "none": a zero or out-of-range stamp has
 * no key. The code is CoreLib STAMP (seds/core/stamp.h, docs/corelib.md);
 * these are this board's names for it. */
#include "seds/core/stamp.h"
#define NETWORK_STAMP_MS_MASK SEDS_CORE_STAMP_MS_MASK
#define network_stamp_key seds_core_stamp_key
#define network_stamp_epoch seds_core_stamp_epoch
#define network_stamp_ms seds_core_stamp_ms
/* The key of a packet view handed out by the SDK. */
#define NETWORK_STAMP_OF(view) SEDS_CORE_STAMP_OF(view)
#endif
