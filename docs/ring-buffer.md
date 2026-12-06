# Ring buffer design {#ring_buffer_design}

The API header, sts_ring_buffer.h, contains the usage example and function
contracts. This note explains the overwrite checks and the responsibilities
of a port that supplies the producer position.

## Setup and recovery

Initialise the view before starting a producer at position 0. If the producer
is already running, initialise and then discard to its sampled position.
Storage slot 0 corresponds to absolute position 0 in each producer session.

| Result | Consumer action |
| --- | --- |
| `OK` | Use the copied bytes; the cursor has advanced. |
| `ERR_SHORT` | Retry later when more bytes have arrived. |
| `ERR_OVERRUN` | Abandon the partial transaction, sample the producer and discard to that position. |
| `ERR_PRODUCER_BEHIND` | Check the producer session and resynchronise with a valid sample. |
| `ERR_SAMPLE` | Resolve the producer's sampling uncertainty or fault before retrying. |

Read errors leave the cursor unchanged, but the destination may contain an
unusable copy. A discard drops all pending bytes. After every producer restart,
discard to the new session's position before the next read or skip, even if
no error has been reported. `ERR_PRODUCER_BEHIND` is only a best-effort check:
a restarted position can fall inside an otherwise valid unread window.

## Absolute positions and rollover

Positions count every produced byte, including complete laps, modulo 2^32.
The unread distance is unsigned `produced - cursor`; the storage slot is
`position & (capacity - 1)`. A power-of-two capacity makes this mapping survive
counter rollover because the capacity divides 2^32. The `uint16_t` capacity
parameter caps it at 32768.

The module keeps only the consumer cursor. The port supplies fresh producer
positions for read and skip; unread and discard take caller-sampled positions.

## Why read samples twice

The first sample checks that all requested bytes have arrived and the cursor
has not been lapped. The module copies those bytes, then samples again before
accepting the copy and advancing the cursor. Both checks use the original
cursor, so an overwrite during the copy is detected. The check follows the
cursor across successive reads, allowing a transaction to exceed the ring size.

The private `peek` and `accept` helpers keep these steps inside one public
call, preventing a caller from pairing a copy with a stale sample or a
different length. Skip uses the same acceptance check without copying.

Exactly `capacity` unread bytes is treated as overrun: the oldest byte is
still present, but the next write overwrites it. This margin also catches a
sample one byte behind storage. It does not catch a sample ahead of storage,
such as a DMA counter updated before its store lands, so the sampler must not
count a byte until it is stored.

## Counter horizon and restarts

Modular subtraction is unambiguous while the producer's true lead stays
below 2^31 bytes. A larger lead from 2^31 to 2^32 - 1 reports
`ERR_PRODUCER_BEHIND` instead of overrun. Results repeat every 2^32 bytes:
a lead of 2^32 + k, with k below capacity, looks like k unread bytes.
At 1 Mbaud, 8N1, continuous traffic produces 100,000 bytes/s and reaches
2^31 bytes in about six hours. These limits apply to unread lead; normal
consumption allows the counters to wrap repeatedly. Discarding to a valid
current sample resets the lead to zero.

A restart cannot be inferred reliably from positions alone: a restarted
position between `cursor + len` and `cursor + capacity` passes either check.
The port must detect session changes and resynchronise explicitly.

## Memory and ownership

All calls and the sampler run in one consumer context. The producer never
modifies the ring struct; the module needs no locks or atomics. The port
owns any interrupt coordination needed to produce a reliable sample.

Storage is read one volatile byte at a time, in up to two runs split at its
end. This preserves the volatile accesses; it does not bypass a data cache.
Use non-cacheable RAM or the platform's required cache maintenance before
reads. The STM32F103 and STM32F446 have no data cache in front of SRAM;
ports with cacheable storage, such as a Cortex-M7 port, need to address it.

The public struct supports static allocation and embedding without a heap.
Only module functions may modify its fields.

A zero-initialised view used before init reports `ERR_NULL_PTR`. An
uninitialised local view contains indeterminate values and cannot be
validated safely. The module also cannot detect storage smaller than the
capacity supplied by the caller or an overlapping read destination.

## Sampling a circular DMA

`sts_dma_sampler.h` supplies the producer position when the producer is a
circular receive DMA. The port gives it four accessors (transfer-complete
pending, half-transfer pending, remaining count, stopped) and calls its two
event functions from the DMA interrupt. The module counts completed laps and
reports

    position = (laps counted + 1 if transfer-complete is pending) * capacity
               + (capacity - remaining count)

modulo 2^32. It does not include the ring header: a port wraps
`sts_dma_sampler_sample` in its ring sampler function and maps every result
other than `OK` to a failed sample. The STM32 port does not use the ring or
this module yet.

### Why the reads are ordered

One attempt reads the lap count, the transfer-complete flag, the remaining
count, the half-transfer flag, the transfer-complete flag again, the lap count
again, whether the producer has stopped, and last the latch described below.

| During the reads | What the attempt sees | Outcome |
| --- | --- | --- |
| A lap ends between the first flag read and the count read | The flag differs between its two reads | Retry. The first flag read and the reloaded count alone would give a position one lap too low. |
| The interrupt counts a lap | The lap count differs between its two reads | Retry. |
| The count is read as 0 | 0 | Retry. |
| A second lap ends while the first is still pending | Half-transfer pending as well, because the second lap passed its half before its end | `ERR_UNCERTAIN`. This is why the half-transfer flag is read after the count. |
| The producer stops | Stopped | `ERR_STOPPED`. It is read after the flags and counts, so a stop at any point while they are read overrides them. |
| The interrupt runs late and sets the latch | The latch, read after everything else | `ERR_UNCERTAIN` in that same attempt. Read any earlier, a latch set during the attempt would be missed in that attempt. Read before the first lap count, a lost lap would be accepted. |

A sample makes at most `STS_DMA_SAMPLER_MAX_ATTEMPTS` attempts and then reports
the last attempt's reason: `ERR_IN_FLIGHT` for a count of 0, `ERR_UNSTABLE` for
readings that changed.

### The latch

A sample cannot see a lap that was lost before it started: once the interrupt
has run, both flags are clear and the lap count is simply one short. The event
functions catch it. A half-transfer event that finds transfer-complete
pending, or a transfer-complete event that finds half-transfer pending, means
the interrupt was held off for at least half a lap. Either sets a latch.
While it is set a sample reports `ERR_UNCERTAIN`, or `ERR_STOPPED` if the
producer has also stopped. `sts_dma_sampler_reset` and `sts_dma_sampler_init`
clear it. The latch is conservative: it is also set when the delay lost
nothing.

### What the port must do

| Result | Port action |
| --- | --- |
| `OK` | Use the position. |
| `ERR_UNSTABLE` | Sample again later. |
| `ERR_IN_FLIGHT` | Sample again later. A circular DMA reloads its count automatically, so a count that stays at 0 points at the DMA configuration. |
| `ERR_UNCERTAIN`, `ERR_STOPPED` | Abandon the transaction, stop the producer, reset the sampler, start the producer again and discard the ring to the new session's position. |
| `ERR_NULL_PTR` | Fix the call: a required pointer is NULL, or the sampler was never initialised. |
| `ERR_INVALID` | Fix the capacity: it is not a power of two from 2 to 32768, or the count exceeded it. |

- Call the event functions only from the DMA interrupt, after the handler has
  cleared the flag of that event.
- Call sample from one consumer context that cannot preempt the DMA
  interrupt. A sample taken between the handler clearing a flag and its event
  function would not see that lap.
- Call reset from that same context, and only while the DMA interrupt cannot
  run. A reset during a sample, from an error callback for example, lets the
  sample return a position of the old session.
- Report as stopped every state in which the DMA no longer fills the buffer.
- Serve the DMA interrupt within half a lap. A longer delay is reported as
  uncertainty, not as a wrong position.

The lap count and the latch are written in the interrupt and read by the
consumer, so both are `volatile`. The consumer never writes them outside reset,
and a single aligned 32-bit read is atomic on the Cortex-M targets. A port to a
core where it is not must make that read atomic.

As with the ring view, only a zero-initialised sampler can be recognised as
not initialised; an uninitialised local one holds indeterminate values.
