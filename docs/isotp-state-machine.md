# ISO-TP state machine (`src/isotp/isotp.c`)

ISO 15765-2 for classic CAN, as implemented here. A *link* is one pair of CAN ids (`tx_id`, `rx_id`).
Sending and receiving are two independent state machines inside the same link, so both directions can be
busy at the same time. Flow control frames that arrive on `rx_id` belong to the transmitter, single, first
and consecutive frames belong to the receiver; the PCI type in the first byte decides.

All time is a `uint32_t` millisecond counter given by the caller. Comparisons use `(int32_t)(now - deadline) >= 0`,
so the 49-day wrap around is harmless (there is a test that runs across the wrap).

## Frames

| PCI | Frame | Layout |
|---|---|---|
| `0x0N` | Single frame (SF) | `0N d1..dN`, `N` = 1..7 |
| `0x1H LL` | First frame (FF) | `1H LL d1..d6`, length = `HLL`, 8..4095 |
| `0x2S` | Consecutive frame (CF) | `2S d1..d7`, `S` = sequence number 0..F, starts at 1 after the FF |
| `0x3F BS ST` | Flow control (FC) | `F` = 0 continue, 1 wait, 2 overflow; `BS` block size; `ST` separation time |

With `padding` on (the default) every frame is sent with 8 data bytes, filled with `pad_byte` (0xCC).
Received frames may be shorter than 8 bytes.

## Transmit side

```
        isotp_send()
            |
            v
  +------------------+  frame sent   +------------------+   FC CTS   +------------------+
  |   TX_SEND        |-------------->|   TX_WAIT_FC     |----------->|   TX_SEND (CFs)  |
  |  (FF or SF)      |  (FF only)    | N_Bs timer       |            |  paced by STmin  |
  +------------------+               +------------------+            +------------------+
        | SF sent                       ^   | FC WAIT: restart N_Bs        | last CF sent
        v                               |   | (up to max_fc_wait)          v
     TX_IDLE <-------- done ------------+---+------------------------- TX_IDLE
                                        |        block of BS frames sent
                                        +--------------- back to TX_WAIT_FC
```

| Situation | What happens | Result code |
|---|---|---|
| frame cannot be sent (`SEND_BUSY`) for `n_as_ms` | abort | `ISOTP_E_N_AS` |
| `send` callback returns an error | abort | `ISOTP_E_BUS` |
| no flow control `n_bs_ms` after the FF, or after the last CF of a block | abort | `ISOTP_E_N_BS` |
| FC with flow status 1 (WAIT) | restart N_Bs; more than `max_fc_wait` in a row aborts | `ISOTP_E_WFT_OVRN` |
| FC with flow status 2 (overflow) | abort | `ISOTP_E_BUF_OVFLW` |
| FC with a reserved flow status | abort | `ISOTP_E_INVALID_FS` |
| FC shorter than 3 bytes | abort | `ISOTP_E_DLC` |
| FC when not waiting for one | ignored, counted in `rx_ignored` | - |

Separation time: `ST` 0..0x7F is milliseconds, 0xF1..0xF9 is 100..900 microseconds, anything else is read as
127 ms (what the standard asks for reserved values). The clock has millisecond resolution, so the microsecond
codes are rounded **up** to 1 ms: the transmitter is slower than allowed, never faster. The first CF after a
flow control goes out immediately; later ones wait `ST` after the previous one.

The payload is **not copied**: the caller keeps it valid until `ISOTP_EV_TX_DONE` or `ISOTP_EV_TX_ABORTED`.
A single frame can complete inside `isotp_send` itself.

## Receive side

```
                  SF: delivered at once
   +----------+  <--------------------------+
   | RX_IDLE  |                              |
   +----------+                              |
        | FF that fits                       |
        v                                    |
   +--------------+   FC sent    +--------------+    last CF: message delivered
   | RX_SEND_FC   |------------>| RX_WAIT_CF   |----------------------------------> RX_IDLE
   | N_Ar timer   |<------------| N_Cr timer   |
   +--------------+  block of    +--------------+
                     BS CFs done     ^   |
                                     +---+  CF with the right sequence number, N_Cr restarts
```

| Situation | What happens | Result code |
|---|---|---|
| FF longer than `rx_cap` | an overflow FC is sent, the transfer is dropped | `ISOTP_E_BUF_OVFLW` |
| FC cannot be sent for `n_ar_ms` | abort | `ISOTP_E_N_AR` |
| next CF later than `n_cr_ms` | abort, partial data is discarded | `ISOTP_E_N_CR` |
| CF with the wrong sequence number (lost or duplicated CF) | abort | `ISOTP_E_WRONG_SN` |
| SF or FF while a message is being received | the running reception is aborted, the new frame is handled | `ISOTP_E_UNEXP_PDU` |
| CF shorter than the bytes still missing | abort | `ISOTP_E_DLC` |
| CF without a running reception | ignored | - |
| SF with length 0 or 8..15, SF longer than its frame, FF with length below 8, FF shorter than 8 bytes, reserved PCI | ignored, counted | - |
| CF earlier than our `st_min` | counted in `stmin_violations`; aborts only with `strict_stmin` | `ISOTP_E_STMIN` |

A message is handed to `on_message` only when it is complete; a partial message is never delivered. The
buffer pointer is valid only during the callback. The receiver never sends flow control WAIT frames and
never asks for a block size it cannot hold: it checks the length in the FF against `rx_cap`.

`single_frame_only` turns a link into a functional-addressing receiver: FFs are ignored and no flow control
is ever sent.

## What is not implemented

- CAN FD (frames longer than 8 bytes, `FF_DL` escape for messages above 4095 bytes).
- Extended and mixed addressing (an address byte in the data). 29-bit CAN ids work (`extended = 1`).
- Flow control WAIT generated by the receiver; the receiver always answers CTS.
- Sub-millisecond STmin.

## How it is tested

`tests/test_isotp_basic.c` (normal transfers, block size and STmin, duplex, wrap around), `test_isotp_errors.c`
(every row of the tables above) and `test_isotp_fuzz.c` (random frames with canaries around the buffer; random
transfers; lossy buses where a message must arrive intact or not at all). They use a rig of two links wired
back to back with a simulated clock, in `tests/isotp_rig.h`.
