# Fault injection

`FaultInjector` (include/udssim/fault_injector.hpp) sits between a node and the bus and damages the frames that
node **sends**. Rules are tried in order; the first one whose matcher accepts the frame and whose `skip`/`count`
window covers it applies. A rule only counts the frames that reach it, so an earlier rule that took a frame hides
it from the later ones.

| Action | Effect |
|---|---|
| `Drop` | the frame never reaches the bus; the sender is told it went out |
| `Duplicate` | the frame is sent twice |
| `Delay` | the frame is held for `delay_ms` of the (simulated) clock and sent on a later call |
| `Corrupt` | `data[corrupt_index] ^= corrupt_mask` |

Matchers: `match_id(id)`, `match_isotp(id, pci)` where `pci` is 0 single, 1 first, 2 consecutive, 3 flow control
(`id` 0 means any id), or any lambda.

## Scenarios in `tests/test_integration_faults.cpp`

All run on simulated time, tester and ECU in one thread, no hardware.

| Scenario | Rule | Observed behaviour (asserted) |
|---|---|---|
| Flow control from the ECU lost while the tester sends a 21 byte request | drop the first FC from 0x7E8 | tester: transport error `N_Bs` after 1000 ms; the ECU's reception expires with `N_Cr`; both work again afterwards |
| A CF of the request is lost | drop the first CF from the tester | the ECU aborts on the next sequence number (`WRONG_SN`), the tester times out waiting for the answer (300 ms), next request works |
| A CF of a 600 byte answer is lost in the middle | drop the 4th CF from the ECU | the tester's link aborts on the sequence number, no partial data is delivered, the retry works |
| The **last** CF of the answer is lost | drop the 86th CF | no sequence number can show it; the tester's receiver expires with `N_Cr` after 1000 ms |
| Flow control of the tester lost while the ECU sends a long answer | drop the FC from 0x7E0 | the ECU waits `N_Bs`; a request sent meanwhile gets no answer; after the ECU's timeout it recovers |
| STmin violated by the sender | frames sent by hand, 1 ms apart, ECU asked for 20 ms | counted in `stmin_violations` (2), still delivered; with `strict_stmin` it would abort (unit tested in ISO-TP) |
| Duplicated frames | duplicate every frame the tester sends | the ECU sees each request twice; the client still gets the right answers, a stray second answer to TesterPresent is not taken for the answer to the next request (different service id) |
| Late answer | delay the ECU's frames 400 ms | client timeout at 300 ms; once the rule is removed the next request works |
| Corrupted DID byte | flip bits of the DID in a single frame | the ECU answers "request out of range", it does not return another DID's data |
| Tester cable cut | drop everything from the tester | S3 expires: the ECU is back in the default session after 5 s |

The ISO-TP unit tests do the same at frame level without UDS: lost FF, lost FC, duplicated CF, WAIT frames,
overflow, busy bus (`N_As`, `N_Ar`), hard send errors, and a seeded fuzz run (see
[isotp-state-machine.md](isotp-state-machine.md)).

## Known blind spot

The client cannot tell a **late answer to an earlier request** from the answer to a new request that has the
same service id: UDS has no request counter. The client drops answers that arrive before a request is sent, and
ignores answers with another service id, but a late positive answer to the previous `ReadDataByIdentifier` could
be taken for the answer to the next one. Real testers have the same problem and handle it with longer timeouts
and by checking the echoed DID; this client does not check the DID yet.
