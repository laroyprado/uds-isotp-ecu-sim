# Architecture notes

Written before the code, to keep the pieces apart. They are updated at the end of the project with what was
actually built.

## Goal

A UDS diagnostic conversation between a tester and an ECU, both simulated, that can run

- on any PC, on an in-memory CAN bus, with simulated time, so the tests need no hardware and no waiting;
- on Linux SocketCAN (`vcan0`, `can0`), so the same code can be pointed at a real bus.

## Layers

```
  tester (client, command line)          ECU simulator (sessions, DIDs, DTCs, security)
            |  UDS messages                          |
            v                                        v
        ISO-TP link  <----- CAN frames ----->    ISO-TP links
            |                                        |
            +------------ CanBus interface ----------+
                virtual (memory)   SocketCAN   + decorators: fault injector, frame logger
```

## Decisions made up front

- **ISO-TP in C11, no heap, no OS calls.** It is the part that could go into firmware, and the next project (a CAN
  bootloader) needs it. The caller owns the buffers and passes the time in, in milliseconds.
- **UDS and the tools in C++17.** No such limits there.
- **Nothing blocks by itself.** The ECU is `poll()`ed; the client waits by calling a function it is given. Tests
  give it a function that moves a simulated clock, so timeouts of seconds cost microseconds.
- **Faults are injected on the bus**, not inside the code under test: a decorator drops, duplicates, delays or
  corrupts frames that match a rule.
- **The signal file is the format of cpp-can-gateway**, so the simulator's broadcast frames can be decoded by it.

## Test plan

1. ISO-TP alone, with two links wired back to back: every frame type, flow control parameters, every timeout,
   malformed frames, lost frames, a seeded fuzz run.
2. Bus implementations.
3. Each UDS service through the client, positive and negative cases.
4. Client and ECU over a damaged bus.
5. Real sockets on `vcan0` in CI.
