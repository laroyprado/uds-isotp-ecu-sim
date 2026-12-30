# Interop with cpp-can-gateway

[cpp-can-gateway](https://github.com/laroyprado/cpp-can-gateway) reads CAN frames (a `candump -L` log or a live
SocketCAN interface), decodes signals described in a text file and writes JSON, SQLite or MQTT. This simulator
speaks the formats it expects, so the two can be chained without changing the gateway.

## What is shared

1. **Signal file.** `contract/signals.cfg` is in the gateway's format (`name id start length u|s factor offset unit`,
   bits numbered from the least significant bit of byte 0). The ECU broadcasts one frame per CAN id every 100 ms:

   | Signal | CAN id | Bits | Scaling |
   |---|---|---|---|
   | engine_rpm | 0x100 | 0..15 | x 0.25 rpm |
   | coolant_temp | 0x101 | 0..7 | x 1, offset -40 C |
   | vehicle_speed | 0x102 | 0..7 | x 1 km/h |

   The first two are the same ids the gateway's own `examples/signals.cfg` uses. The same values can be read over
   UDS as DIDs 0x0100, 0x0101 and 0x0102 (raw value, big endian, as UDS usually carries numbers).
2. **Log format.** `uds_cli --log FILE` and `ecu_sim --log FILE` write `candump -L` lines, for example
   `(1700000000.012000) vcan0 7E0#0322F190CCCCCCCC`. The timestamps start at 1700000000 plus the time since the
   program started; they are not wall-clock times.

## Replaying a session

```
uds_cli --bus virtual --log session.candump --signals contract/signals.cfg \
        --set engine_rpm=2500 --set coolant_temp=90 -e "session 03" -e "read 0100 0101" -e "sleep 450"
cangw --replay session.candump --signals contract/signals.cfg --out decoded.jsonl
```

`decoded.jsonl` has the UDS frames (ids 0x7e0 and 0x7e8, no signals, the gateway only knows what the signal file
describes) mixed with the signal frames:

```
{"ts":...,"iface":"virtual0","id":"0x100","ext":false,"data":"1027","signals":{"engine_rpm":{"value":2500,"unit":"rpm"}}}
```

`scripts/interop_gateway.py` does exactly this, and checks that the gateway decodes 2500 rpm, 90 C and 42 km/h
and that the UDS read returns the same raw values.

## Live, on Linux

```
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
ecu_sim --bus vcan0 &
cangw --can vcan0 --signals contract/signals.cfg --out live.jsonl &
uds_cli --bus vcan0 -e "session 03" -e "read 0100"
```

The gateway sees the tester and the ECU frames and the signal frames in the same stream. **This live chain has not
been run**: the gateway's SocketCAN input is itself still untested on a real interface. The log replay above is what
is tested.

## In CI

The `gateway-interop` job builds the gateway and runs `interop_gateway.py`. The gateway repository is private, so
the job needs a read token in the secret `GATEWAY_READ_TOKEN`; without the secret its steps are skipped and the job
shows green without having tested anything. See the open issue about the secret.
