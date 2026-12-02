# Edge telemetry firmware for electric scooters

Firmware core for an in-vehicle telematics unit: it reads the scooter's CAN bus at 1 Hz, turns the raw readings into a few dozen conclusions a day on the device, stores them in flash, and uploads them to a server over a cellular link that drops, delays and repeats.

It is written in plain C99 with no platform dependencies, so the same code that will run on the microcontroller compiles and is tested on a laptop. No hardware is needed to build or test it, and no real vehicle or fleet data is included.

## The networking problems it solves

**Bandwidth.** Raw 1 Hz telemetry is about 26 MB per vehicle per day, more than an IoT SIM plan allows. The device uploads conclusions instead (trips, overspeed runs, faults, health), which is about 50 kB per day. Samples kept on flash are delta-encoded with zigzag and LEB128 varints, so a parked vehicle costs about 3 bytes a second ([tlm_codec.h](firmware/include/tlm/tlm_codec.h)).

**Unreliable links: store and forward.** Every event goes into an append-only ring buffer on flash before anything is sent ([tlm_ringbuf.h](firmware/include/tlm/tlm_ringbuf.h)). A dead SIM, a coverage hole or a server outage costs no data. Each record has a CRC, so a corrupted block is skipped rather than read as garbage. The write head rotates through the blocks, which also spreads flash wear evenly.

**At-least-once delivery, exactly-once storage.** The uplink ([tlm_uplink.h](firmware/include/tlm/tlm_uplink.h)) retries a batch until the server acknowledges it. A retry is rebuilt byte for byte from the last acknowledged position, so its SHA-256 matches and the server can drop it as a duplicate. The acknowledged position is kept in flash, so a reboot doesn't resend everything.

**Thundering herd.** When a regional outage ends, thousands of devices try to reconnect at once. Backoff is exponential with ±25% per-device jitter. The per-device hash is FNV-1a with an avalanche step, because sequential device IDs fed into a weak hash gave backoffs only milliseconds apart. [tools/scale_sim.c](tools/scale_sim.c) simulates 20,000 devices recovering from an outage and reports the peak arrivals per second the server must absorb.

**Authentication.** Each batch is signed with HMAC-SHA256 using a per-device key derived from a server-held master key ([tlm_hmac.h](firmware/include/tlm/tlm_hmac.h)). Dumping one unit then compromises one device, not the whole fleet. SHA-256 and HMAC are implemented from scratch with no allocation and checked against the FIPS 180-4 and RFC 4231 test vectors.

**Wire format.** Batches are JSON, formatted with fixed-point integers by hand because the target MCU has no FPU ([tlm_envelope.h](firmware/include/tlm/tlm_envelope.h)). A batch that would overflow its buffer is rejected and never sent truncated. New record types are added under new `type` values that older servers simply ignore.

**Two vehicle buses.** The signal table ([tlm_signals.h](firmware/include/tlm/tlm_signals.h)) tracks two buses: CAN at 250 kbps and an auxiliary bus that may be CAN, RS485 or UART. Each signal has its own maximum age, and a bus that goes quiet makes every signal on it invalid. Stale values are reported as "no data", never as zero.

## Edge processing

The edge engine ([tlm_edge.h](firmware/include/tlm/tlm_edge.h)) takes one sample at a time and has no malloc, file I/O, sockets or clock calls:

- **Trips:** split on a 5-minute gap, with distance from both GPS and the wheel.
- **GPS distance gate:** rejects fix jumps using the implied speed, the receiver's Doppler speed and outage length ([tlm_geo.h](firmware/include/tlm/tlm_geo.h)).
- **Energy:** integrated in int64 millijoules, with discharge and regen counted separately.
- **Overspeed:** detected with hysteresis.
- **Payload mass:** estimated from launch dynamics with least-squares regression.
- **Remote immobilise:** an interlock that never cuts power to a moving vehicle ([tlm_interlock.h](firmware/include/tlm/tlm_interlock.h)).

## Build and test

You need a C99 compiler and `make` (for example gcc or clang on Linux or macOS, or MSYS2 or WSL on Windows).

```sh
make -C firmware test     # unit tests, host build
make -C firmware scale    # build the 20,000-device reconnect simulation
./firmware/build/tlm-scale
make -C firmware sign     # build the batch signer
./firmware/build/tlm-sign <master-secret> <device-id> out.json
```

## Layout

```
firmware/include/tlm/   public headers; each starts with a design note
firmware/src/           codec, ring buffer, uplink, HMAC, envelope, signals
firmware/src/edge/      trip, overspeed, launch, interlock, edge engine
firmware/src/platform/  flash simulator that enforces real NAND write rules
firmware/test/          unit tests
tools/                  outage-recovery simulation and batch signer
```

## Status

The firmware has only been tested on a host computer; nothing has run on hardware yet. The peripheral drivers (CAN controller, modem, GNSS, flash chip) aren't included. Everything above the driver layer is.
