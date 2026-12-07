# ADR-0010: Wi-Fi / TCP transport for protocol v0

- **Status:** Accepted (option 1; project owner, 2026-12-07)
- **Date:** 2026-12-07
- **Deciders:** project owner

## Context
So far a device connects over USB serial only (Phase 2–3). Phase 4 adds a
network link so that a robot can run without a USB cable, for example an
ESP32 or a Raspberry Pi Pico W on Wi-Fi
([PROJECT_SPEC.md](../PROJECT_SPEC.md) §10, step 4: "separate transport,
protocol and drivers"). The backend already keeps transports apart from the
protocol ([ARCHITECTURE.md](../ARCHITECTURE.md)), and
`hw.connect {transport: "tcp", host, port}` is reserved in the WebSocket API
(it answers `NOT_AVAILABLE` today).

Questions to settle before any code:
1. What goes over the socket: protocol v0 unchanged, or something new?
2. Who listens: the device or the backend?
3. How many hosts may talk to one device at a time?
4. Who may connect? A serial cable is physically private; a network is not.
5. How does a lost link stop the motors?

## Options considered
1. **Plain TCP, protocol v0 unchanged, the device listens, one client at a
   time, no authentication in v0; for a network you trust.**
   - Pro: the same bytes as serial, so the codec, `DeviceClient`, FakeDevice,
     the firmware and the conformance suite work unchanged over it. Simple
     to build on an ESP32 or Pico W (`WiFiServer`). The watchdog already
     stops the motors when the link dies.
   - Con: anyone on the same network who finds the device can connect and
     move it while no one else is connected. Data is not encrypted.
2. **TCP + a shared secret** (a pairing code set in the firmware, sent in
   `HELLO`).
   - Pro: a stranger on the network can't drive the robot.
   - Con: changes `HELLO` (a protocol change), needs secret storage on every
     board and a place to type it in the UI. Without TLS the code can still
     be sniffed, so it stops accidents, not attackers.
3. **TLS + client certificates.**
   - Pro: real security.
   - Con: heavy on small MCUs (RAM, CPU, certificate handling), and a lot of
     setup for a beginner. Out of proportion for a hobby bench.
4. **The backend listens and devices connect out to it.**
   - Pro: no need to know the device's address.
   - Con: the device must know the PC's address instead, which is worse for a
     laptop on DHCP; and the backend would open a port on the network, which
     it never does today (it listens on `127.0.0.1` only).

## Decision
**Option 1**, with these rules:
- **Same bytes as serial:** protocol v0 lines with CRC, unchanged. TCP
  doesn't make the CRC redundant: it also catches firmware buffer bugs. The
  ACK timeout over TCP is 300 ms (DEVICE_PROTOCOL.md §5 already says so).
- **The device listens** on TCP port **5757** by default (set in the board
  config). The backend connects out; it still listens on `127.0.0.1` only.
- **One client at a time.** While a client is connected, the device accepts
  a second connection only to send one line, `# busy`, and close it. The
  backend shows that as "another computer is connected to this device".
- **A lost link is a silent host.** The watchdog (`watchdog_ms`) stops every
  enabled channel and latches `WATCHDOG`, exactly as over serial. The device
  also closes the socket when it sees the link drop, and then accepts the
  next client.
- **No authentication in v0.** The UI says so in plain words before the first
  network connect: *"Anyone on this network could connect to this device.
  Use it only on a network you trust, and keep the E-stop within reach."*
  Wi-Fi credentials live in a git-ignored `wifi_secrets.h` on the device,
  never in the repository.
- **Discovery:** the user types the address (`host` or IP, and the port) in
  phase 4; the app remembers recent ones. mDNS discovery
  (`_robosim._tcp.local`) is a follow-up.
- Option 2 (a pairing code) can be added later as an optional `HELLO` field
  without breaking v0 devices.

## Consequences
- Positive: one transport file in the backend (`transports/tcp.py`), one
  `ITransport` in the firmware, and every existing test (codec, conformance,
  e2e) runs over TCP too.
- Negative: on a shared network the device is open to anyone who can reach
  it. This is accepted for a bench on a home or lab network, and stated in
  the UI and in SAFETY.md. A school or office network needs option 2 or 3
  first.
- Follow-up: mDNS discovery; an optional pairing code (option 2) if the
  project is used on shared networks.
