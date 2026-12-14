# OpenMBot Link over TCP (v1)

LAN-only transport for the existing OpenMBot Link protocol. Never expose it to the internet.
It authenticates and protects integrity and ordering; it does **not** encrypt.

- Port: TCP 7447 on the robot. One authenticated connection is active; a newly authenticated
  connection evicts the previous one and disarms motion.
- Key `K`: 32 random bytes, provisioned over USB maintenance to `/link.key` on the robot's
  LittleFS and kept by the host outside the repository (file mode 0600).
- `HMAC` is HMAC-SHA256. Labels are ASCII byte strings without terminator.

## Handshake (2 s deadline)

1. Server → client: `b"OMBT1"` (5 bytes) ‖ `S` (16 random bytes).
2. Client → server: `C` (16 random bytes) ‖ `HMAC(K, b"OpenMBot Link TCP v1 client" ‖ S ‖ C)` (32 bytes).
3. Server verifies in constant time. On failure it closes the socket without replying.
   On success: server → client `HMAC(K, b"OpenMBot Link TCP v1 server" ‖ C ‖ S)` (32 bytes).
   The client verifies in constant time and closes on mismatch.
4. Session key `SK = HMAC(K, b"OpenMBot Link TCP v1 session" ‖ S ‖ C)` (32 bytes).

## Records

Each record carries exactly one existing Link frame, COBS-encoded **without** its trailing `0x00` delimiter:

`len` (1 byte, 1..250) ‖ `payload` (`len` bytes) ‖ `tag` (8 bytes)

`tag = HMAC(SK, dir ‖ ctr ‖ len ‖ payload)[:8]`, where `dir` is `0x01` client→server and `0x02`
server→client, and `ctr` is a little-endian uint32 per-direction record counter starting at 0
and incremented after every record. A bad tag, zero or oversized `len`, or counter wrap closes the
connection. The receiver appends the `0x00` delimiter and feeds the frame to the unchanged Link
decoder (CRC, session, correlation).

## Motion safety

- TCP sessions use their own motion owner; USB and TCP cannot renew each other's lease. STOP is
  accepted from either. Any HELLO on either transport disarms motion (USB can always pre-empt).
- While armed, if more than 250 ms pass between authenticated records from the client, the robot
  disarms (`LINK_LOST`) and refuses DRIVE until a new ARM. Socket close, handshake failure and
  eviction also disarm immediately. The lease (≤500 ms) remains the backstop.
- Teleoperation clients renew DRIVE at 10–20 Hz with a 300 ms lifetime.
- MAINTENANCE is refused over TCP. Provisioning and firmware updates use USB with motion disarmed.
