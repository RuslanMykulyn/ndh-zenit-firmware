# NDH Zenit protocol (version 1)

[Česká verze](PROTOCOL.md) (the Czech text is the original; if the two differ, it wins)

The definition of the binary protocol between the firmware and the web app. It follows chapter 7.3 of the product specification (not published); where the specification leaves a choice open, the decision is marked **Clarification**.

**Status:** the app side (encoding, decoding, CRC, shot assembly) is covered by tests. On a real board, firmware 0.1.0 was checked over USB and over Bluetooth in Chrome. Everything added later has **not been verified on hardware**.

**Added in firmware 0.2.0, not verified on hardware:** command 0x0A POWER_OFF and the `uptime_ms` field in STATUS (payload 33 B instead of 29 B). Both only use a free command code or append to the end of a frame; older frames and commands are unchanged.

The product used to be called "NDH DryFire" and is now "NDH Zenit". **Nothing was renamed on the wire except the Bluetooth device name** (`NDH-Zenit`): the magic `'D'`,`'F'` in SHOT_HEADER and the UUIDs are unchanged.

All numbers are **little-endian**. `f32` = IEEE 754 float32.

## Transports

| Transport | How a frame is carried |
|---|---|
| Bluetooth LE | one frame = one notification (Data) or one write (Control) |
| USB serial (115200) | board → app: a line `F:<base64 frame>\n`; app → board: a line `C:<base64 command>\n`. All other lines are text diagnostics and the app ignores them (except when replaying an old log, specification chapter 7.3). |

## GATT

The device advertises as `NDH-Zenit` (firmware 0.1.x: `NDH-DryFire`) and includes the service UUID in its advertisement. The app should filter by service UUID, not by name.

| Item | UUID | Property |
|---|---|---|
| Service | `d5b00001-dce6-481c-8339-f16796477682` | |
| Control | `d5b00002-dce6-481c-8339-f16796477682` | Write / Write without response |
| Data | `d5b00003-dce6-481c-8339-f16796477682` | Notify |
| Info | `d5b00004-dce6-481c-8339-f16796477682` | Read |

**Info** (Clarification): UTF-8 text `fw=0.3.0;proto=1;rate=416;mtu=247`.

## Control (app → board)

`code (u8) · parameters`

| Code | Command | Parameters |
|---|---|---|
| 0x01 | Zero the gyro now | – |
| 0x02 | Calibrate the barrel axis | – |
| 0x03 | Set the shock threshold | `f32` g |
| 0x04 | Set the sound threshold | `u16` |
| 0x05 | Set the minimum gap between shots | `u16` ms |
| 0x06 | Live stream on/off | `u8` 0/1 |
| 0x07 | Send status | – |
| 0x08 | Resend a shot | `u16` id |
| 0x09 | Require stillness before the shock, on/off (**added**, not in the specification; **off by default** since firmware 0.3.0) | `u8` 0/1 |
| 0x0A | Power the board off (System OFF), **not verified on hardware** | `u8` magic `0xA5` |

### 0x0A POWER_OFF (added in firmware 0.2.0, not verified on hardware)

Command bytes: `0A A5`. The `u8` parameter must be exactly `0xA5`; **any other value, or a missing parameter, is ignored** (the board stays on and answers with neither STATUS nor ERROR). The same applies on Control (BLE) and USB (`C:<base64 of 0A A5>`).

What the board does after a valid command:

1. If a shot is being recorded, power-off waits until the recording ends. The board then waits for the shot to finish sending on the channel the command came from, but at most 2 s after the command arrived (an unfinished transfer is then dropped; the shot stays only in RAM, which power-off clears).
2. It saves pending settings (thresholds) to the board's memory, turns the LED off, disconnects the Bluetooth client (skipped if none is connected) and enters **System OFF**.
3. **There is no confirmation.** The app detects power-off by the connection dropping (BLE disconnect, or USB stops answering). No STATUS or ERROR is sent.

**The board cannot be woken over Bluetooth or by a USB command.** Only a **short press of the USER button** wakes it (GPIO SENSE low, P0.00); on battery power only, disconnecting and reconnecting power also works. After waking, the board starts as after a reset (nothing is kept in RAM: stored shots and their ids are lost, saved settings remain). The app must tell the user that the board is switched on with the button.

For debugging in the Serial Monitor, the text command is `v`.

## Data (board → app)

Every notification: `type (u8) · sequence (u8) · payload`. The sequence is a counter of all sent notifications modulo 256 (the app uses it to detect a lost frame).

| Type | Name |
|---|---|
| 0x01 | SHOT_HEADER |
| 0x02 | SHOT_CHUNK |
| 0x03 | SHOT_END |
| 0x10 | STATUS |
| 0x20 | LIVE |
| 0x30 | ERROR |

### 0x01 SHOT_HEADER (payload 56 B)

| Offset | Type | Field |
|---|---|---|
| 0 | u8[2] | magic `'D'`,`'F'` |
| 2 | u8 | protocol version (1) |
| 3 | u16 | shot id |
| 5 | u16 | n = number of samples |
| 7 | u16 | index of the sample at t = 0 (the click) |
| 9 | u16 | sample rate × 10 (4160 = 416.0 Hz) |
| 11 | f32 | gyro: °/s per LSB |
| 15 | f32 | accelerometer: g per LSB |
| 19 | f32[3] | gyro bias in LSB |
| 31 | f32 | peak shock (g) |
| 35 | u16 | peak sound (block range ÷ 100) |
| 37 | u32 | time since power-on (ms) at t = 0. This is the board's `millis()`, **the same clock as `uptime_ms` in STATUS** (offset 29) |
| 41 | u8[3] | firmware version major, minor, patch |
| 44 | f32[3] | barrel axis in board coordinates (**Clarification**: the specification does not put it in the header, but its data model stores it with every shot) |

56 B of payload in total (+ 2 B type and sequence).

### 0x02 SHOT_CHUNK

`offset (u16, index of the first sample in this chunk) · samples` (**Clarification**: the offset is extra, so that a gap can be detected). One sample = 12 B: `gx,gy,gz,ax,ay,az` as `i16`, oldest first. Samples in a chunk = (payload length − 2) / 12. Chunks follow each other without gaps: a chunk's offset = the sum of the samples in all previous chunks.

The chunk size depends on the negotiated MTU (notification payload = MTU − 3, minus 2 B of frame header, minus 2 B of offset; rounded down to a multiple of 12). At least 1 sample per chunk. The firmware must get the MTU from the link layer; the app must not assume it.

### 0x03 SHOT_END (payload 4 B)

`id (u16) · crc16 (u16)`. The CRC is **CRC-16/CCITT-FALSE** (poly 0x1021, init 0xFFFF, no reflection, no xorout) over **all sample bytes** in the order sent (n × 12 B), without chunk headers. The check value for the string `123456789` is `0x29B1`.

### 0x10 STATUS (payload 33 B)

| Offset | Type | Field |
|---|---|---|
| 0 | u8 | battery %, 255 = unknown |
| 1 | u8 | calibration: bit0 gyro zero, bit1 barrel axis, bit2 cant |
| 2 | f32 | shock threshold (g) |
| 6 | u16 | sound threshold |
| 8 | u16 | minimum gap between shots (ms) |
| 10 | u8 | live stream on (0/1) |
| 11 | u8[3] | firmware version |
| 14 | u8 | number of shots held in RAM |
| 15 | u16 | id of the last shot |
| 17 | f32[3] | barrel axis (**Clarification**, the app stores it with the weapon) |
| 29 | u32 | `uptime_ms` = the board's `millis()` when the frame is built (**added in firmware 0.2.0, not verified on hardware**) |

A complete STATUS frame is 35 B (2 B type and sequence + 33 B payload). `uptime_ms` is appended **at the end**; nothing before it moved. **A STATUS without this field (payload 29 B, frame 31 B) comes from older firmware (0.1.x), and the app accepts it.**

What `uptime_ms` is for: the app sends several 0x07 commands (send status), measures the response time and computes the offset between the phone clock and the board clock. It can then convert shot times (`time since power-on` in SHOT_HEADER) to the phone clock, for example relative to the start beep. Both fields come from `millis()`; STATUS is just later by the time between t = 0 and building the frame. The value is a `u32` in ms and overflows after about 49.7 days. The frame is built just before sending, but over BLE it may wait for a free slot in the core's queue, so the error is in the range of milliseconds to tens of milliseconds (not measured on hardware). The smallest notification limit that fits STATUS is now 35 B (previously 31 B).

### 0x20 LIVE (payload 48 B)

4 samples of 12 B each (as in a shot), for a 50 Hz display.

### 0x30 ERROR (payload 1 B)

| Code | Meaning |
|---|---|
| 1 | IMU not responding |
| 2 | gyro zeroing failed (movement) |
| 3 | barrel axis calibration failed (movement or bad vector) |
| 4 | unknown shot (command 0x08 with an unknown id) |
| 5 | memory full |

## Resending a shot

After SHOT_END the app checks the CRC. On a mismatch (or a lost frame) it sends command 0x08 with the shot id. The board keeps at least the last 5 shots in RAM and sends the shot again (same id). The app retries at most twice, then discards the shot and tells the user.
