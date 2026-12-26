# NDH Zenit firmware v1 (0.3.0)

[Česká verze](FIRMWARE.md) (the Czech text is the original; if the two differ, it wins)

Firmware for the **Seeed XIAO nRF54L15 Sense** (Arduino, core `lolren/nrf54-arduino-core`). It measures motion, detects the trigger click and sends the **raw data window and its metadata** over Bluetooth and USB as described in [PROTOCOL.en.md](PROTOCOL.en.md). It judges nothing (no score, no advice); all analysis happens in the web app.

To install it, see [INSTALL.md](INSTALL.md).

**Rename:** the product used to be called NDH DryFire and is now NDH Zenit. The folder and sketch are `NDH_Zenit`, the Bluetooth name is `NDH-Zenit`. The protocol magic `'D'`,`'F'`, the `NDH_*` macros and the UUIDs are unchanged. The storage namespace on the board (`Preferences`, `dryfire`) was **deliberately not renamed**, so the calibrated barrel axis from earlier versions stays valid. References to `DryFireIDE.ino` point to the original prototype in `reference/`, which is not changed.

**New in 0.3.0 (compiled and simulated, never run on a board):** detection for a fast draw. Requiring stillness before the shock is off by default (draw and shot take 0.5–0.7 s), the sound threshold is 120 (was 100) and the minimum gap between shots is 300 ms (was 1 s). The app filters out weapon handling. Thresholds saved by firmware 0.2.0 or older are reset to the new defaults once, on first start; the barrel axis is kept.

**New in 0.2.0 (never run on a board):** command 0x0A POWER_OFF (System OFF, wake with the USER button, chapter 15), `uptime_ms` in STATUS (chapter 16), the rename.

Files:

| File | What it is |
|---|---|
| `firmware/NDH_Zenit/NDH_Zenit.ino` | the firmware |
| `firmware/NDH_Zenit/protocol.h` | frame encoding, CRC-16, base64, commands; no Arduino dependency, also compiles on a computer |
| `firmware/tests/crc_check.cpp` | protocol test on a computer (CRC `0x29B1`, base64, UUIDs, frame fields, shot assembly) |
| `firmware/tests/hostsim/` | simulation of the sketch logic on a computer (mock core + simulated IMU and microphone) |
| `firmware/tests/decode_usb_log.py` | decodes a Serial Monitor log (`F:` frames) without the app |
| `firmware/tools/build_check_novpr.sh` | compile check without the Arduino IDE (wrapper around `reference/tools/build_check.sh`) |

---

## 1. Status: what is written, compiled and verified

| What | Written | Compiled | Verified on hardware |
|---|---|---|---|
| IMU at 416 Hz, microphone, gyro zero, storing the barrel axis (`putBytes`) | yes (from `DryFireIDE.ino`) | yes | yes, with 0.1.0 and the prototype |
| Detection, 520-sample window, 6 shots held in RAM | yes | yes | 0.1.0 detection rules: 16 of 16 clicks. **0.3.0 defaults: no** |
| USB `F:` frames and CRC | yes | yes | yes (0.1.0) |
| Bluetooth: custom GATT service, advertising, MTU | yes | yes | yes (0.1.0, Chrome, MTU 247) |
| Thresholds in `Preferences` | yes | yes | **no** |
| Battery (ADC) | yes | yes | no, **estimate** |
| LED (active-low) | yes | yes | no |
| Frame encoding, CRC, base64 (`protocol.h`) | yes | yes (g++ on a Mac) | – (computer tests: 183 checks, all pass) |
| Sketch logic (computer simulation) | yes | yes (g++ on a Mac) | – (123 checks, all pass; a simulation is not hardware) |
| 0.2.0: POWER_OFF, System OFF, wake with USER, BLE disconnect before power-off | yes | yes | **no** |
| 0.2.0: board current in System OFF | – | – | **not measured** (chapter 15) |
| 0.2.0: `uptime_ms` in STATUS; rename to `NDH-Zenit` | yes | yes | **no** |

Known and open from the 0.1.0 test: with Bluetooth and USB active together about 14 % of IMU samples are dropped, and the accelerometer reads 0.94 g at rest.

### What exactly was compiled

- **0.3.0:** compiled with `arduino-cli` 1.6.0 (bundled with the Arduino IDE), core 1.0.24, FQBN `nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off`: 220,968 B of program storage (14 %), 110,164 B of RAM (42 %).
- **Without the Arduino IDE**, the wrapper script does a compile check:

  ```bash
  NRF54_CORE=~/Library/Arduino15/packages/nrf54l15clean/hardware/nrf54l15clean/1.0.24 \
    firmware/tools/build_check_novpr.sh firmware/NDH_Zenit/NDH_Zenit.ino
  ```

  The original `reference/tools/build_check.sh` is fixed to "VPR Enabled", where this firmware deliberately fails to compile.

Tests on a computer:

```bash
g++ -std=c++11 -Wall -Wextra -o /tmp/crc_check firmware/tests/crc_check.cpp && /tmp/crc_check
g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
```

---

## 2. The Bluetooth decision (checked in the core's source)

**A custom GATT service is possible, so it is implemented exactly as in [PROTOCOL.en.md](PROTOCOL.en.md)** (service + Control + Data + Info). `BLEUart` is not used. From the source of `libraries/Bluefruit52Lib`:

- `BLEService` and `BLECharacteristic` support 128-bit UUIDs from a byte array (**little-endian** order), the properties READ / WRITE / WRITE_WO_RESP / NOTIFY, `setMaxLen`, `setWriteCallback`, `notify()`, `notifyEnabled()`. Call `service.begin()` first, then `begin()` of each characteristic.
- Core examples doing the same: `examples/Peripheral/nrf_blinky`, `examples/Services/custom_hrm`.
- The UUIDs in `protocol.h` are reversed arrays; a computer test checks that they produce exactly `d5b00001-…` to `d5b00004-…`.

### How the firmware finds the MTU (and why the MTU alone is not enough)

- `currentAttMtu()` returns the negotiated ATT MTU; `maxNotificationValueLength()` returns the **largest value that fits one notification**: `min(MTU − 3, data packet length − 7)`.
- **The core does not fragment notifications:** `notify()` rejects a longer one and it is never sent. So the chunk size comes from `maxNotificationValueLength()` (at most 244 B).
- The core's notification queue has **8 slots**; when `notify()` returns `false`, the frame is kept and sent in a later `loop()` pass while sampling continues.
- **Minimum:** SHOT_HEADER is 58 B, STATUS 35 B, LIVE 50 B. With the default MTU of 23 (limit 20 B) **none of them fits**. So after a connection (after 3 s, then every 2 s, at most 4 times), if the limit is below 180 B, the firmware requests a longer data packet and MTU 247. **[ESTIMATE]** It is unknown whether this is enough for every client.
- If the MTU stays at 23, report it as a bug: the command `s` shows `mtu=…` and the frame limit.

### Core properties the firmware respects

- **Bluetooth is pump-driven:** the stack is serviced between `loop()` calls, not in an interrupt. So `loop()` must never block (no `delay()`, no waiting for a send). Everything long is split into steps.
- **RAM:** with the default "VPR Support: Enabled" the application gets only 96 kB of static data. Six shots of 6.3 kB plus the core with Bluetooth do not fit. **VPR Support must be Disabled**; otherwise the sketch deliberately fails to compile with an `#error`. **[ESTIMATE]** The firmware uses only the CPU, IMU, PDM and radio, so VPR is not needed.

---

## 3–4. Installation

See [INSTALL.md](INSTALL.md) (Arduino IDE, command line, or an AI assistant).

## 5. Serial Monitor: what you should see

1. Open the Serial Monitor at **115200 baud**, line ending **Newline** (or "Both NL & CR"; "No line ending" also works).
2. After power-on or reset (the messages from the firmware are in Czech without diacritics):

   ```
   NDH_Zenit 0.3.0 (proto 1). Napis ? pro napovedu.
   BLE: reklama zapnuta (NDH-Zenit)
   Osa hlavne neni zkalibrovana: hlaven k zemi a posli k
   Nech desku 2 s v klidu...
   F:AxAAAAEAAAAAAIA/ ... (a long line of letters and digits)
   Gyro vynulovano, muzes zacit.
   ```

   | Message | Meaning |
   |---|---|
   | `Napis ? pro napovedu` | type ? for help |
   | `reklama zapnuta` | advertising started |
   | `Osa hlavne neni zkalibrovana: hlaven k zemi a posli k` | barrel axis not calibrated: point the muzzle down and send `k` |
   | `Nech desku 2 s v klidu` | keep the board still for 2 s |
   | `Gyro vynulovano, muzes zacit` | gyro zeroed, you can start |
   | `Hlaven ulozena: x y z` | barrel axis saved |
   | `Kalibrace osy hlavne selhala` | barrel calibration failed |
   | `CHYBA: IMU nenalezeno` | ERROR: IMU not found |
   | `Vystrel #1  raz=…  mikrofon=…` | shot 1, shock, microphone |
   | `(raz 3.10 g zahozen: …)` | a shock was discarded; reason follows |

   Long lines starting with `F:` are **protocol frames** (base64). They are meant to be unreadable.
3. LED (active-low): **on** until the gyro is zeroed and the barrel axis calibrated; **blinking fast** = IMU error; **short blink** after each shot.

## 6. Calibration

1. **Gyro zero:** put the board (or the weapon with the board) down and **do not move it for 2 s**. The firmware does this by itself whenever the board is still. Command `z` forces a new zero.
2. **Barrel axis:** hold the weapon **with the muzzle pointing straight at the ground, still**, and send **`k`** (in the Serial Monitor, or use the calibration wizard in the app). Measuring takes 1 s. The value is stored on the board and survives power-off.
3. Until the axis is calibrated the firmware still records shots, but the app cannot compute directions correctly.

## 7. Testing clicks and USB frames

1. Send **`d`** (a status line once a second) and pull the trigger. `max_raz` and `max_mikrofon` show how strong the signal was.
2. About 1 s after a click you should see `Vystrel #1 …` followed by `F:` lines.
3. Notes on discarded shocks (on by default, toggle with `n`) say **why a shock was not counted**: `bez zvuku` = no sound, `odstup od minuleho` = too soon after the previous shot, `pohyb pred razem` = movement before the shock (only with `q1`), `gyro neni vynulovano` = gyro not zeroed, `buffer se jeste plni` = buffer still filling.
4. **Decoding without the app:** copy the Serial Monitor output into `log.txt` and run:

   ```bash
   python3 firmware/tests/decode_usb_log.py log.txt
   ```

   It checks base64, frame order and lengths, assembles every shot and compares the CRC. Success ends with `vystrelu: N, s dobrym CRC: N` (shots: N, with a good CRC: N) and exit code 0.
5. Sending one shot over USB takes about 0.8 s. Sampling continues meanwhile.

## 8. Testing Bluetooth (without the app)

1. Install **nRF Connect** (Nordic, free) on a phone and scan. The board advertises as **`NDH-Zenit`** with service UUID `d5b00001-dce6-481c-8339-f16796477682`.
2. Connect. You should see the service with three characteristics (…0002 Control, …0003 Data, …0004 Info).
3. Read **Info** (…0004): `fw=0.3.0;proto=1;rate=416;mtu=…`.
4. Enable **notifications** on Data (…0003). One **STATUS** frame arrives at once (35 B, starts with byte `10`).
5. Write hex `07` to **Control** (…0002): a STATUS arrives. Hex `08 01 00` resends shot 1.
6. Pull the trigger: SHOT_HEADER (58 B, starts with `01`, contains `44 46` = "DF"), then 26 chunks (244 B each, start with `02`) and SHOT_END (6 B, starts with `03`).
7. Send `s` in the Serial Monitor to see the negotiated `mtu` and frame limit.

## 9. Text commands (Serial Monitor)

Optional; the app does not need them. One command per line.

| Command | Meaning | Protocol command |
|---|---|---|
| `?` | help | – |
| `s` | print status (thresholds, calibration, BLE, MTU, battery) | – |
| `d` | status line once a second, on/off | – |
| `n` | notes about discarded shocks, on/off | – |
| `z` | zero the gyro again | 0x01 |
| `k` | calibrate the barrel axis (muzzle to the ground) | 0x02 |
| `t2.5` | shock threshold in g (0.05–16) | 0x03 |
| `m120` | sound threshold | 0x04 |
| `o300` | minimum gap between shots in ms (300–2000) | 0x05 |
| `l1` / `l0` | live stream on/off | 0x06 |
| `r12` | resend shot 12 | 0x08 |
| `q0` / `q1` | require stillness before the shock off/on | 0x09 |
| `x` | reset thresholds to defaults (barrel axis is kept) | – |
| `v` | **power off** (System OFF); wake only with the USER button; not verified on hardware | 0x0A |

Defaults (since 0.3.0, same as the app's "normal" profile): shock **2.0 g**, sound **120**, gap **300 ms**, stillness **off** (when turned on with `q1`: average of |gyro − zero| summed over 3 axes, 200–500 ms before the shock, below 20 °/s). Changes are saved to the board 2 s after the last change. **The app sends its own detection settings when it connects**, so they replace values set here.

The same commands work **in binary** over USB: a line `C:<base64 command>`.

## 10. What to test and report

| Test | Success | What to note |
|---|---|---|
| 10 clicks on the weapon, calm aiming between them | 10 / 10 detected, none extra | number of `Vystrel #` lines, discard notes and reasons |
| fast draw and click | shot detected | discard notes |
| handling (slide, setting down, tapping) | 0 false shots in the app | `raz` and `mikrofon` of false ones |
| fast clicking | second shot detected within 1 s | |
| USB frames | `decode_usb_log.py` reports CRC OK | script output |
| Bluetooth | connect, Info, STATUS, shot assembled from frames | `mtu=`, frame limit, delay from click to reception |
| disconnect | the board advertises again and can be reconnected | works / does not |
| delay | click to reception ≤ 2 s | measured value |
| battery | `s` shows a sensible value (only with a LiPo) | `baterie=…% (… mV)` |

When something behaves strangely, send the whole log (with `d` on).

---

## 11. Example decoder output (simulation, not hardware)

```
ramcu: 28, chybnych radku: 0
  SHOT_HEADER  1
  SHOT_CHUNK   26
  SHOT_END     1
preskocena poradi: 0

VYSTREL #1  proto=1 fw=0.3.0  n=520 t0=415  416.0 Hz  tMs=10699
  peak raz 10.01 g, peak zvuk 250, bias LSB (120.1, -79.8, 40.1), osa hlavne (-1.0, 0.0, 0.0)
  konec: vzorku 520/520, CRC z desky 0x54D8, spocitane 0x54D8  ->  OK
  vzorek t=0 (index 415): gyro (118, -76, 41), akcel (28691, 2, 4101)

vystrelu: 1, s dobrym CRC: 1
```

---

## 12. How the firmware works (for developers)

- **Sampling:** `loop()` runs without waiting and reads each new IMU sample, time-stamped with `micros()`. If something delays the loop and a sample is lost (gap > 1.5 periods), missing samples are **filled by repeating the last one** (up to 12) to keep the time axis even; after a longer pause the buffer is invalidated and refilled (about 1 s). The status line shows the count (`vypadlo=`).
- **Ring buffer:** 640 samples of 16 B (1.54 s).
- **Detection:** a sample whose acceleration differs from the previous one by at least the threshold is a candidate t = 0. The firmware checks: gyro zero valid, buffer filled (≥ 416 samples), gap since the previous shot's t = 0, stillness (only if enabled with `q1`). Then it records 104 more samples (0.25 s). Only then it decides by sound: the microphone peak from 50 ms before the shock to the end of the recording must reach the threshold, otherwise the shock is discarded as a tap (**the gap is not consumed** in that case).
- **Shot window:** 520 samples = 416 up to and including t = 0 (index 415) + 104 after. The header carries the measured sample rate, the gyro zero and the barrel axis valid at the shot.
- **Shot slots:** 6 (the oldest is overwritten). Shot ids count from 1 after each power-on.
- **Sending:** each channel (BLE, USB) has its own queue and sequence and builds frames **one at a time** as space allows. Text output goes to USB only between `F:` lines and is dropped if there is no room.
- **Commands:** the BLE write callback only queues a command; it runs in `loop()`.
- **Battery:** `BoardControl::sampleBatteryMilliVolts`, linear percentage 3300–4200 mV, 255 below 2.5 V or on error. It blocks for about 5 ms, once every 60 s, never during a recording.

---

## 13. Known limits and uncertainties

Everything below is an estimate or unverified.

**Core and Bluetooth**
- `Info` longer than 22 B is truncated at MTU 23; reading in parts (ATT Read Blob) is unverified in the core.
- **No pairing or encryption:** anyone in range can connect and write commands. Acceptable for dry fire at home, not for a future version.
- Shots not yet sent are dropped from the queue on disconnect. They stay in RAM and can be requested with 0x08 using `lastId` from STATUS. A restart loses them.

**Hardware and measurement**
- The conversion constants (0.0175 °/s and 0.000244 g per LSB) are nominal datasheet values.
- 416 Hz is nominal; the header carries the rate measured from loop timestamps.
- Filling lost samples and invalidating the buffer are **[ESTIMATE]**.
- Barrel calibration limits (axis swing ≤ 0.30 g, vector length 0.85–1.15 g, 1 s) are **[ESTIMATE]**.
- t = 0 is the **first sample above the shock threshold**, not the peak.
- Sound is judged up to 0.25 s after the shock: a tap followed within 0.25 s by a real click does not give a second capture. The app looks for a later bump inside the capture and treats that as the click.
- The 0.3.0 defaults come from recorded shots on one weapon and board (click 137+ on the microphone, draw at most 96); another weapon may differ. Without the stillness condition the board also records more handling, which the app is meant to discard.
- Dry-fire presses without a click (no striker release) cannot be detected reliably.
- Battery measurement is **[ESTIMATE]**.
- IMU error recovery is written but untested.

**Power**
- Low-power idle is **not implemented**: the board samples and advertises all the time.
- **System OFF current was not measured.** Do not assume the battery does not drain while the board is "off".

**USB**
- `F:` frames are **always** sent, even if nothing listens. If nothing is read for more than 3 s, the current line is dropped and a new one started (checked only in simulation).

**Scope**
- Cant (bit 2 in STATUS) is always 0, ERROR 5 is never sent, ADXL375 is not supported, 833 Hz was not tried.

---

## 14. Deviations from and readings of PROTOCOL.md

There are **no deviations from the byte format**. Where the protocol leaves freedom:

1. **Info** reports the **currently negotiated** MTU (23 at first), not a fixed 247.
2. The **sample rate** in the header (`rate10`) is the measured value, not a constant.
3. **LIVE**: each sample is the **average of 8** (416/8 = 52 Hz), 4 per packet, about 13 packets a second.
4. **STATUS is also sent unprompted**: after notifications are enabled (BLE), after start on USB, after a setting changes, after zeroing and calibration.
5. **0x03 / 0x05** out of range: the shock threshold is ignored and a STATUS with the valid values is sent; the gap is clamped to 300–2000 ms. There is no error code.
6. **Chunk size** follows `maxNotificationValueLength()`; USB always uses 244 B (20 samples).
7. **Frame sequence** is counted separately for BLE (from 0 each time notifications are enabled) and USB (from 0 at start).
8. **The gap between shots** is measured from t = 0 to t = 0. At 300 ms captures do not overlap (a recording ends 250 ms after t = 0).

---

## 15. Power-off: POWER_OFF and System OFF (0.2.0, **not verified on hardware**)

Control bytes `0A A5`, the USB line `C:<base64 0A A5>` or the text command `v` request power-off:

1. A parameter other than `0xA5` is ignored (on USB the firmware prints `POWER_OFF ignorovano…`).
2. A running recording is finished first; then the shot is sent on the requesting channel, at most 2 s from the command.
3. Pending settings are saved, advertising stops, the BLE client is disconnected (waits at most 400 ms), the microphone stops, the IMU is put to sleep and unpowered, the LED goes off and the firmware waits for the USER button to be released (at most 2 s).
4. GPIO SENSE low is set on the USER button (P0.00) and `PowerManager::systemOffNoRetention()` is called (following the core example `LowPowerSystemOffWakeButton`).

**Wake-up:** only a **short press of the USER button** (or a power cycle on battery). The board then starts as after a reset: settings and barrel axis are loaded, shots in RAM are lost.

**Not verified:** that the board really enters System OFF and wakes, that the client gets a clean disconnect, that the LED stays off, and the current drawn. The letter `v` was chosen because `x` already meant "reset thresholds". If the board does not wake even with USER, disconnect and reconnect power and report it.

---

## 16. STATUS `uptime_ms` and the board clock (0.2.0, **not verified on hardware**)

`uptime_ms` (`u32`, payload offset 29) is `millis()` when the STATUS frame is built. It is **the same clock as `tMs` in SHOT_HEADER** (both are the Arduino core's `millis()`; checked by reading the code and in the simulation). The app sends a few 0x07 commands, measures the response time and computes the offset between phone and board clocks, to time shots against the start beep.

Limits, not measured on hardware: `tMs` is when `loop()` processed the sample, which may lag the physical shock by one sample period (about 2.4 ms) plus IMU filtering and loop delays; over BLE a built STATUS may wait for a free queue slot. Both errors are in the range of milliseconds to tens of milliseconds.
