# NDH Zenit firmware

Open-source firmware for **NDH Zenit**, a small dry-fire training sensor for firearms. It runs on a **Seeed XIAO nRF54L15 Sense** board (Arduino, core `lolren/nrf54-arduino-core`).

The firmware samples the motion sensor at 416 Hz, detects the trigger click (shock + sound) and sends the raw 520-sample window and its metadata over Bluetooth and USB, as described in [docs/PROTOCOL.md](docs/PROTOCOL.md). It does **no scoring and gives no advice**: all analysis happens in the web app.

Licence: **GPL-3.0** (see [LICENSE](LICENSE)). You may build, change and share it; changed versions must stay open under the same licence.

> The board design and the 3D-printable parts are **not published yet**. This repository is the firmware only.

## Status

- **0.1.0** was tried on a real board: click detection (16 of 16 clicks), USB frames with CRC, and Bluetooth in Chrome.
- **0.2.0** added the power-off command, uptime in STATUS and the rename to NDH Zenit.
- **0.3.0** (current) tunes detection for a fast draw: no stillness condition, sound threshold 120, 300 ms between shots.
- 0.2.0 and 0.3.0 are compiled and simulated on a computer only. They have not run on a board.
- Known and open: with Bluetooth and USB active together about 14 % of IMU samples are dropped, and the accelerometer reads 0.94 g at rest.
- Dry-fire presses without a click (no striker release) cannot be detected reliably.

## Install

See [docs/INSTALL.md](docs/INSTALL.md). With an AI assistant that can run commands (Claude Code, Codex CLI, Gemini CLI, Cursor), plug in the board and paste:

```text
Install the NDH Zenit firmware on my Seeed XIAO nRF54L15 Sense board, which is plugged in over USB.
Clone https://github.com/RuslanMykulyn/ndh-zenit-firmware and follow AGENTS.md in it.
Ask me before installing software and before uploading to the board.
```

By hand: Arduino IDE with the core **nRF54L15 Boards** (`lolren/nrf54-arduino-core`) 1.0.24, board **XIAO nRF54L15 / Sense**, **VPR Support = Disabled**, open `firmware/NDH_Zenit/NDH_Zenit.ino`, Upload. If the upload fails with `SWD No ACK`, try a different USB port.

## Tests (on a computer, no board needed)

```bash
g++ -std=c++11 -Wall -Wextra -o /tmp/crc_check firmware/tests/crc_check.cpp && /tmp/crc_check
g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
```

A compile check without the Arduino IDE is in `firmware/tools/build_check_novpr.sh` (see [docs/FIRMWARE.en.md](docs/FIRMWARE.en.md)).

## Documentation

| | English | Čeština |
|---|---|---|
| Installation | [INSTALL.md](docs/INSTALL.md) | [FIRMWARE.md](docs/FIRMWARE.md), kap. 3–4 |
| What is implemented and verified, how it works | [FIRMWARE.en.md](docs/FIRMWARE.en.md) | [FIRMWARE.md](docs/FIRMWARE.md) |
| Bluetooth and USB frame format | [PROTOCOL.en.md](docs/PROTOCOL.en.md) | [PROTOCOL.md](docs/PROTOCOL.md) |

`reference/` holds the original prototype sketches and the build-check script that the docs refer to.

By New Day Horizon.
