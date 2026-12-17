# NDH Zenit firmware

Open-source firmware for **NDH Zenit**, a small dry-fire training sensor for firearms. It runs on a **Seeed XIAO nRF54L15 Sense** board (Arduino, core `lolren/nrf54-arduino-core`).

The firmware samples the motion sensor at 416 Hz, detects the trigger click (shock + sound + stillness before it) and sends the raw 520-sample window and its metadata over Bluetooth and USB, as described in [docs/PROTOCOL.md](docs/PROTOCOL.md). It does **no scoring and gives no advice**: all analysis happens in the web app.

Licence: **GPL-3.0** (see [LICENSE](LICENSE)). You may build, change and share it; changed versions must stay open under the same licence.

> The board design and the 3D-printable parts are **not published yet**. This repository is the firmware only.

## Status

- **0.1.0** was tried on a real board: click detection (16 of 16 clicks), USB frames with CRC, and Bluetooth in Chrome.
- **0.2.0** (power-off command, uptime in STATUS, rename to NDH Zenit) is compiled and simulated on a computer only. It has not run on a board.
- Known and open: with Bluetooth and USB active together about 14 % of IMU samples are dropped, and the accelerometer reads 0.94 g at rest.
- Dry-fire presses without a click (no striker release) cannot be detected reliably.

## Build and upload

1. Arduino IDE with the core **nRF54L15 Boards** (`lolren/nrf54-arduino-core`).
2. Board: **XIAO nRF54L15 / Sense**, set **VPR Support = Disabled** (the firmware keeps 6 shots in RAM and does not fit otherwise).
3. Open `firmware/NDH_Zenit/NDH_Zenit.ino` and upload.

If the upload fails with `SWD No ACK`, plug the board into a different USB port before suspecting the firmware.

## Tests (on a computer, no board needed)

```bash
g++ -std=c++11 -Wall -Wextra -o /tmp/crc_check firmware/tests/crc_check.cpp && /tmp/crc_check
g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
```

A compile check without the Arduino IDE is in `firmware/tools/build_check_novpr.sh` (see [docs/FIRMWARE.md](docs/FIRMWARE.md)).

## Documentation

The documents are written in Czech for now:

- [docs/FIRMWARE.md](docs/FIRMWARE.md): what is implemented, what is verified, how it works.
- [docs/PROTOCOL.md](docs/PROTOCOL.md): the Bluetooth and USB frame format.

`reference/` holds the original prototype sketches and the build-check script that the docs refer to.

By New Day Horizon.
