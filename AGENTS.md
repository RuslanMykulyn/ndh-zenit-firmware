# Instructions for AI assistants

This repository is the firmware for NDH Zenit, a dry-fire training sensor on the **Seeed XIAO nRF54L15 Sense**. Arduino sketch: `firmware/NDH_Zenit/`.

## Installing the firmware for a user

Run from the repository root. Do the steps in order and stop at the first failure.

Fixed values:

- Board manager URL: `https://raw.githubusercontent.com/lolren/nrf54-arduino-core/main/package_nrf54l15clean_index.json`
- Core: `nrf54l15clean:nrf54l15clean@1.0.24`
- FQBN: `nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off` (the `:clean_vpr=off` part is required)

### 1. Find arduino-cli

```bash
arduino-cli version
```

If it is not found, Arduino IDE 2 ships a copy:

- macOS: `/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli`
- Windows: `%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe` (or under `C:\Program Files\Arduino IDE`)

If neither exists, ask the user before installing it, and use the official instructions at <https://arduino.github.io/arduino-cli/latest/installation/>.

### 2. Install the core (ask the user first; it downloads a toolchain)

```bash
arduino-cli core list
```

If `nrf54l15clean:nrf54l15clean` 1.0.24 is listed, skip this step. Otherwise:

```bash
arduino-cli core update-index --additional-urls https://raw.githubusercontent.com/lolren/nrf54-arduino-core/main/package_nrf54l15clean_index.json
arduino-cli core install nrf54l15clean:nrf54l15clean@1.0.24 --additional-urls https://raw.githubusercontent.com/lolren/nrf54-arduino-core/main/package_nrf54l15clean_index.json
```

### 3. Compile

```bash
arduino-cli compile --fqbn nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off firmware/NDH_Zenit
```

Expected: exit code 0 and a line `Sketch uses ... bytes`. Do not edit the sketch to make it compile; report the error instead.

### 4. Find the port

```bash
arduino-cli board list
```

The board is a USB serial port with USB vendor id `0x2886`, product id `0x0066`; it may be listed as `Unknown`. Bluetooth ports are not it. If you cannot tell, ask the user to unplug the board, list again, and compare. If it never appears, ask them to try a data cable and another USB port.

### 5. Upload (ask the user first)

Tell the user the port and that this replaces the program on the board. Then:

```bash
arduino-cli upload --fqbn nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off -p PORT firmware/NDH_Zenit
```

If it fails with `SWD No ACK`, ask the user to move the cable to a different USB port and retry. Do not switch the upload method, run a recovery or mass erase, or flash a bootloader unless the user asks for it after you explain what it erases.

### 6. Verify

```bash
arduino-cli monitor -p PORT --config baudrate=115200
```

This command does not exit by itself. Run it with a time limit or in the background, send `s` followed by a newline, and read for a few seconds. Success: a line containing `status: fw=0.3.0`. Lines starting with `F:` are binary protocol frames; ignore them.

If you cannot read the port, say so and ask the user to check in the Arduino IDE Serial Monitor. Do not report success without having seen the version.

### 7. Tell the user what is left

- The LED stays on until the barrel axis is calibrated: connect in the web app and follow the calibration wizard (or hold the muzzle pointing at the ground, still, and send `k`).
- Safety: dry fire only. Magazine out, chamber checked, pointed in a safe direction.
- Firmware 0.3.0 has been compiled and simulated, not yet tried on a real board.

## Changing the firmware

Run both tests; both must end with no errors:

```bash
g++ -std=c++11 -Wall -Wextra -o /tmp/crc_check firmware/tests/crc_check.cpp && /tmp/crc_check
g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
```

The wire format is defined in [docs/PROTOCOL.en.md](docs/PROTOCOL.en.md). Background and limits are in [docs/FIRMWARE.en.md](docs/FIRMWARE.en.md).
