# Install the NDH Zenit firmware

You need a **Seeed XIAO nRF54L15 Sense** board, a USB-C **data** cable and a computer (macOS, Windows or Linux).

Three ways, pick one:

- [with an AI assistant](#with-an-ai-assistant) that can run commands on your computer,
- [in the Arduino IDE](#arduino-ide),
- [on the command line](#command-line).

Česky: v Arduino IDE postupujte podle kapitol 3 a 4 v [FIRMWARE.md](FIRMWARE.md), nebo řekněte AI asistentovi „Nainstaluj mi firmware NDH Zenit podle AGENTS.md“.

## With an AI assistant

This works with assistants that can run terminal commands on your own computer, such as Claude Code, Codex CLI, Gemini CLI or Cursor. A chat window in a browser cannot reach your board; it can only explain the steps to you.

Plug in the board, then paste this to the assistant:

```text
Install the NDH Zenit firmware on my Seeed XIAO nRF54L15 Sense board, which is plugged in over USB.
Clone https://github.com/RuslanMykulyn/ndh-zenit-firmware and follow AGENTS.md in it.
Ask me before installing software and before uploading to the board.
```

The assistant follows [AGENTS.md](../AGENTS.md).

## Arduino IDE

1. Install [Arduino IDE 2](https://www.arduino.cc/en/software).
2. **Settings (Preferences) → Additional boards manager URLs**, add:

   ```
   https://raw.githubusercontent.com/lolren/nrf54-arduino-core/main/package_nrf54l15clean_index.json
   ```

3. **Tools → Board → Boards Manager**, search `nRF54L15`, install **nRF54L15 Boards** version **1.0.24** (the version this firmware was built with).
4. **Tools → Board → nRF54L15 Boards → XIAO nRF54L15 / Sense**.
5. **Tools → VPR Support → Disabled (Reclaim RAM for Non-VPR Sketches)**. Required: the firmware does not compile otherwise.
6. Leave the other Tools items at their defaults. Choose the board's port under **Tools → Port**.
7. Open `firmware/NDH_Zenit/NDH_Zenit.ino` and press **Upload**.
8. Check the result as described [below](#check-that-it-works).

## Command line

With [arduino-cli](https://arduino.github.io/arduino-cli/latest/installation/), from the root of this repository:

```bash
arduino-cli core update-index --additional-urls https://raw.githubusercontent.com/lolren/nrf54-arduino-core/main/package_nrf54l15clean_index.json
```

```bash
arduino-cli core install nrf54l15clean:nrf54l15clean@1.0.24 --additional-urls https://raw.githubusercontent.com/lolren/nrf54-arduino-core/main/package_nrf54l15clean_index.json
```

```bash
arduino-cli compile --fqbn nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off firmware/NDH_Zenit
```

Find the board's port:

```bash
arduino-cli board list
```

Upload, replacing `PORT` (for example `/dev/cu.usbmodem1101`, `COM5` or `/dev/ttyACM0`):

```bash
arduino-cli upload --fqbn nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off -p PORT firmware/NDH_Zenit
```

## Check that it works

Open the serial port at 115200 baud (Arduino IDE: **Tools → Serial Monitor**) and send `s`. The answer contains:

```
status: fw=0.3.0 ...
```

The board also advertises over Bluetooth as `NDH-Zenit`. A lit LED is normal until the barrel axis is calibrated (the app guides you through it).

## Problems

| Symptom | What to do |
|---|---|
| `SWD No ACK` or the upload cannot connect | Plug the board into a **different USB port**, then try another cable. This solved it before; it was not the firmware. |
| `#error ... VPR Support = Disabled` | Set VPR Support to Disabled (command line: keep `:clean_vpr=off`). |
| The board does not appear as a port | Use a data cable, not a charge-only one. |
| Upload fails on Linux with a permission error | Your user needs access to the serial and USB debug device (commonly the `dialout` group and a udev rule). |
| The board does not respond at all | It may be powered off by the app: press the **USER** button briefly. |

Linux and Windows installation has not been tried by the authors. The board layout and 3D parts are not published yet.
