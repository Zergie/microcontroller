# Saint Martin lantern

Autonomous warm candle/fire animation for **five RGB WS2812-compatible NeoPixels**
on a Raspberry Pi Pico (RP2040), with an iPhone-friendly USB web controller.
The animation starts immediately at power on; a phone is optional.

## LED placement and wiring

The zero-based chain order is fixed:

| LED index | Direction | Effect |
| --- | --- | --- |
| 0 (first LED) | Down | Steadier golden pool of light |
| 1 | North | Independently flickering flame |
| 2 | East | Independently flickering flame |
| 3 | South | Independently flickering flame |
| 4 | West | Independently flickering flame |

Connect **GP2 (Pico physical pin 4)** through a 3.3 V to 5 V logic level shifter
(for example, 74AHCT125) and a 330–470 ohm series resistor to the first LED's DIN.
Chain each DOUT to the next DIN. This project sends **GRB at 800 kHz**, for RGB
pixels only; RGBW pixels need different firmware.

Power the Pico by USB and the LEDs from a regulated 5 V supply. With a Pico,
VBUS (pin 40) can supply the five pixels from USB if the source and wiring allow
the load. Connect all grounds (for example Pico GND pin 38). Add a 500–1000 uF
capacitor rated at least 6.3 V across LED power near the first pixel, observing
polarity. Never feed LED power through the Pico's 3V3 output or a GPIO. Avoid
connecting competing 5 V supplies together; use one suitable USB power bank
for a portable lantern. Allow about 300 mA for five conventional pixels at
full white, plus the board and margin; actual pixels vary. Defaults use 35%
brightness and warm colors. Check that the power bank stays on at low load.
Secure and insulate connections inside the lantern.

Wiring references: [official Pico pinout](https://pip-assets.raspberrypi.com/categories/610-raspberry-pi-pico/documents/RP-008309-DS-1-Pico-R3-A4-Pinout.pdf?disposition=inline)
and [Adafruit NeoPixel best practices](https://learn.adafruit.com/adafruit-neopixel-uberguide/best-practices).

## Web control

Connect one board at a time by a USB **data** cable to the host. Open
[rp2040.local](http://rp2040.local/) or [192.168.7.1](http://192.168.7.1/).
USB networking uses the shared NCM runtime, `192.168.7.1/24`, DHCP from
`192.168.7.16`, and no gateway or DNS advertisement. RP2040 has no built-in Wi-Fi.
Phone use needs a compatible USB host adapter and power arrangement.

The controller fits the visible viewport without page scrolling in portrait
and landscape, including Safari's changing browser chrome and safe areas.

Adjust brightness and fire intensity independently, or turn the light off.
The interface fits the visible viewport without scrollbars in portrait and
landscape, using the dynamic viewport height and safe-area insets on iPhone.
**Save to lantern** stores all three settings in the MCU flash, loaded on boot.
Unsaved adjustments are live only. Saves have a five-second minimum interval;
unchanged data avoids rewriting flash. Invalid or erased settings use safe
defaults (on, brightness 35%, intensity 65%). Firmware reserves the last 4 KiB
of flash with a linker assertion. Interrupted saves can lose the settings;
the next boot then uses defaults. UF2 updates normally preserve this sector;
full-chip erase does not.

## Build and flash

Use PowerShell 7 and Docker Desktop with Linux containers. From this directory:

```powershell
./Build-Project.ps1
./Flash-Project.ps1 -EnterBootsel
```

The shared scripts use the pinned repository toolchain and produce
`build/pico/lantern_webserver.uf2`. Flash supports `-BaseUri` (default
`http://192.168.7.1`), `-Drive`, and `-WaitSeconds`.
For first installation or recovery, hold BOOTSEL while connecting USB, release
it after RPI-RP2 appears, then run `./Flash-Project.ps1` or copy the UF2 manually.

`POST /api/system/bootsel` uses the shared implementation: empty body, HTTP 202,
ROM USB BOOTSEL mode and a delayed reboot. GET does not reboot. The application
rejects further changes and sends a black frame before the delayed reboot.

## Application API

All commands are empty-body POSTs; successful responses return the current state.

| Method | Route | Meaning |
| --- | --- | --- |
| GET | `/api/lantern.json` | Brightness, intensity, enabled, saved |
| POST | `/api/lantern/brightness/0` … `/100` | Brightness percent |
| POST | `/api/lantern/intensity/0` … `/100` | Flicker strength percent |
| POST | `/api/lantern/enabled/0` or `/1` | Light off/on |
| POST | `/api/lantern/save` | Persist current settings |

Malformed commands return 400; a save cooldown or pending reboot returns 409.
Storage failures return 500. GET never executes application commands.

## Development and verification

`./Start-DevServer.ps1` serves the frontend using the shared API proxy.
`./Test-Native.ps1` runs animation/storage/route tests and shared network tests
in the pinned container. Run `npm test` for frontend command concurrency and
save/error handling tests (Node.js 22 or later; no dependencies to install).
The animation runs at 40 fps with nonblocking PIO output.
For browser layout checks, start the development server, open its URL with
`playwright-cli -s=lantern open http://127.0.0.1:5174/ --browser=webkit`, then run
`playwright-cli -s=lantern run-code --filename=tests/check-layout.js` from this
directory. The check mocks the MCU API and verifies ten viewport sizes without
overflow or clipped controls, plus keyboard slider input. It does not replace
real iPhone/Safari or physical multi-touch testing.
Verify actual LED colors/order, power-cycle persistence, bootloader flashing,
and USB networking on hardware. Check portrait/landscape, keyboard operation
and two simultaneous sliders on a real iPhone/Safari before parade use.

Automated verification: pinned-toolchain UF2 build, ASan/UBSan native firmware
and shared network regressions, and three frontend behavior tests passed.
WebKit layout checks passed at ten viewports from 320x480 to 1280x800,
including 568x320 and 844x390 landscape, with every control visible and no
page overflow. Keyboard slider input also passed. Reproduce the layout check
with the dev server running: `playwright-cli -s=lantern open http://127.0.0.1:5174/ --browser=webkit`,
then `playwright-cli -s=lantern run-code --filename=tests/check-layout.js`.
These checks mock the device API. Physical LEDs, USB/BOOTSEL transitions,
power-cycle persistence and real iPhone/Safari multi-touch remain unverified.
