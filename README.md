# My Microcontroller Projects

Repository language: **English**. See [AGENTS.md](AGENTS.md) for contributor
instructions and [the webserver standard](WEBSERVER-STANDARD.md) for required
network addresses, build/flash commands, and the bootloader API.

Welcome to my collection of microcontroller projects! Here, you'll discover a range of creations using Arduino, STM32, MicroPython, and native C for RP2040. Whether you're just starting out or have been at it for a while, there's something exciting waiting for you.

## What You'll Find

- Projects using Arduino
- Projects using STM32
- Projects using MicroPython
- Projects using native C for RP2040

Enjoy exploring and happy tinkering!

## USB-connected RP2040 projects

- [Saint Martin lantern webserver](rp2040_lantern-webserver): five NeoPixels with autonomous candle/fire animation and persistent web controls.
- [Scout robot arm webserver](rp2040_robot-arm-webserver): four SG90 servo channels with USB web control.
- [GPIO USB webserver](rp2040_usb-webserver): pin modes, PWM and electrical settings.
- [Name Tag webserver](rp2040_name-tag-webserver): native LED animations and web control.
- [Shared USB web runtime](shared/rp2040-usb-web): networking, HTTP and tools.
- [RP2040 toolchain](toolchains/rp2040): pinned SDK and iOS NCM compatibility patch.

Each native application builds its own UF2 and serves its own frontend/API.

## STM32 USB webserver

- [STM32G431CBU6 USB-NCM GPIO webserver](stm32g431_usb-webserver): separate
  Cortex-M4 project with DHCP, GPIO/PWM UI and flash/RAM reporting.
