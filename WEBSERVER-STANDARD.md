# Webserver project standard

This is the required contract for every webserver firmware project in this
repository, including GPIO, Name Tag, robot arm, and STM32 webservers.
New projects must comply; changes to existing projects must preserve this
contract or bring the affected interface into compliance.

## Website and controls

Develop web interfaces primarily for iPhone, with Safari on iOS as the primary
browser target. Prioritize comfortable touch operation, readable content and
usable controls on the small screen. Support portrait and landscape layouts,
safe areas and the changing viewport height caused by browser chrome.

Websites must also respond to other screen sizes and remain fully usable on
other phones, tablets and desktop computers. Preserve mouse and keyboard
operation; essential actions must not depend on hover.

The UI must support multi-touch. Independently adjustable controls must work
simultaneously with separate fingers, for example multiple sliders or a
position pad alongside height and gripper controls. Track pointer ownership
per control so one finger cannot steal or cancel another control's gesture.
Prevent browser scrolling or zoom gestures from interrupting active control
surfaces while preserving normal page scrolling and zoom elsewhere. Command
handling must retain concurrent inputs without starving individual controls.

Verify responsive layouts and simultaneous control input, prioritizing a real
iPhone with Safari. Supplement this with checks on other viewport sizes and
mouse and keyboard operation. State explicitly when real-device or multi-touch
checks are unavailable; simulated input alone does not establish device support.

## Network identity

Every project must use the same settings:

| Setting | Required value |
| --- | --- |
| Device IPv4 address | `192.168.7.1` |
| Subnet mask | `255.255.255.0` (`/24`) |
| mDNS hostname | `<mcu-or-board>`: the prefix before `_` in the project directory name |
| mDNS HTTP address | `http://<mcu-or-board>.local/` |
| Direct HTTP address | `http://192.168.7.1/` |
| DHCP host pool | Starting at `192.168.7.16`, within the same subnet |
| DHCP gateway and DNS advertisements | None |

Use the lowercase MCU or board prefix as the hostname, for example `rp2040.local`
for `rp2040_usb-webserver` and `stm32g431.local` for
`stm32g431_usb-webserver`. Resolve `.local` through mDNS; a conventional DNS
server is not required. Keep the short project description out of the hostname.
Connect only one board using this shared subnet at a time.

## Build and flash commands

Every project must expose these exact commands from its project directory
in PowerShell 7:

```powershell
./Build-Project.ps1
./Flash-Project.ps1 -EnterBootsel
```

The build command must produce the project's flashable artifact using its
pinned toolchain. The flash command must locate that artifact, request the
bootloader through the running webserver, wait for re-enumeration, and flash
the selected board. Keep platform-specific details inside the scripts;
the normal user commands must stay identical across projects.

Support `-BaseUri` with default `http://192.168.7.1` for the flash command.
Optional board selection and recovery flags may extend the interface without
changing these standard invocations. Fail clearly when the artifact, device,
or required tool is unavailable. Document manual bootloader entry for first
installation or recovery when the webserver is not running.

## Mandatory bootloader API

Every webserver must implement:

```http
POST /api/system/bootsel
```

- Accept an empty request body. GET must not trigger a reboot.
- Return HTTP `202 Accepted` with JSON describing the actual bootloader mode
  and scheduled reboot delay, then enter the bootloader after allowing the
  response to be delivered.
- On RP2040, enter the ROM USB BOOTSEL mode used for UF2 flashing.
- On other platforms, enter the equivalent supported flashing mode, such as
  STM32 USB DFU, through the same public endpoint. Report the real mode in
  the response; existing platform-specific endpoints may remain as aliases.
- `Flash-Project.ps1 -EnterBootsel` must use this endpoint on every platform.
- Prepare application hardware for reboot, including disabling actuator
  outputs where necessary. Document any loss of holding force.

RP2040 projects must reuse the implementation in `shared/rp2040-usb-web`
rather than replacing the common system route in application handlers.

## Verification and existing gaps

When changing these interfaces, verify the network identity, both standard
script invocations, and the bootloader endpoint's method, response, and
bootloader transition. Clearly separate automated checks from hardware checks.

