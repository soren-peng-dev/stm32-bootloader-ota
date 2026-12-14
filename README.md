# STM32F411 Bootloader with USB OTA

A hand-written bootloader for STM32F411CEU6 that updates the application firmware over **USB CDC** (virtual COM port), with CRC32 frame validation, power-loss protection and automatic rollback.

No external USB-to-UART chip is needed — the MCU's native USB peripheral is used, so a single USB cable both powers the board and carries the firmware.

---

## Features

- **USB CDC transport** — appears as a COM port on the host, no CH340/CP2102 required
- **Custom frame protocol** — `55 AA` header, command, little-endian length, payload up to 256 B, CRC32
- **Stop-and-wait transfer** — next frame is sent only after `OK`, each frame prefixed by an input-buffer flush
- **Power-loss safe** — a 4-byte completion flag is written *only* after the whole image is received, so a half-written image is never executed
- **Automatic rollback** — the previous application is copied to a backup region before the app area is erased; on boot, an invalid flag triggers a copy-back from the backup
- **Idempotent recovery** — if power fails during the copy-back, the next boot simply redoes it from a clean state
- **Diagnostics over the same link** — `STATUS` returns 7 raw words (flags, sizes, rollback step, failing byte index, `FLASH->SR`), which made a silent failure fully traceable

---

## Flash layout

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)"
            srcset="https://raw.githubusercontent.com/soren-peng-dev/stm32-bootloader-ota/main/docs/flash-layout-dark.svg">
    <img width="880" alt="Flash memory layout: bootloader 64 KB (sectors 0-3), application 192 KB (sectors 4-5) ending with a 256-byte flag page at 0x0803FF00, backup 128 KB (sector 6) starting with a 0x5A5A5A5A header"
         src="https://raw.githubusercontent.com/soren-peng-dev/stm32-bootloader-ota/main/docs/flash-layout-light.svg">
  </picture>
</p>

| Region            | Address range            | Size   | Sectors |
|-------------------|--------------------------|--------|---------|
| Bootloader        | `0x08000000`–`0x0800FFFF` | 64 KB  | 0–3     |
| Application       | `0x08010000`–`0x0803FFFF` | 192 KB | 4–5     |
| ↳ flag page       | `0x0803FF00` / `+4`       | 8 B    | —       |
| Backup            | `0x08040000`–`0x0805FFFF` | 128 KB | 6       |
| ↳ backup header   | `0x08040000` / `+4`       | 8 B    | —       |

The flag page sits inside the app area on purpose: erasing the app region (sectors 4-5) invalidates the flag for free, with no extra erase step.

---

## Frame format

| Field   | Size    | Notes                                  |
|---------|---------|----------------------------------------|
| Header  | 2 B     | `0x55 0xAA`                            |
| Command | 1 B     | see table below                        |
| Length  | 2 B     | payload length, little-endian, ≤ 256   |
| Payload | ≤ 256 B | raw firmware bytes for `DATA`          |
| CRC32   | 4 B     | CRC-32 over header + command + length + payload |

The receiver parses byte by byte in three states (`find 0x55` → `expect 0xAA` → `collect N bytes`). **CRC is verified before the command is interpreted** — the order matters, otherwise a corrupted frame could trigger an erase.

### Commands

| Code | Name     | Action                                                        |
|------|----------|---------------------------------------------------------------|
| 0x00 | `PING`   | no side effects, replies `OK` — used as a probe                |
| 0x01 | `START`  | back up the current app to sector 6, then erase sectors 4-5    |
| 0x02 | `DATA`   | write one payload to `0x08010000 + offset`                     |
| 0x03 | `END`    | write `0xA5A5A5A5` + image size, then jump to the application  |
| 0x04 | `STATUS` | return 7 words as ASCII hex (diagnostics only)                 |

---

## Boot decision flow

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)"
            srcset="https://raw.githubusercontent.com/soren-peng-dev/stm32-bootloader-ota/main/docs/boot-flow-dark.svg">
    <img width="880" alt="Boot decision flow: after 3 fast blinks the flag at 0x0803FF00 is checked; if valid the bootloader waits for a host, verifies the jump targets and jumps; if not it checks the backup flag at 0x08040000 and either copies the image back or stays in the bootloader"
         src="https://raw.githubusercontent.com/soren-peng-dev/stm32-bootloader-ota/main/docs/boot-flow-light.svg">
  </picture>
</p>

Three conditions must all pass before jumping:

1. stack pointer within `0x20000000 – 0x20020000`
2. reset vector within `0x08010000 – 0x08040000`
3. completion flag equals `0xA5A5A5A5`

The first two alone are not enough: the first 256-byte frame already contains a legal vector table, so a transfer interrupted after frame 1 would pass them.

---

## Measured performance

| Metric                          | Value                                  |
|---------------------------------|----------------------------------------|
| Test image                      | 3904 B, 16 frames of 244 B             |
| Total transfer time             | **1.51 s** (~2.5 KB/s)                 |
| Retries / dropped frames        | **0**                                  |
| Rollback (erase + copy 3904 B)  | **3–4 s** of dark time                 |
| Raw byte throughput             | ~2.6 KB/s (byte-wise `FLASH_Program`)  |

LED codes: **3 fast blinks** = bootloader alive, **5 short blinks** = recovered from backup, **3 short blinks + long pause** = application running.

---

## Known limitations

- **No recovery if both app and backup are lost** — the board then stays in the bootloader with the LED solid and waits for a new upload over USB. The bootloader itself lives in sectors 0-3 and is never erased, so this path is always available.
- **Byte-wise programming** caps throughput at ~2.6 KB/s; switching to `FLASH_TYPEPROGRAM_WORD` on 4-byte-aligned buffers would roughly quadruple it.
- **Rollback goes back exactly one version** — the backup holds the image that was running before the last update, not a full version history.
- `START` erases the backup region unconditionally to prevent downgrading to a stale image. The host tool therefore refuses to send `START` when the app flag is already invalid — that would destroy the only remaining copy.

---

## Repository layout

```
bootloader/    bootloader project (Keil MDK, armclang/AC6)
application/   application project, linked at 0x08010000
tools/host/    web-based host (Web Serial API: upgrade, status readout, power-loss simulation)
tools/         Python host, fake device for offline protocol tests
```

Build outputs (`*.axf`, `*.hex`, `*.bin`, `*.map`) are intentionally not tracked.

---

## Build and flash

1. Open `bootloader/MDK-ARM/bootloader.uvprojx` in Keil MDK (armclang v6), build, flash at `0x08000000`.
2. Open `application/MDK-ARM/application.uvprojx`, build — the linker places the image at `0x08010000`. Do **not** flash it directly; it is meant to be uploaded through the bootloader.
3. Generate `application.bin` (from `fromelf --bin`) for the upload step.

Both projects were generated with STM32CubeMX for the F411CEU6 and use the HAL library.

## Host tools

- `tools/host/index.html` — open in Chrome or Edge (Web Serial requires a Chromium browser). Buttons: **upgrade**, **read status**, **simulate power loss**.
- `tools/fw_update.py` — command-line uploader (`pip install pyserial`).
- `tools/fake_boot.py` — simulated bootloader with `--drop N` to test retransmission without hardware.
