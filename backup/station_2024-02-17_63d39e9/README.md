# The station's old firmware, read out of the chip on 2026-12-29

Working firmware (dominic: it runs and controls channel 1). Keep this folder: it is the only copy of the image.

- Station: ATSAMD21G17L (DSU.DID 0x10012696), serial number words 0x0080A00C.. = BB84469A 51504E30 36202020 FF11362E.
- Its own version string: `JBC Solder Station(0.1.0+63d39e9 2024-02-17 16:35:00 debug/size Clang-16.0.6)`. Commit 63d39e9
  ("copy of an old project", 2024-02-16) is in this repository; the image was built a day later, so the source may have
  had uncommitted changes. The image counts, not a rebuild.
- Read twice over the J-Link Pro without halting the core; both reads were identical. Checksums: `sha256sum -c SHA256SUMS`.

| file | what |
|---|---|
| `flash_00000000.bin`, `flash.hex` | the whole main flash, 128 KB: the program |
| `rwwee_00400000.bin`, `rwwee.hex` | the RWWEE section, 4 KB: the stored settings |
| `userrow_00804000.bin` | NVM user row (fuses), for comparison |
| `calib_00806000.bin` | factory calibration of this very chip, for comparison; never write it |

## Put it back

**No tip plugged in** (the core is halted while it is written). Station on, probe connected, from this folder:

    JLinkExe -NoGui 1 -ExitOnError 1 -SelectEmuBySN 177003572 -device ATSAMD21G17L -if SWD -speed 1000 -CommandFile restore.jlink

(another probe: its own serial number). This writes the program and verifies it. Not tried yet. The settings (`rwwee.hex`)
and the user row are left out: without them the firmware should fall back to its defaults (not checked). A newer firmware
may have changed the user row's fuse bits: compare 0x00804000 with `userrow_00804000.bin`.
