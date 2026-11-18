# Local patches for X25S_CANFD

Upstream base: ACAN2517FD 2.1.16 by Pierre Molinaro, MIT license retained.
The upstream archive/source provenance is recorded in `../../docs/SOURCES.md`.
This directory is now a locally modified copy, not a pristine upstream release.

Applied 2026-11-16 for the three P1 review findings:

1. `ACAN2517FD_ACANFDBuffer.h` and `ACAN2517FD_BufferLock.h`: protect queue contents, indices, counts and observations with one ESP32 cross-core critical section. The host test selects a standard mutex via `ACAN2517FD_HOST_TEST`. Lifecycle operations still require the producer to be stopped. Other Arduino architectures retain upstream external interrupt guards; these patches are validated for this ESP32-S3 project.
2. `ACAN2517FD::receive`: serialize removal and RX-interrupt re-enabling with the producer's append/full/disable path using the existing SPI transaction mutex, preventing a full-buffer lost-wakeup race.
3. `mReceiveTimestamps` is opt-in, enabled by `makeCanSettings` for the normal, diagnostic and internal-loopback environments. Configure a 1 MHz TBC and RXTSEN, include four timestamp bytes per RX object in RAM accounting, read the correct object length, and decode payload after the timestamp. `ACAN2517FD_RxTiming.h` contains the actual hardware-object parser used by the driver and tests. Bench receiver/meter configurations keep legacy timestamp-disabled objects.
4. `CANFDMessage::rxMillis` / `rxTimestampValid` are host-side receive metadata only. Timestamp at SOF is mapped conservatively using the host time captured before reading current TBC, with age rounded upward. Metadata survives the software queue and is never transmitted. Short delays across TBC/millis wrap are supported; a stopped host beyond the entire 32-bit 1 MHz TBC cycle is not a recoverable control session.

Hardware definitions: Microchip DS20006027B registers 3-11/3-12, RX FIFO RXTSEN, Table 3-6. Official reference:
https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf

Before updating this vendored dependency, port these changes and run `sh tests/run.sh` from the project root, including ASan/UBSan and TSan queue tests; compile all six PlatformIO environments. The main-loop test replaces hardware I/O but executes `src/main.cpp` directly. None of these tests flashes a device or verifies physical CAN timing.
