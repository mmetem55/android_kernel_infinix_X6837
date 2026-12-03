# Hardware

## SoC

MediaTek Helio G99, `MT6789` / `MT8781V-CA`. arm64, 4 KiB pages, kernel release
`6.12.92-android16-6-<stamp>-4k`. The device shipped with a vendor kernel that stopped at
Linux 5.10 (the `android12-5.10` line, on Android 15); this tree is 6.12.

## What works

Boots to `boot_completed` in ~21 s. Sound (speaker, earpiece, headset, Bluetooth, microphone), voice
calls, SMS, mobile data, IMS/VoLTE registration, LTE carrier aggregation, SIM on/off, Wi-Fi
(regulatory country follows the SIM), Bluetooth, FM radio, NFC, camera, video, face unlock, USB,
charging, suspend/resume with deep sleep, 120 Hz display.

**NFC.** SLM controller, driven by the `pn553` module and the `hardware/slm/nfc` AIDL HAL.

**Camera.** Rear S5KHM6SX including 4K recording, front GC32E1, macro GC02M1, flash OCP81375.

**Video.** Hardware Codec2 decode and encode through the stateful V4L2 driver (`mtk_vcodec`), 4K encode.

**Face unlock.** Userspace HAL (2D RGB, class WEAK) with the `tran_faceguard` module: sensor audit,
liveness attestation, kernel lockout and sealed template storage.

**Fingerprint.** The `tran_fp` driver detects the sensor at probe. No sensor is fitted on the reference
unit; its absence is handled without errors.

**Diagnostics.** `expdb_pstore_ack` drops the stale crash copy kept by the MediaTek LK, so pstore
reports the current boot.

**Thermal.** MediaTek thermal framework drivers; vendor policy is applied by `thermal_core`.

## Not present on this hardware

| | |
|---|---|
| **5G** | The modem is LTE only (LWCG). |
| **eSE** | No secure element; the NFC HAL reports none. |
| **ViLTE** | Follows the carrier configuration of the SIM. |

## Things that cost real work

Notes for anyone on similar hardware; each is a trap that is invisible until it bites.

**The device tree had to be rebuilt.** The stock DTB was extracted from the device's own
`vendor_boot` and rebuilt to source, down to zero `dtc` warnings. 18 `mt6789-*.dtsi` files.

**Early reads from carve-out memory kill the boot silently.** Before the MMU is up, a read from
a reserved region is `Device-nGnRnE`: writes post and vanish, reads must return data, so they
raise an external abort and the device stops with no message at all. Writes are safe, reads are
not — which inverts the usual debugging instinct.

**`boot.img` needs a gzipped kernel.** A raw `Image` is refused by the bootloader without a
word: no console, no pstore, no slot change.

**Both slots share one `super` region.** All six logical partitions of both slots start at the
same offsets. There is no "install to the spare slot and try it" on this device, and after a ROM
install the other slot does not boot at all.

**`clk_summary` in debugfs resets the device.** Walking the clock tree reads CG registers of
powered-down domains, which trips the bus access controller. Read the clock list from the device
tree or the driver instead.

**SCMI needs a compatible the stock DTB lacks.** The upstream `arm_scmi` driver wants
`arm,scmi-shmem` on the shared-memory nodes; the stock tree has no such string. Added in
`mt6789.dtsi`. The vendor `tinysys` protocol needed one further change on the module side.
