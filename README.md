<div align="center">

# Linux 6.12 · Infinix X6837

### An unofficial forward-port to 6.12, done by hand — an independent research project

[![Kernel](https://img.shields.io/badge/Linux-6.12.92-A42E2B?style=flat-square&logo=linux&logoColor=white)](#-build)
[![ACK](https://img.shields.io/badge/base-android16--6.12--2026--09-3DDC84?style=flat-square&logo=android&logoColor=white)](https://source.android.com/docs/core/architecture/kernel/android-common)
[![SoC](https://img.shields.io/badge/Helio%20G99-MT6789%20%2F%20MT8781-0071C5?style=flat-square)](#-hardware)
[![Modules](https://img.shields.io/badge/modules-371-success?style=flat-square)](docs/MODULES.md)
[![License](https://img.shields.io/badge/license-GPL--2.0-blue?style=flat-square)](COPYING)

**arm64 · 4 KiB pages · `6.12.92-android16-6-<stamp>-4k`**

</div>

---

> ### Independent port
> An unofficial bring-up, built without vendor support or collaboration. It is the kernel of the
> daily-driver LineageOS 24.0 build for this device. See [Status](#-status).

## 🎯 What this tree is for

The device shipped with a vendor kernel that stopped at Linux 5.10 (the `android12-5.10` line, on Android 15).
This tree carries it forward to a current, actively developed kernel line.

The kernel binary is **Google's**. This repository is the device half: the tree that describes the
hardware, the configuration fragment that turns on what this board needs, and the drivers it
loads on top of a Generic Kernel Image.

```
kernel           //common:kernel_aarch64 — Google's GKI, unmodified gki_defconfig
this repository  device tree + X6837.fragment + 349 out-of-tree driver targets
contract         gki/aarch64/symbols/X6837 — the symbols those drivers need from GKI
```

> **Build.** The Kleaf GKI build below is what runs on the device. `kernel_aarch64` builds from an
> unmodified `gki_defconfig` and Google's own fragment; the MediaTek platform drivers are
> `ddk_module` targets in `X6837/modules/` or `module_outs` of the `X6837` kernel_build on top of
> it, never part of `kernel_aarch64`. `module_layout` and the per-symbol CRCs of the modules are
> checked against the kernel on every build. The standalone `make` path does not build a module
> set that matches the device; see **[docs/BUILD.md](docs/BUILD.md)**.

No confidential vendor material went into this, and there was no vendor support or
collaboration of any kind. The base is Google's Android Common Kernel. The device tree was
**reconstructed by hand from the stock DTB** extracted off a retail unit — a compiled binary, not
source, decoded and rebuilt from scratch as `.dts`/`.dtsi`. The out-of-tree drivers started from
**MediaTek's own published open-source kernel sources** for this SoC family — the GPL sources
MediaTek is required to release for its chips, not anything confidential or device-specific — then
were fixed and adapted board by board; **"What is actually ours"** below says how much of that had
to change.

## 📦 What is in here

| | |
|---|---|
| **Kernel** | Google ACK `android16-6.12-2026-09` (`6.12.92`), consumed as `//common:kernel_aarch64` — this repository builds only the drivers on top of it |
| **Device tree** | `X6837.dts` + 18 `mt6789-*.dtsi`, rebuilt from the stock DTB, **zero `dtc` warnings** |
| **Config** | `X6837/X6837.fragment` on top of `gki_defconfig`, checked on every build by Kleaf's `check_defconfig`. `arch/arm64/configs/X6837_defconfig` remains for the legacy kernel-only `make` path, which no longer has a matching module build |
| **Drivers** | `X6837/modules/` — 349 `ddk_module` targets, 5 098 C sources and headers |
| **KMI** | `gki/aarch64/symbols/X6837` — what those drivers need from the kernel, in the format Google's own tooling writes |
| **Load order** | `X6837/vendor_boot.modules.load` + `X6837/vendor_dlkm.modules.load` — 371 modules, in the order the device loads them |

🚫 No blobs, no firmware, no bootloader, no prebuilt binaries — **verified by file content, not
by extension.** Proprietary userspace is extracted by each user from their own device.

## 🚀 Build

Android 16 dropped non-Bzlmod kernel builds, so **Kleaf**, the Bazel build Google ships with the
ACK, is the supported entry point. The workspace is the ACK repo manifest with `kernel/common`
replaced by this repository:

```sh
tools/bazel build //common/X6837:X6837_modules_install
```

A plain `make` build of the kernel image alone still works, without a full Kleaf workspace — see
**[docs/BUILD.md](docs/BUILD.md)** for what it is still useful for and, more importantly, what it
no longer builds:

```sh
TOOLCHAIN=/opt/toolchains/llvm-19.1.4-aarch64 ./build.sh ../k612-out
```

> 🔴 **The clang version matters.** clang decides symbol CRCs and `module_layout`. Build the
> kernel with one major version and the modules with another, and every module refuses to load
> without saying why — which is one reason the Kleaf path above, where both come from the same
> build, is the one that ships.

> 🔴 **Memory.** Generating BTF (`pahole`) peaks near **14.4 GiB**. Under that ceiling the build
> dies with a bare `Killed` and `FAILED: load BTF from vmlinux: Invalid argument`, naming nothing.
> In a container or VM, check the limit that applies to the build, not the machine's total.

Modules, ABI checking, and the path to a flashable image → **[docs/BUILD.md](docs/BUILD.md)**.

## 🔧 What is actually ours

MediaTek keeps almost everything outside the kernel proper, and no device-specific material was
available to start from. So most of this repository is work, not configuration.

<table>
<tr><td width="30%"><b>most</b><br><sub>of the driver directories</sub></td>
<td>carry local fixes: vendor code that was wrong for this board, targeted another SoC revision,
or did not compile against a modern kernel. What changed and why is in the commit history for
each driver.</td></tr>
<tr><td><b>4 modules</b><br><sub>written from scratch</sub></td>
<td>for problems no vendor code solved — see the table below.</td></tr>
<tr><td><b>Reconstructed</b><br><sub>from the stock binaries</sub></td>
<td><code>musb_hdrc_recon</code> (MediaTek musb, built as the `musb_hdrc` target), <code>tran_fp</code>, <code>tran_touch</code>, <code>tran_usb_ctrl</code>, <code>tran_water_detect</code> and the touch glue of <code>ilitek_common</code>.</td></tr>
</table>

<details open>
<summary><b>Written from scratch</b></summary>

| | |
|---|---|
| `X6837_ufs_screen` | storage behaviour specific to this board |
| `pn553` | NFC controller driver (`/dev/pn553`): single open, interrupt-driven reads, power and download-mode control for the SLM controller |
| `tran_faceguard` | face unlock security: front sensor audit, liveness attestation, kernel lockout, sealed template storage |
| `aee_aed/expdb_pstore_ack` | drops the stale crash copy the MediaTek LK keeps in `expdb`, so `/sys/fs/pstore` reports the current boot |

</details>

**🔌 The USB one is worth calling out.** `musb_hdrc_recon` fixes a defect that made the device
unable to sleep *at all*: on cable unplug the gadget teardown runs before the disconnect work, so
the driver's own release path was unreachable and the "USB suspend lock" stayed held forever.

**⬆️ Upstream work pulled back.** UFS MediaTek clock-scaling and Vcore binding from **v6.17** are
merged into this 6.12 tree. A systematic diff of the MediaTek clock drivers against **v6.18** was
done and closed with **no delta needed** — a negative result worth stating, because it means the
clock layer here is already current.

## 🖥 Hardware

| Works | |
|---|---|
| **Boot** | ~21 s to `boot_completed` |
| **Audio** | speaker, earpiece, headset, Bluetooth, microphone, in-call |
| **Cellular** | calls, SMS, mobile data, IMS/VoLTE registration, LTE carrier aggregation (B3 + B7), SIM on/off |
| **Wireless** | Wi-Fi (regulatory country follows the SIM), Bluetooth, FM radio |
| **NFC** | SLM controller through the `hardware/slm/nfc` HAL and the `pn553` driver: reader, MIFARE Classic, card emulation |
| **Camera** | rear S5KHM6SX (4K recording), front GC32E1, macro GC02M1, flash OCP81375 |
| **Video** | hardware Codec2 decode and encode, 4K encode |
| **Security** | face unlock (2D RGB, class WEAK) with `tran_faceguard`; fingerprint driver (`tran_fp`): no sensor is fitted on the reference unit, its absence is detected at probe and the system runs without errors |
| **System** | USB (adb/MTP), charging, suspend/resume with deep sleep, 120 Hz display |
| **Thermal** | MediaTek thermal framework drivers; vendor policy via `thermal_core` |
| **Diagnostics** | pstore/ramoops reports the current boot only |

| Not present on this hardware | |
|---|---|
| **5G** | the modem is LTE only (LWCG) |
| **eSE** | no secure element; the NFC HAL reports none |
| **ViLTE** | follows the carrier configuration of the SIM |

**🔁 Reproducible.** Two builds from the same tree and toolchain now produce a **byte-identical
`Image`**. `build.sh` pins the build user, host and `SOURCE_DATE_EPOCH`; before that the account
name and the build moment were compiled in, and two builds differed by ~0.7 %. Verified on one
machine into one output path — a different absolute build path is not separately tested.

## 📊 Status

This is the kernel the device runs every day under LineageOS 24.0 (Android 17). It is an independent
bring-up by one person; keep a way to restore the stock firmware.

Current focus is stability and power consumption. Kernel **6.18** is the next candidate.

### Verification

| | |
|---|---|
| **Daily use** | the author's phone, running this kernel every day |
| **Reproducible builds** | byte-identical `Image` from the same tree and toolchain |
| **Module ABI** | checked numerically on every build (`module_layout`, per-symbol CRC) — see [docs/BUILD.md](docs/BUILD.md) |

## 📚 Documentation

| | |
|---|---|
| **[docs/BUILD.md](docs/BUILD.md)** | Clean clone → kernel → modules → verified set |
| **[docs/MODULES.md](docs/MODULES.md)** | The driver trees: provenance, load order, gates |
| **[docs/HARDWARE.md](docs/HARDWARE.md)** | The device, and the behaviours that are invisible until they bite |
| **[docs/PORTING.md](docs/PORTING.md)** | Reusing this on another MT6789/MT8781 board |

## 🕰 Where this came from

A forward-port. The device shipped on `android12-5.10`; the work went **5.10 → 6.1 → 6.12**, and
each step had to boot before the next could start.

This repository carries two branches. **`android16-6.12`** is the one to build against --
that is where the drivers, the device tree, and all ongoing work live. **`android14-6.1`** is
the earlier step: the first forward-port of this device off its original vendor kernel, where
the device tree and most of the driver work were first proven on real hardware. It is kept as
history, unmaintained -- see its own README for what that means. The drivers are not duplicated
there: `X6837/modules/` lives only on `android16-6.12` and builds against either kernel.

## 🔎 Useful beyond this phone

Most of the work is SoC-level, not board-level, so it transfers to any **MT6789 / MT8781
(Helio G99)** bring-up on a modern kernel:

- **6.12 on a platform that shipped with 5.10** — the full path (`android12-5.10` →
  `android14-6.1` → `android16-6.12-2026-09`), including the API drift that actually hurts:
  scheduler, cpufreq and devfreq changes the MediaTek performance and DVFS helpers depend on.
- **349 out-of-tree MediaTek module targets** (371 modules in the load lists) building against a
  current ACK — display, camera, audio DSP, Wi-Fi/BT, sensors, thermal, charging, UFS, USB, the
  CCCI modem interface, co-processors (`sspm_v3`, `mcupm`, `vcp`, `adsp`), memory and bus
  protection, and the GPU stack.
- **A device tree reconstructed from a stock DTB** to zero `dtc` warnings — 18 `mt6789-*.dtsi`
  covering clocks, pinctrl, regulators, display, camera, audio, thermal, reserved memory.
- **SCMI/SSPM on MediaTek**: upstream `arm_scmi` needs `arm,scmi-shmem` on the shared-memory
  nodes, which stock trees do not carry; the vendor `tinysys` protocol (id `0x80`) needs a
  `vendor_id` on kernels ≥ 6.9.
- **A reconstructed `musb` gadget/host driver**, including the unplug path that otherwise holds a
  wakeup source and stops the device suspending entirely.

<details>
<summary><sub>Search terms</sub></summary>
<sub>

MT6789, MT8781, MT8781V-CA, Helio G99, MediaTek, mtk, android16-6.12, Android Common Kernel, ACK,
LineageOS 24, Android 17, out-of-tree kernel modules, vendor modules, GKI, `mtk-cmdq`,
`wlan_drv_gen4m`, `eccci`, `ccci_mdinit`, `hf_manager`, `soc_temp_lvts`, `ufs-mediatek`, `sspm`,
`mcupm`, `tinysys`, `device_apc_mt6789`, `imgsensor`, `mt6366`, `snd_soc_mt6789_afe`, `musb_hdrc`,
gen4m, MOLY modem firmware, `md1img`.

</sub>
</details>

---

<div align="center">
<sub>

**GPL-2.0**, as upstream Linux — see [COPYING](COPYING) and [LICENSES/](LICENSES).
The reconstructed device tree and everything in `X6837/modules/` are under the same terms.
Files carrying an upstream MediaTek dual GPL-2.0/BSD header keep it unchanged.

</sub>
</div>
