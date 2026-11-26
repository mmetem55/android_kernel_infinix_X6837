# Deliberate deviations from the prebuilt modules

Everything else in `flashlight/` and `flashlight-ocp81375/` was reconstructed
from `flashlight.ko` / `ocp81375.ko` (5.10.177 GKI) and ported to the 6.12 API.
Inputs inside the valid range behave identically; the items below only differ
where the original is buggy or unsafe. The behavioural ones are tagged `DEVIATION(prebuilt)`
in the source; the cosmetic ones (errno of `i2c_add_driver`, the
`IS_CHARGER_READY` log text, mode value after uninit) are listed here only.

## ocp81375.c
| Where | Prebuilt | Here |
|---|---|---|
| `SET_DUTY`, `strobe`, `GET_DUTY_CURRENT` level | table indexed unclamped (OOB read) | clamped to `[0, level_num-1]` |
| `strobe_store` | bare `set_driver(0)`, never powers the chip, `mdelay(dur)` | `set_driver(1)` ... `set_driver(0)`, `msleep(dur)` |
| `ioctl`, bad channel | bounds-check trap (`brk`) | `-EINVAL`; `-ENODEV` if probe did not finish |
| `probe`, ID mismatch | `-EFAULT` | `-ENODEV` |
| `probe` failure / `remove` | `kfree(pdata)` even for platform data; `remove` leaks chip/pdata | free only what was allocated; `remove` frees, cancels timers |
| `enable`/`disable` register read error | negative errno masked into the value | treated as 0 |
| `i2c_add_driver` failure | returns `-1` | returns the errno |
| `FLASH_IOC_IS_CHARGER_READY` debug text | prints the `SET_ONOFF` string | prints its own name |
| Channel mode after uninit | `4` | `0` (only `== 3` is ever tested) |

## flashlight-core.c
| Where | Prebuilt | Here |
|---|---|---|
| `pt_strict` around torch use | zeroed, second torch request loses the saved value | saved once, restored when no torch user remains |
| device unregister | `fdev_pcb` and thermal timer left armed (use-after-free) | `fl_forget_fdev()` clears both |
| `FLASHLIGHTIOC_X_SET_DEBUG` (nr 31) | unnamed in the binary | named here |
