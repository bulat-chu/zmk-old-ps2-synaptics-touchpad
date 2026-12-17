# zmk-old-ps2-synaptics-touchpad

A ZMK module for **Synaptics PS/2 touchpads** (developed on the ThinkPad X201 pad) that works in two ways:

* **Mouse mode** – the firmware does the work of a touchpad driver: cursor motion, tap to click, tap and
  drag, two-finger scroll, two-finger tap (right click), palm and typing protection, the physical
  left/right buttons. Works with any host.
* **Windows Precision Touchpad (PTP) mode** – a second USB HID interface that looks like a precision
  touchpad. A host that knows PTP (Windows 10/11, Linux with `hid-multitouch` + libinput) switches the
  device over by itself and does all gestures. Any other host simply stays in mouse mode.

The two modes live side by side and are chosen **by the host** (input mode feature report), so one
firmware serves everything. In PTP mode the module sends no mouse events at all.

## What you need

* ZMK with pointing / input listener support (`zmk,input-listener`) and the Zephyr legacy USB HID class
  (tested with ZMK on Zephyr 4.1).
* A touchpad with a PS/2 interface (3.3 V logic: use a level shifter if your MCU is not 5 V tolerant).
  Pins: CLK, DATA and RST of the pad. RST of the X201 pad is active low.
* Nothing else: the module talks PS/2 by itself (polled, bit-banged) and does **not** need the
  `ps2_gpio` driver or any TrackPoint module.

> The PS/2 transfers are polled, and the receiving thread runs at the lowest priority and busy-waits for the
> pad's clock. This was a deliberate choice: an interrupt-driven PS/2 host sampled the bits too late on
> this pad (the ACK `0xFA` was read as `0xF6`). It costs idle time (the MCU never sleeps while the module
> runs), so keep that in mind for battery-powered builds.

## Adding the module

`config/west.yml` of your ZMK config:

```yaml
manifest:
  remotes:
    - name: YOUR_GITHUB_NAME
      url-base: https://github.com/YOUR_GITHUB_NAME
  projects:
    - name: zmk-old-ps2-synaptics-touchpad
      remote: YOUR_GITHUB_NAME
      revision: main
```

For a local build pass it as an extra module: `-DZMK_EXTRA_MODULES="/path/to/zmk-old-ps2-synaptics-touchpad"`
(several modules are separated by `;`).

## Devicetree (see `docs/example.overlay`)

```dts
/ {
    touchpad_ps2: touchpad_ps2 {
        compatible = "zmk,input-touchpad-synaptics-ps2";
        status = "okay";
        clk-gpios  = <&gpio0 1 GPIO_ACTIVE_HIGH>;
        data-gpios = <&gpio0 0 GPIO_ACTIVE_HIGH>;
        rst-gpios  = <&gpio0 2 GPIO_ACTIVE_LOW>;
    };

    touchpad_input_listener: touchpad_input_listener {
        compatible = "zmk,input-listener";
        status = "okay";
        device = <&touchpad_ps2>;
    };
};
```

## Config (see `docs/example.conf`)

```
CONFIG_ZMK_USB=y
CONFIG_INPUT=y
CONFIG_ZMK_POINTING=y
CONFIG_USB_HID_DEVICE_COUNT=2      # PTP is a second USB HID device
CONFIG_HID_INTERRUPT_EP_MPS=64     # a PTP report is 20 bytes
```

The build stops with a clear message if the two USB lines are missing while PTP is enabled. To use the
module as a mouse only, set `CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP=n` (and the USB lines are not needed).

After flashing, **unplug and replug USB**: the host reads the report descriptor when the device is
connected. On Windows (also in a virtual machine) remove the old device in Device Manager first.

### Optional devicetree properties

The active area can be set per device in the touchpad node (the Kconfig values are the defaults):

```dts
x-min = <1054>;  x-max = <5939>;      /* pad units, see the log of the first touches */
y-min = <394>;   y-max = <5591>;
ptp-width-mm10 = <589>;  ptp-height-mm10 = <251>;   /* physical size in 0.1 mm, PTP mode */
```

## Tuning (Kconfig, prefix `CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_`)

| Symbol | Default | Meaning |
|---|---|---|
| `SPEED_PERCENT` | 25 | cursor speed (the vertical speed is corrected with the resolution the pad reports) |
| `NATURAL_SCROLL` | y | content follows the fingers; `n` inverts both axes |
| `SCROLL_MM_PER_NOTCH_X10` | 40 | finger travel for one wheel notch (4.0 mm) |
| `SCROLL_AXIS_LOCK` | y | scroll along one axis only |
| `TAP_MAX_MS` / `TAP_MOVE` | 310 / 150 | longest tap, largest finger travel during a tap |
| `DRAG_WINDOW_MS` | 300 | a touch this soon after a tap starts a drag |
| `TYPING_GUARD_MS` | 350 | touches starting this soon after a key press are ignored (0 = off; modifiers do not count) |
| `PALM_PACKETS` | 4 | wide contact (`w >= 8`) this many packets in a row is a palm |
| `Z_ON` / `Z_OFF` | 30 / 25 | touch pressure hysteresis |
| `SUPPRESS_DOWN_PACKETS`, `SUPPRESS_COUNT_CHANGE_PACKETS` | 3 / 3 | no cursor motion right after landing or after the finger count changes |
| `LAND_Z_RISE`, `LAND_MAX_PACKETS` | 6 / 15 | no motion while the pressure is still building up |
| `LIFT_DELAY_PACKETS` | 3 | cursor steps held back and dropped when the finger leaves (removes lift-off drift) |
| `HOOKBACK_Z`, `MAX_JUMP` | 80 / 800 | lift-off and glitch filters |
| `THIRD_FINGER_ON_PACKETS` / `_OFF_` | 6 / 3 | debounce of the pad's flickering "three fingers" flag |
| `X_MIN` `X_MAX` `Y_MIN` `Y_MAX` | 1054 5939 394 5591 | active area in pad units (measure yours in the log) |
| `RECOVERY`, `RECOVERY_STALL_MS` | y, 300 | start the pad again when it restarts by itself (its `AA 00` answer outside a packet) or stops sending while a finger is on it; at most once in 5 s, and the host is told that all fingers are up |
| `PAUSE_WHEN_USB_SUSPENDED` | n | do not poll while the USB host sleeps (saves power, but the pad cannot wake the host; not for builds that also use Bluetooth) |
| `PTP` | y | enable PTP mode |
| `PTP_TYPING_GUARD` | n | mark touches right after a key press as palm also in PTP mode (the host has its own disable-while-typing) |
| `PTP_WIDTH_MM10`, `PTP_HEIGHT_MM10` | 589, 251 | **physical size of the active surface in 0.1 mm, told to the host. Measure your pad.** |
| `PTP_MATCH_MAX`, `PTP_LIFT_GRACE_FRAMES`, `PTP_F2_STALE_MS` | 1500 / 3 / 100 | contact tracking |
| `PTP_THIRD_FINGER` | y | report a third contact (the pad only counts the third finger, the contact follows the middle of the other two); turn off to report at most two |
| `PTP_HID_DEVICE` | "HID_1" | name of the USB HID device used for the touchpad interface |
| `PTP_FRAME_ON_AGM` | n | experimental: a frame for every second-finger packet |
| `LOG_INTERVAL_MS` | 200 | how often finger coordinates are logged (every line briefly interrupts the polled receive) |

## Debugging

The log shows the pad's own view (`TPAD: 2 fingers f1=… f2=… w=…`) and, in PTP mode, what is really sent
(`TPAD: PTP sent count=2 [id0 down x,y] …`) plus, when all fingers are up, USB counters (frames sent, write errors, endpoint waits that timed out, motion frames dropped while the endpoint was busy, forced endpoint resets) and `queue-max` / `max-irq-lock` (the fullest the packet queue has been, the longest time interrupts were locked by the PS/2 transport in microseconds).

Reliability notes: the pad is started again and again until it answers (pauses grow to 10 s), so it may be plugged in after the adapter; if packets are lost the cursor does not jump; interrupts are locked only while a PS/2 byte is on the wire, not while waiting for the pad. To see what the host
receives on Linux:

```
sudo cat /sys/kernel/debug/hid/<device>/events      # decoded reports; find the device whose rdesc has "Touch Pad"
sudo libinput record -o /tmp/tp.yml /dev/input/eventN
sudo libinput debug-events --enable-tap
```

On Arch the `libinput` tool is in the `libinput-tools` package.

## Tests

`test/run_tests.sh` builds the gesture logic and the PTP code on a PC with stub headers, replays
scenarios (tap, drag, scroll, palm, typing guard, contact tracking, mode switching, restart of a pad that
stopped answering), compiles the hardware build for a matrix of option combinations with `-Werror` (the
option defaults are read from `Kconfig`, so new options are covered automatically) and checks the report
descriptor with `hid-tools` when it is installed. No hardware needed.

## Known limits

* The pad reports positions of **two** fingers; a third finger is only counted (`w = 1`). In PTP mode the
  third contact is made up from the other two. Pinch is possible with two separated fingers only.
* Two fingers placed very close together may be reported by the pad as one wide finger.
* The module drives one touchpad: every pad needs a receiver that busy-waits for its clock, and two of
  them at the same priority would starve each other. Several pads would need one shared polling thread.
* The PTP certification blob is the default one documented by Microsoft; the device is not certified.

See `docs/PROTOCOL.md` for what was learned about the pad's packet format.

## License

Choose a license and add a `LICENSE` file (the sources carry no license header yet).
