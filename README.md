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
* Nothing else: the module talks PS/2 by itself and does **not** need the `ps2_gpio` driver or any
  TrackPoint module (it works next to one).

## How to connect

A brief description can be found [here](https://github.com/bulat-chu/zmk-old-ps2-synaptics-touchpad/blob/main/hardware-info.md).

### How the bytes are received

* **RP2040 / RP2350 (recommended): PIO.** Add `pio = <&pio0>;` to the touchpad node and enable that PIO
  block. A PIO state machine samples DATA at every falling edge of CLK and hands whole bytes to the
  driver. No interrupts are locked while receiving, the receiving thread sleeps between bytes, and an
  interrupt-driven PS/2 TrackPoint on the same chip is not disturbed. The pins stay ordinary GPIOs.
  CLK and DATA must both be in GPIO 0..31 or both in 16..47 (RP2350B).
* **Any other chip: polled.** Without `pio` the CPU waits for the clock edges itself and locks
  interrupts for about 1 ms per byte (that is 30–50 % of the time while a finger is on the pad), and the
  receiving thread never lets the MCU sleep. It was the first implementation: an interrupt-driven PS/2
  host sampled the bits too late on this pad (the ACK `0xFA` was read as `0xF6`).

Commands to the pad (start-up, on/off) are sent by the CPU in both cases.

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

## Trying the pad alone

The module carries a test shield, `tpad_test`: only the touchpad (GPIO 0 = DATA, 1 = CLK, 2 = RST,
received with `pio0`), no keys. Change the pins in `boards/shields/tpad_test/tpad_test.overlay`.

```
west build -p -d build/tpad_test -s zmk/app -b rpi_pico2/rp2350a/m33 -- \
  -DSHIELD=tpad_test -DZMK_EXTRA_MODULES=/path/to/zmk-old-ps2-synaptics-touchpad
```

Add `-S zmk-usb-logging` (before `--`) to see the `TPAD:` log on the USB serial port.

## Devicetree (see `docs/example.overlay`)

```dts
&pio0 {
    status = "okay";
};

/ {
    touchpad_ps2: touchpad_ps2 {
        compatible = "zmk,input-touchpad-synaptics-ps2";
        status = "okay";
        clk-gpios  = <&gpio0 1 GPIO_ACTIVE_HIGH>;
        data-gpios = <&gpio0 0 GPIO_ACTIVE_HIGH>;
        rst-gpios  = <&gpio0 2 GPIO_ACTIVE_LOW>;
        pio = <&pio0>;                       /* RP2040/RP2350: receive with PIO */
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

## Switching the touchpad off

* **While the USB host sleeps** the pad is switched off by itself (`OFF_WHILE_HOST_ASLEEP=y`): a touch
  can then not wake the computer. It comes back when the host wakes up.
* **With a key**: the behavior `zmk,behavior-touchpad-power` takes `TPAD_ON`, `TPAD_OFF` or `TPAD_TOGGLE`:

  ```dts
  #include <dt-bindings/zmk/touchpad_power.h>
  / {
      behaviors {
          tpad: touchpad_power {
              compatible = "zmk,behavior-touchpad-power";
              #binding-cells = <1>;
          };
      };
  };
  /* in a layer: &tpad TPAD_TOGGLE */
  ```
* **From C** (another module, e.g. a ThinkPad Fn+F8 cycle over TrackPoint and touchpad):
  `zmk_touchpad_set_enabled()`, `zmk_touchpad_is_enabled()`, `zmk_touchpad_toggle()` in
  `<zmk/touchpad_power.h>`.

Off means: reporting disabled (`F5`), the pad put into its own sleep mode (`SLEEP_WHEN_OFF`, for pads with
the sleep capability; the X201 pad has it), the host told that all fingers and buttons are up, and nothing
is read. Switching on sets the mode again, which also wakes the pad (about 0.1 s). With
`OFF_HOLDS_RESET=y` the pad is held in reset instead (least power, but switching on takes the whole
start-up, about 2.5 s). If the pad does not take the off commands it is held in reset as well.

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
| `RECOVERY`, `RECOVERY_STALL_MS` | y, 300 | start the pad again when it restarts by itself (its `AA 00` answer outside a packet, for example after it is plugged in again) or stops sending while a finger is on it; first a quick start (mode and reporting only, about 0.1 s), the whole start-up (about 2.3 s) only if that fails; at most once a second, and the host is told that all fingers are up |
| `OFF_WHILE_HOST_ASLEEP` | y | switch the pad off while the USB host is suspended (a touch cannot wake it) |
| `SLEEP_WHEN_OFF` | y | use the pad's sleep mode while it is off |
| `OFF_HOLDS_RESET` | n | hold the pad in reset while it is off (slow to switch on) |
| `PTP` | y | enable PTP mode |
| `PTP_TYPING_GUARD` | n | mark touches right after a key press as palm also in PTP mode (the host has its own disable-while-typing) |
| `PTP_WIDTH_MM10`, `PTP_HEIGHT_MM10` | 589, 251 | **physical size of the active surface in 0.1 mm, told to the host. Measure your pad.** |
| `PTP_MATCH_MAX`, `PTP_LIFT_GRACE_FRAMES`, `PTP_F2_STALE_MS` | 1500 / 3 / 100 | contact tracking |
| `PTP_THIRD_FINGER` | y | report a third contact (the pad only counts the third finger, the contact follows the middle of the other two); turn off to report at most two |
| `PTP_HID_DEVICE` | "HID_1" | name of the USB HID device used for the touchpad interface |
| `PTP_FRAME_ON_AGM` | n | experimental: a frame for every second-finger packet |
| `LOG_INTERVAL_MS` | 200 | how often finger coordinates are logged (with the polled receiver every line briefly interrupts the reading) |

## Debugging

The log shows the pad's own view (`TPAD: 2 fingers f1=… f2=… w=…`) and, in PTP mode, what is really sent
(`TPAD: PTP sent count=2 [id0 down x,y] …`) plus, when all fingers are up, USB counters (frames sent, write errors, endpoint waits that timed out, motion frames dropped while the endpoint was busy, forced endpoint resets) and `queue-max` / `max-irq-lock` (the fullest the packet queue has been, the longest lock by the PS/2 transport in microseconds: with PIO only while a command is sent, and then only the other threads are held off, interrupts stay on, so the TrackPoint does not lose bits while the pad is started) and, with PIO, how often the receiver had to be put back in step.

Reliability notes: the pad is started again and again until it answers (pauses grow to 10 s), so it may be plugged in after the adapter; if packets are lost the cursor does not jump; a lift made up by the driver (switching off, restart) is never taken for a tap. To see what the host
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
* The module drives one touchpad (its state is a single static instance).
* The PTP certification blob is the default one documented by Microsoft; the device is not certified.

See `docs/PROTOCOL.md` for what was learned about the pad's packet format.

## License

The Kconfig, CMake and new files say MIT (SPDX); choose the license for the whole module and add a
`LICENSE` file.
