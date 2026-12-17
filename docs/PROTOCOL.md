# Synaptics PS/2 touchpad: what was learned

Tested on the ThinkPad X201 pad (firmware 7.4, model id `01 e0 b1`, capabilities `0xd047b1`, extended
capabilities with ADV_GESTURE, no image sensor, no middle button). Resolution as reported by the pad:
83 x 207 units/mm (the vertical value looks suspicious: measure the pad).

## Bringing it up

1. Reset (RST pin, then `FF`) -> `FA AA 00`.
2. Queries use the "special command" sequence: `E6`, then four times (`E8` + 2 bits of the argument),
   then `E9` and three response bytes. Identify = `0x00`, capabilities = `0x02`, resolution = `0x08`,
   extended 0x0c = `0x0c`.
3. Mode: `sliced(0xC5)` then `F3 14`. 0xC5 = absolute (0x80) + high rate (0x40) + gestures off (0x04) +
   W mode (0x01). With the hardware gestures left on (0xC1) the stream contains damaged packets and the
   second finger never shows up.
4. Advanced gesture mode: `sliced(0x03)` then `F3 C8`, then `F4` (enable reporting).

A multi-byte sequence must never be resent byte by byte after a lost ACK; repeat the whole sequence.

## Off and sleep

`F5` stops reporting. Capabilities bit 4 (`0xd047b1` has it) means the pad has a sleep mode: mode byte
bit 3 (`sliced(0xCD)` + `F3 14`) stops scanning; `sliced(0xC5)` + `F3 14` wakes it, then advanced gesture
mode and `F4` are sent again.

## Packets (6 bytes)

Sync: `(b0 & 0xC8) == 0x80` and `(b3 & 0xC8) == 0xC0`. Re-synchronise by sliding one byte, not by
discarding the whole packet.

* `w = ((b0&0x30)>>2) | ((b0&0x04)>>1) | ((b3&0x04)>>2)`
* `w == 2`: advanced-gesture packet = **second finger**, `x = (((b4&0x0f)<<8)|b1)<<1`,
  `y = (((b4&0xf0)<<4)|b2)<<1`, `z = ((b3&0x30)|(b5&0x0f))<<1` (type in `(b5&0x30)>>4`, 1 = position).
* otherwise: first finger, `x = (b3&0x10)<<8 | (b1&0x0f)<<8 | b4`, `y = (b3&0x20)<<7 | (b1&0xf0)<<4 | b5`,
  `z = b2`; `w` 0 = two fingers, 1 = three or more, 4..7 = one finger, wider = a wide contact.
* Buttons: bit 0 of `b0` = left, bit 1 = right.
* Two packets alternate (about 41 per second each when two fingers touch, about 82 for one).
* z = 0, or x = y = 1, means "no finger". Light touches build up pressure over 10-15 packets and the
  position drifts by 100-150 units meanwhile.
* The fingers keep their slot in the order they landed. If the first one leaves, the second becomes slot 1.
  The pad does **not** give positions for a third finger.
* The "three fingers" flag flickers while two fingers move: debounce it.

## PTP pitfalls found on the way

* After the X/Y usages of a contact the usage page is Generic Desktop. Every repeated contact must start
  with `USAGE_PAGE (Digitizers)` again, otherwise Confidence / Tip Switch / Contact ID of contacts 2 and 3
  get Generic Desktop usages and Linux sees one finger only. The decoded `debugfs` output
  (`GenericDesktop.FeatureNotification`, `Vz`, `0051`) gives it away.
* With the "contact count accurate" quirk Linux reads the first `Contact Count` slots of a report in
  order, so live contacts must be packed at the front. Do not index slots by contact id.
* PTP y starts at the top; the pad's y grows upwards.
* Windows ignores a PTP device without the 256-byte certification feature report; Microsoft documents a
  default blob.
