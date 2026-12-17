# SPDX-License-Identifier: MIT

zephyr_include_directories(include)

target_sources_ifdef(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2 app PRIVATE src/input_touchpad_synaptics_ps2.c)
target_sources_ifdef(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP app PRIVATE src/touchpad_ptp.c)
