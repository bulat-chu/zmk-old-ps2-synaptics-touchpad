#!/usr/bin/env python3
"""Print -D flags with the default value of every option of ../Kconfig, then apply overrides.

usage: kconfig_defaults.py [NAME=VALUE ...]   (NAME without the CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_ prefix;
                                                 VALUE y/n for booleans, a number for integers)
"""
import re, sys, os

PREFIX = "ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2"
kconfig = open(os.path.join(os.path.dirname(__file__), "..", "Kconfig")).read()
symbols = {}
cur = None
for line in kconfig.splitlines():
    m = re.match(r"config (\w+)", line)
    if m:
        cur = m.group(1)
        symbols[cur] = {"type": None, "default": None}
        continue
    if cur is None:
        continue
    m = re.match(r"\s+(bool|int|string)\b", line)
    if m:
        symbols[cur]["type"] = m.group(1)
    m = re.match(r"\s+default\s+(\S+)", line)
    if m and symbols[cur]["default"] is None:
        symbols[cur]["default"] = m.group(1)

values = {}
for name, info in symbols.items():
    if name == PREFIX:
        continue
    d = info["default"]
    if info["type"] == "bool":
        values[name] = d == "y"
    elif info["type"] == "int" and d is not None:
        values[name] = int(d)
    elif info["type"] == "string" and d is not None:
        values[name] = d

for arg in sys.argv[1:]:
    k, v = arg.split("=", 1)
    full = k if k.startswith(PREFIX) else PREFIX + "_" + k
    if v in ("y", "n"):
        values[full] = v == "y"
    elif v.startswith('"'):
        values[full] = v
    else:
        values[full] = int(v)

flags = ["-DCONFIG_%s=1" % PREFIX]
for name, v in sorted(values.items()):
    if v is True:
        flags.append("-DCONFIG_%s=1" % name)
    elif v is False:
        continue
    elif isinstance(v, str):
        flags.append("-DCONFIG_%s=%s" % (name, v))
    else:
        flags.append("-DCONFIG_%s=%d" % (name, v))
print(" ".join(flags))
