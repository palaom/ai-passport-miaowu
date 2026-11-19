#!/usr/bin/env python3
"""Fallback assets step for the handoff workspace.

The original asset generator (scripts/spiffs_assets, Image_Converter,
ogg_converter ...) is not part of the handoff snapshot. This script keeps the
CMake dependency chain valid by copying a pre-built, byte-identical copy of
generated_assets.bin (taken from the released V1.61 image, assets partition
@0x600000) into the build directory.

If you restore the real generator later, delete this file's body and point
CMake back at the upstream script.
"""
import argparse
import os
import shutil

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PREBUILT = os.path.join(os.path.dirname(SCRIPT_DIR), "prebuilt", "generated_assets.bin")

parser = argparse.ArgumentParser()
parser.add_argument("--sdkconfig", default="")
parser.add_argument("--output", required=True)
parser.add_argument("--max_size", default="")
args, _ = parser.parse_known_args()

if os.path.exists(args.output):
    os.utime(args.output, None)
    raise SystemExit(0)

if not os.path.exists(PREBUILT):
    raise SystemExit(
        "missing pre-built assets: %s (expected a copy of generated_assets.bin)" % PREBUILT
    )

os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
shutil.copyfile(PREBUILT, args.output)
print("assets: copied prebuilt %s -> %s (%d bytes)" % (
    PREBUILT, args.output, os.path.getsize(args.output)))

if args.max_size:
    try:
        limit = int(args.max_size, 0)
    except ValueError:
        limit = None
    if limit and os.path.getsize(args.output) > limit:
        raise SystemExit("assets binary exceeds partition size: %d > %d" % (
            os.path.getsize(args.output), limit))
