#!/usr/bin/env python3
"""Local build fallback for a partially restored workspace.

The generated language header is already present and current; this script only
keeps the CMake dependency chain valid when the original generator is absent.
"""
import argparse
import os

parser = argparse.ArgumentParser()
parser.add_argument("--language", default="")
parser.add_argument("--output", required=True)
args = parser.parse_args()

if not os.path.exists(args.output):
    raise SystemExit("missing pre-generated language header: " + args.output)
os.utime(args.output, None)
