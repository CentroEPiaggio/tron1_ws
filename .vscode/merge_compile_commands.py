#!/usr/bin/env python3
"""Merge the per-package compile_commands.json written by colcon (build/<pkg>/) into
build/compile_commands.json, the single file the C/C++ extension reads (settings.json).
Run from the workspace root after `colcon build` (the VS Code build tasks do it)."""
import glob
import json

entries = []
for path in sorted(glob.glob('build/*/compile_commands.json')):
    with open(path) as f:
        entries += json.load(f)
with open('build/compile_commands.json', 'w') as f:
    json.dump(entries, f, indent=1)
print(f'build/compile_commands.json: {len(entries)} entries')
