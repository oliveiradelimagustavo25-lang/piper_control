#!/usr/bin/env python3
"""Compile and run the production motion follow-up policy without a ROS graph."""
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[2]
    compiler = shutil.which('g++')
    if compiler is None:
        raise RuntimeError('Requires g++')
    with tempfile.TemporaryDirectory(prefix='piper-motion-followup-') as directory:
        binary = Path(directory) / 'check_motion_followup'
        subprocess.run([
            compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror',
            '-I', str(root / 'src/my_robot_commander/include'),
            str(root / 'test/probes/fixtures/check_motion_followup.cpp'), '-o', str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    main()
