#!/usr/bin/env python3
"""Compile and run the production held-offset arithmetic tests; no ROS graph or simulation."""
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[2]
    compiler = shutil.which('g++')
    tf2_include = Path('/opt/ros/humble/include/tf2')
    if compiler is None or not (tf2_include / 'tf2/LinearMath/Transform.hpp').is_file():
        raise RuntimeError('Requires g++ and the existing ROS 2 Humble tf2 headers')
    with tempfile.TemporaryDirectory(prefix='piper-held-offset-') as directory:
        binary = Path(directory) / 'check_held_offset'
        subprocess.run([
            compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror',
            '-I', str(root / 'src/my_robot_commander/include'), '-I', str(tf2_include),
            str(root / 'test/probes/fixtures/check_held_offset.cpp'), '-o', str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    main()
