"""cmp10a_protocol_test.cpp (gtest): cmp10a_imu_hardware's protocol.hpp, the C++ driver's parser and axis map, on
bytes captured from the module. Built here with g++ (the header needs only the standard library); skipped
without g++ or gtest (apt install g++ libgtest-dev)."""
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
INCLUDE = os.path.join(HERE, '..', 'robot_image', 'hardware', 'sensors', 'cmp10a_imu_hardware', 'include')


def test_protocol_gtest(tmp_path):
    if not shutil.which('g++') or not os.path.exists('/usr/include/gtest/gtest.h'):
        pytest.skip('needs g++ and gtest (apt install g++ libgtest-dev)')
    exe = str(tmp_path / 'cmp10a_protocol_test')
    build = subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-I', INCLUDE,
                            os.path.join(HERE, 'cmp10a_protocol_test.cpp'), '-o', exe,
                            '-lgtest', '-lgtest_main', '-pthread'], capture_output=True, text=True)
    assert build.returncode == 0, build.stderr
    run = subprocess.run([exe], capture_output=True, text=True)
    assert run.returncode == 0, run.stdout[-3000:]
