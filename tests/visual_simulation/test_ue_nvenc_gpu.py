"""Opt-in Linux interop test. No Unreal installation, display server or flight is needed."""

import io
import os
import struct
import subprocess
import time
from fractions import Fraction
from pathlib import Path
from tempfile import TemporaryDirectory

import av
import numpy as np
import pytest

from visual_simulation.inspection_media.rig_video import _parameter_sets
from visual_simulation.ue.StrawberrySim.Source import storage_guard

SIM = Path(__file__).resolve().parents[2] / "visual_simulation"
LIB = SIM / "local/ue-nvenc"
PRIVATE = SIM / "ue/StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private"
HEADER = struct.Struct("<IIII")  # Lens, per-lens sequence, IDR flag and Annex B byte count.


@pytest.fixture
def simulation_storage():
    """Replace conftest's simulated disk with a real lease for the binary and compiler temporaries."""
    assert (LIB / "libFarmNvenc.so").is_file(), "请先运行 bash visual_simulation/ue/nvenc/build.sh"
    with storage_guard.reserve([(LIB, 16_000_000)]), TemporaryDirectory(dir=LIB, prefix="probe.") as folder:
        yield Path(folder)


def _packets(data):
    source = io.BytesIO(data)
    streams = [[], [], []]
    while header := source.read(HEADER.size):
        eye, seq, key, size = HEADER.unpack(header)
        assert eye < len(streams) and seq == len(streams[eye]) and key in (0, 1)
        payload = source.read(size)
        assert len(payload) == size > 0
        _parameter_sets(payload, bool(key))
        streams[eye].append((bool(key), payload))
    assert [len(s) for s in streams] == [120, 60, 60]
    return streams


def _check_picture(frame, eye, seq):
    """Classify black/white stripe centres and primary colours after lossy 4:2:0 compression."""
    assert not frame.is_corrupt and frame.pts == seq
    assert (frame.width, frame.height) == (1920, 1080 if eye else 1200)
    image = frame.to_ndarray(format="bgr24")
    corners = image[[32, 32, -32, -32], [32, -32, 32, -32]]
    # Each channel was either fully off or fully on. This tests routing, not a quality threshold.
    assert (corners > 127).tolist() == [[0, 0, 1], [0, 1, 0], [1, 0, 0], [0, 1, 1]]
    stripe = image[256 + eye * 160, 8::16]
    assert np.flatnonzero((stripe > 127).all(axis=1)).tolist() == [seq]


def _decode(eye, stream, start, stop):
    """Decode a window from its own IDR. The new reader has no previous SPS/PPS or references."""
    assert stream[start][0]
    decoder = av.CodecContext.create("h264", "r")
    expected = start
    for i in range(start, stop + 1):
        packet = None
        if i < stop:
            key, payload = stream[i]
            packet = av.Packet(payload)
            packet.time_base = Fraction(1, 30 if eye else 60)
            packet.pts = packet.dts = i
            packet.is_keyframe = key
        for frame in decoder.decode(packet):
            _check_picture(frame, eye, expected)
            expected += 1
    assert expected == stop


@pytest.mark.integration
@pytest.mark.skipif(os.getenv("VISUAL_SIM_UE_NVENC_TEST") != "1", reason="需要 NVIDIA Vulkan、CUDA 与本机直通库")
def test_vulkan_nvenc_three_lenses(simulation_storage):
    probe = simulation_storage / "ue_nvenc_probe"
    source = Path(__file__).with_name("ue_nvenc_probe.cpp")
    subprocess.run(
        ["g++", "-O2", "-std=c++17", "-I", PRIVATE, source, "-L", LIB, f"-Wl,-rpath,{LIB}",
         "-lFarmNvenc", "-lvulkan", "-o", probe],
        env=dict(os.environ, TMPDIR=str(simulation_storage)), check=True,
    )
    start = time.perf_counter()
    result = subprocess.run([probe], capture_output=True)
    elapsed = time.perf_counter() - start
    log = result.stderr.decode(errors="replace")
    assert result.returncode == 0, log
    print(f"{log.rstrip()}\nProbe including opening and closing all lenses {elapsed:.3f} s")
    for eye, stream in enumerate(_packets(result.stdout)):
        split = 24 if eye else 48
        _decode(eye, stream, 0, split)
        _decode(eye, stream, split, len(stream))
