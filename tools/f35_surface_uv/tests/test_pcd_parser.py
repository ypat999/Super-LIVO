from pathlib import Path
import struct

import numpy as np

from f35_surface_uv.io_pcd import read_pcd


def write_test_pcd(path: Path, trailing: bytes = b"") -> None:
    # Deliberately put rgb before xyz and use the same padding layout as F35.
    header = (
        "# .PCD v0.7\nVERSION 0.7\nFIELDS rgb x y z _\n"
        "SIZE 4 4 4 4 1\nTYPE F F F F U\nCOUNT 1 1 1 1 4\n"
        "WIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA binary\n"
    ).encode("ascii")
    records = bytearray()
    for x, y, z, rgb in [(1.0, 2.0, 3.0, 0x112233), (4.0, 5.0, 6.0, 0xAABBCC)]:
        records.extend(struct.pack("<ffff", struct.unpack("<f", struct.pack("<I", rgb))[0], x, y, z))
        records.extend(b"\0\0\0\0")
    path.write_bytes(header + records + trailing)


def test_parse_rgb_bitcast_stride_and_trailing(tmp_path):
    path = tmp_path / "sample.pcd"
    write_test_pcd(path, b"\0" * 17)
    pcd = read_pcd(path)
    assert pcd.records.dtype.itemsize == 20
    assert pcd.trailing_bytes == 17
    assert pcd.trailing_all_zero
    np.testing.assert_allclose(pcd.xyz, [[1, 2, 3], [4, 5, 6]])
    np.testing.assert_array_equal(pcd.rgb, [[0x11, 0x22, 0x33], [0xAA, 0xBB, 0xCC]])


def test_nonzero_trailing_is_not_silently_ignored(tmp_path):
    path = tmp_path / "sample.pcd"
    write_test_pcd(path, b"\0\1\0")
    pcd = read_pcd(path)
    assert pcd.trailing_bytes == 3
    assert not pcd.trailing_all_zero
