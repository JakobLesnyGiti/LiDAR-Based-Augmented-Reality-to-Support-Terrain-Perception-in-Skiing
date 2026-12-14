# Python port of the original C# parser for Livox LREC recordings and !!!changed timestamp to that of payload!!!
# Source reference: https://vapor.cg.tuwien.ac.at/index.php/apps/files/files/2553965?dir=/Lidar/2026_02_28_Petzen&editing=false&openfile=true

# ------------------------------------------------------------------
# IMPORTS
# ------------------------------------------------------------------
from __future__ import annotations
import struct

from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import BinaryIO, Iterator


class LivRecChannel(IntEnum):
    """Logical channel identifiers used in the LREC container."""
    POINT = 0
    IMU = 1
    INFO = 2
    INFO_CHANGE = 3


class LivoxMid360DataType(IntEnum):
    """Payload type identifiers for Livox Mid-360 packets."""
    IMU = 0
    CARTESIAN32 = 1
    CARTESIAN16 = 2
    SPHERICAL = 3


@dataclass(slots=True)
class FileHeader:
    """Top-level file header of the LREC recording."""
    magic: int
    version: int
    header_size: int
    session_start_system_ns: int
    session_start_steady_ns: int


@dataclass(slots=True)
class RecordHeader:
    """Per-record envelope preceding each channel payload."""
    host_rx_system_ns: int
    host_rx_steady_ns: int
    sensor_ts_ns: int
    payload_len: int
    channel: int
    time_type: int
    data_type: int
    reserved: int


@dataclass(slots=True)
class LivoxMid360PayloadHeader:
    """Livox Mid-360 packet header embedded inside the record payload."""
    version: int
    length: int
    time_interval_0p1us: int
    dot_num: int
    udp_cnt: int
    frame_cnt: int
    data_type: int
    time_type: int
    crc32: int
    timestamp_ns: int


@dataclass(slots=True)
class ImuSample:
    """Raw IMU sample as encoded in the Livox payload."""
    gyro_x: float   # rad/s 
    gyro_y: float   # rad/s 
    gyro_z: float   # rad/s 
    acc_x_g: float  # g 
    acc_y_g: float  # g 
    acc_z_g: float  # g


@dataclass(slots=True)
class InertialEntry:
    """Normalized inertial sample exposed by the iterator."""
    timestamp: int
    gyro: tuple[float, float, float]
    acceleration: tuple[float, float, float]


@dataclass(slots=True)
class TimedPoint:
    """Single 3D point with per-point timestamp and auxiliary attributes."""
    timestamp: int
    point_xyz_m: tuple[float, float, float]
    reflectivity: int
    tag: int


# Standard gravity used to convert acceleration from g to m/s².
G_TO_MPS2 = 9.80665

# Magic value for the LREC file signature ("LREC" in little-endian form).
LREC_MAGIC = 0x4345524C

def read_exact(stream: BinaryIO, n: int) -> bytes:
    """Read exactly n bytes or raise on premature end-of-file."""
    data = stream.read(n)
    if len(data) != n:
        raise EOFError(f"Expected {n} bytes, got {len(data)}")
    return data


def try_read_exact(stream: BinaryIO, n: int) -> bytes | None:
    """Attempt to read exactly n bytes, returning None on short read."""
    data = stream.read(n)
    if len(data) != n:
        return None
    return data


def read_file_header(stream: BinaryIO):
    """Parse the fixed-size LREC file header."""
    b = read_exact(stream, 24)
    magic, version, header_size, sys_ns, steady_ns = struct.unpack("<IHHQQ", b)
    return FileHeader(
        magic=magic,
        version=version,
        header_size=header_size,
        session_start_system_ns=sys_ns,
        session_start_steady_ns=steady_ns,
    )


def try_read_record_header(stream: BinaryIO) -> RecordHeader | None:
    """Parse the next record header, or return None at end-of-file."""
    b = try_read_exact(stream, 32)
    if b is None:
        return None

    host_rx_system_ns, host_rx_steady_ns, sensor_ts_ns, payload_len, channel, time_type, data_type, reserved = struct.unpack(
        "<QQQIBBBB", b
    )

    return RecordHeader(
        host_rx_system_ns=host_rx_system_ns,
        host_rx_steady_ns=host_rx_steady_ns,
        sensor_ts_ns=sensor_ts_ns,
        payload_len=payload_len,
        channel=channel,
        time_type=time_type,
        data_type=data_type,
        reserved=reserved,
    )


def try_read_payload_header(packet: bytes) -> LivoxMid360PayloadHeader | None:
    """
    Parse the embedded Livox payload header.

    Returns None if the packet is too short or if the declared packet length
    does not match the actual payload size.
    """
    if len(packet) < 36:
        return None

    version = packet[0]
    length = struct.unpack_from("<H", packet, 1)[0]
    time_interval_0p1us = struct.unpack_from("<H", packet, 3)[0]
    dot_num = struct.unpack_from("<H", packet, 5)[0]
    udp_cnt = struct.unpack_from("<H", packet, 7)[0]
    frame_cnt = packet[9]
    data_type = packet[10]
    time_type = packet[11]
    crc32 = struct.unpack_from("<I", packet, 24)[0]
    timestamp_ns = struct.unpack_from("<Q", packet, 28)[0]

    if length != len(packet):
        return None

    return LivoxMid360PayloadHeader(
        version=version,
        length=length,
        time_interval_0p1us=time_interval_0p1us,
        dot_num=dot_num,
        udp_cnt=udp_cnt,
        frame_cnt=frame_cnt,
        data_type=data_type,
        time_type=time_type,
        crc32=crc32,
        timestamp_ns=timestamp_ns,
    )


def try_parse_imu(payload: bytes) -> tuple[LivoxMid360PayloadHeader, ImuSample] | None:
    """Parse an IMU payload if the embedded type matches."""
    header = try_read_payload_header(payload)
    if header is None:
        return None
    if header.data_type != LivoxMid360DataType.IMU:
        return None
    if len(payload) < 60:
        return None

    gyro_x, gyro_y, gyro_z, acc_x, acc_y, acc_z = struct.unpack_from("<ffffff", payload, 36)

    return header, ImuSample(
        gyro_x=gyro_x,
        gyro_y=gyro_y,
        gyro_z=gyro_z,
        acc_x_g=acc_x,
        acc_y_g=acc_y,
        acc_z_g=acc_z,
    )


def try_parse_cartesian32(payload: bytes) -> tuple[LivoxMid360PayloadHeader, list[tuple[int, int, int, int, int]]] | None:
    """Parse a Cartesian point packet with 32-bit integer coordinates."""
    header = try_read_payload_header(payload)
    if header is None:
        return None
    if header.data_type != LivoxMid360DataType.CARTESIAN32:
        return None

    n = header.dot_num
    expected = 36 + n * 14
    if len(payload) < expected:
        return None

    points: list[tuple[int, int, int, int, int]] = []
    off = 36
    for _ in range(n):
        x, y, z, refl, tag = struct.unpack_from("<iiiBB", payload, off)
        points.append((x, y, z, refl, tag))
        off += 14

    return header, points


def try_parse_cartesian16(payload: bytes) -> tuple[LivoxMid360PayloadHeader, list[tuple[int, int, int, int, int]]] | None:
    """Parse a Cartesian point packet with 16-bit integer coordinates."""
    header = try_read_payload_header(payload)
    if header is None:
        return None
    if header.data_type != LivoxMid360DataType.CARTESIAN16:
        return None

    n = header.dot_num
    expected = 36 + n * 8
    if len(payload) < expected:
        return None

    points: list[tuple[int, int, int, int, int]] = []
    off = 36
    for _ in range(n):
        x, y, z, refl, tag = struct.unpack_from("<hhhBB", payload, off)
        points.append((x, y, z, refl, tag))
        off += 8

    return header, points


def iter_raw_file_entries(raw_file: Path):
    """
    Iterate over normalized entries contained in an LREC file:

    [LREC HEADER]

    RECORD (one UDP )
    ├─ RecordHeader
    └─ Payload

    RECORD
    ├─ RecordHeader
    └─ Payload

    returns Iter over IMU and point tuples 
    ("imu", InertialEntry)
    ("point", TimedPoint)

    """
    raw_file = Path(raw_file)

    with open(raw_file, "rb") as f:
        file_header = read_file_header(f)
        if file_header.magic != LREC_MAGIC:
            raise ValueError(f"{raw_file.name}: Unexpected magic 0x{file_header.magic:08X}")

        while True:
            # read record header / UDP package
            record_header = try_read_record_header(f)
            if record_header is None:
                break

            # read payload
            payload = f.read(record_header.payload_len)
            if len(payload) != record_header.payload_len:
                break

            #  interpret payload
            if record_header.channel == LivRecChannel.IMU:
                parsed = try_parse_imu(payload)
                if parsed is None:
                    continue

                imu_header, imu = parsed
                imu_timestamp = (
                    int(imu_header.timestamp_ns)
                )

                yield (
                    "imu",
                    InertialEntry(
                        timestamp=imu_timestamp,
                        gyro=(imu.gyro_x, imu.gyro_y, imu.gyro_z),
                        acceleration=(
                            imu.acc_x_g * G_TO_MPS2,
                            imu.acc_y_g * G_TO_MPS2,
                            imu.acc_z_g * G_TO_MPS2,
                        ),
                    ),
                )

            elif record_header.channel == LivRecChannel.POINT:
                if record_header.data_type == LivoxMid360DataType.CARTESIAN32:
                    parsed = try_parse_cartesian32(payload)
                    if parsed is None:
                        continue

                    point_header, points = parsed
                    if not points:
                        continue

                    # The per-point timestamp interpolation is intentionally kept
                    # identical to the previously validated implementation.
                    dt_ns = point_header.time_interval_0p1us * 100
                    denom = max(len(points) - 1, 1)

                    for i, (x_mm, y_mm, z_mm, refl, tag) in enumerate(points):
                        point_ts = point_header.timestamp_ns + int((dt_ns * i) / denom)
                        yield (
                            "point",
                            TimedPoint(
                                timestamp=int(point_ts),
                                point_xyz_m=(x_mm * 1e-3, y_mm * 1e-3, z_mm * 1e-3),
                                reflectivity=int(refl),
                                tag=int(tag),
                            ),
                        )

                elif record_header.data_type == LivoxMid360DataType.CARTESIAN16:
                    parsed = try_parse_cartesian16(payload)
                    if parsed is None:
                        continue

                    point_header, points = parsed
                    if not points:
                        continue

                    # Same interpolation strategy as above, preserved for
                    # behavioral consistency with the established parser output.
                    dt_ns = point_header.time_interval_0p1us * 100
                    denom = max(len(points) - 1, 1)

                    for i, (x_10mm, y_10mm, z_10mm, refl, tag) in enumerate(points):
                        point_ts = point_header.timestamp_ns + int((dt_ns * i) / denom)
                        yield (
                            "point",
                            TimedPoint(
                                timestamp=int(point_ts),
                                point_xyz_m=(x_10mm * 1e-2, y_10mm * 1e-2, z_10mm * 1e-2),
                                reflectivity=int(refl),
                                tag=int(tag),
                            ),
                        )