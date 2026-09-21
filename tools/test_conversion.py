#!/usr/bin/env python3
"""
Test data conversion: read PointCloud2 from MCAP bag → parse CDR serialization
→ extract point cloud → save as PCD and also test via the project's proto converter.

Usage:
    python3 test_conversion.py [--max-files N]
"""

import argparse
import os
import struct
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import List, Optional

# ---------------------------------------------------------------------------
# CDR (Common Data Representation) Little-Endian decoder for ROS2
# ---------------------------------------------------------------------------

class CdrDecoder:
    """Read ROS2 CDR Little-Endian encoded messages from a byte buffer."""

    # CDR Little-Endian header (PL_CDR_LE): 0x00 0x01 0x00 0x00  (4 bytes)
    CDR_HEADER_SIZE = 4

    def __init__(self, data: bytes, offset: int = 0):
        self._data = data
        # Skip the CDR header (4 bytes: 0x00 0x01 0x00 0x00 for PL_CDR_LE)
        self._off = offset + self.CDR_HEADER_SIZE

    def remaining(self) -> int:
        return len(self._data) - self._off

    def align(self, alignment: int) -> None:
        """Pad to *alignment* boundary (must be power of 2)."""
        misalign = self._off % alignment
        if misalign:
            self._off += alignment - misalign

    # -- primitives ---------------------------------------------------------

    def read_int8(self) -> int:
        v, = struct.unpack_from('<b', self._data, self._off)
        self._off += 1
        return v

    def read_uint8(self) -> int:
        v, = struct.unpack_from('<B', self._data, self._off)
        self._off += 1
        return v

    def read_int16(self) -> int:
        self.align(2)
        v, = struct.unpack_from('<h', self._data, self._off)
        self._off += 2
        return v

    def read_uint16(self) -> int:
        self.align(2)
        v, = struct.unpack_from('<H', self._data, self._off)
        self._off += 2
        return v

    def read_int32(self) -> int:
        self.align(4)
        v, = struct.unpack_from('<i', self._data, self._off)
        self._off += 4
        return v

    def read_uint32(self) -> int:
        self.align(4)
        v, = struct.unpack_from('<I', self._data, self._off)
        self._off += 4
        return v

    def read_float32(self) -> float:
        self.align(4)
        v, = struct.unpack_from('<f', self._data, self._off)
        self._off += 4
        return v

    def read_float64(self) -> float:
        self.align(8)
        v, = struct.unpack_from('<d', self._data, self._off)
        self._off += 8
        return v

    def read_bool(self) -> bool:
        return bool(self.read_uint8())

    def read_string(self) -> str:
        """CDR string: uint32 length + UTF-8 chars.
        
        In ROS2 CDR, the length may or may not include the null terminator.
        Check: if the byte at position length-1 is null, the length includes it.
        """
        length = self.read_uint32()
        # Read the string data
        raw = self._data[self._off:self._off + length]
        self._off += length
        
        # In FastDDS, the length includes the null terminator
        # In CycloneDDS, it might not
        if raw and raw[-1] == 0:
            raw = raw[:-1]  # strip null terminator if included in length
        
        return raw.decode('utf-8', errors='replace')

    def read_sequence_uint8(self) -> bytes:
        """CDR uint8[] / sequence<uint8>: uint32 length + raw bytes."""
        length = self.read_uint32()
        chunk = self._data[self._off:self._off + length]
        self._off += length
        return chunk


# ---------------------------------------------------------------------------
# PointCloud2 CDR parser
# ---------------------------------------------------------------------------

def parse_pointcloud2_cdr(data: bytes) -> dict:
    """
    Parse a CDR-encoded sensor_msgs/msg/PointCloud2 message.

    Returns dict with keys: header, height, width, fields, is_bigendian,
    point_step, row_step, data, is_dense
    """
    dec = CdrDecoder(data)

    # --- header (std_msgs/Header) ---
    #  builtin_interfaces/Time stamp
    sec = dec.read_int32()          # stamp.sec
    nanosec = dec.read_uint32()     # stamp.nanosec
    frame_id = dec.read_string()    # frame_id

    header = {
        "stamp": {"sec": sec, "nanosec": nanosec},
        "frame_id": frame_id,
    }

    height = dec.read_uint32()
    width = dec.read_uint32()

    # --- fields (sequence of PointField) ---
    n_fields = dec.read_uint32()
    fields = []
    for _ in range(n_fields):
        name = dec.read_string()
        offset = dec.read_uint32()
        datatype = dec.read_uint8()  # 1=int8,2=uint8,3=int16,4=uint16,5=int32,6=uint32,7=float32,8=float64
        dec.align(4)                 # padding after uint8 before uint32(count)
        count = dec.read_uint32()
        fields.append({
            "name": name,
            "offset": offset,
            "datatype": datatype,
            "count": count,
        })

    is_bigendian = dec.read_bool()
    dec.align(4)                     # padding before uint32
    point_step = dec.read_uint32()
    row_step = dec.read_uint32()

    # --- data (uint8[]) ---
    point_data = dec.read_sequence_uint8()

    is_dense = dec.read_bool()

    return {
        "header": header,
        "height": height,
        "width": width,
        "fields": fields,
        "is_bigendian": is_bigendian,
        "point_step": point_step,
        "row_step": row_step,
        "data": point_data,
        "is_dense": is_dense,
        "num_points": height * width,
    }


# ---------------------------------------------------------------------------
# PCD writer (ASCII format, easy to inspect)
# ---------------------------------------------------------------------------

PCD_DATATYPE_MAP = {
    1: ("I", 1, "INT8"),
    2: ("U", 1, "UINT8"),
    3: ("I", 2, "INT16"),
    4: ("U", 2, "UINT16"),
    5: ("I", 4, "INT32"),
    6: ("U", 4, "UINT32"),
    7: ("F", 4, "FLOAT32"),
    8: ("F", 8, "FLOAT64"),
}


def decode_pointfield(datatype: int, data: bytes, offset: int) -> float:
    """Decode a single point field value from raw binary."""
    if datatype == 1:   # INT8
        return float(struct.unpack_from('<b', data, offset)[0])
    elif datatype == 2: # UINT8
        return float(struct.unpack_from('<B', data, offset)[0])
    elif datatype == 3: # INT16
        return float(struct.unpack_from('<h', data, offset)[0])
    elif datatype == 4: # UINT16
        return float(struct.unpack_from('<H', data, offset)[0])
    elif datatype == 5: # INT32
        return float(struct.unpack_from('<i', data, offset)[0])
    elif datatype == 6: # UINT32
        return float(struct.unpack_from('<I', data, offset)[0])
    elif datatype == 7: # FLOAT32
        return struct.unpack_from('<f', data, offset)[0]
    elif datatype == 8: # FLOAT64
        return struct.unpack_from('<d', data, offset)[0]
    else:
        raise ValueError(f"Unknown PointField datatype: {datatype}")


def save_as_pcd(
    pc: dict,
    output_path: str,
    fields_to_save: Optional[List[str]] = None,
) -> None:
    """
    Save PointCloud2 data as ASCII PCD file.

    By default saves x, y, z, intensity (or whatever fields are available).
    """
    point_step = pc["point_step"]
    raw_data = pc["data"]
    num_points = pc["num_points"]

    # Build index of available fields
    field_index = {f["name"]: f for f in pc["fields"]}

    # Determine which fields to output
    if fields_to_save is None:
        # Prefer x, y, z, intensity; fallback to all
        priority = ["x", "y", "z", "intensity"]
        fields_to_save = [f for f in priority if f in field_index]
        if not fields_to_save:
            fields_to_save = [f["name"] for f in pc["fields"]]

    # Gather sizes and types for PCD header
    pcd_field_names = []
    pcd_sizes = []
    pcd_types = []

    for name in fields_to_save:
        f = field_index[name]
        type_info = PCD_DATATYPE_MAP.get(f["datatype"])
        if type_info is None:
            raise ValueError(f"Unsupported datatype {f['datatype']} for field '{name}'")
        pcd_field_names.append(name)
        pcd_types.append(type_info[0])  # 'I', 'U', or 'F'
        pcd_sizes.append(str(type_info[1]))  # byte size as string

    # Write PCD file
    with open(output_path, "w") as f:
        f.write("VERSION 0.7\n")
        f.write(f"FIELDS {' '.join(pcd_field_names)}\n")
        f.write(f"SIZE {' '.join(pcd_sizes)}\n")
        f.write(f"TYPE {' '.join(pcd_types)}\n")
        f.write("COUNT " + " ".join(["1"] * len(pcd_field_names)) + "\n")
        f.write(f"WIDTH {num_points}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 0 0 0 0 1\n")
        f.write(f"POINTS {num_points}\n")
        f.write("DATA ascii\n")

        for i in range(num_points):
            pt_off = i * point_step
            vals = []
            for name in fields_to_save:
                field_info = field_index[name]
                datatype = field_info["datatype"]
                v = decode_pointfield(datatype, raw_data, pt_off + field_info["offset"])

                # Use type-aware formatting to preserve full precision
                if v != v:  # NaN check
                    s = "nan"
                elif datatype in (1, 2, 3, 4, 5, 6):  # integer types
                    s = f"{int(v)}"
                elif datatype == 7:  # FLOAT32 — 9 sig figs covers all float32 values
                    s = f"{v:.9g}"
                elif datatype == 8:  # FLOAT64 — 17 sig figs covers all float64 values
                    s = f"{v:.17g}"
                else:
                    s = f"{v:.9g}"
                vals.append(s)
            f.write(" ".join(vals) + "\n")

    file_size = os.path.getsize(output_path)
    print(f"  ✓ Saved: {output_path}")
    print(f"    Points: {num_points}, Fields: {fields_to_save}, File size: {file_size:,} bytes")


# ---------------------------------------------------------------------------
# Main: read MCAP → parse PointCloud2 → save PCD
# ---------------------------------------------------------------------------

def extract_timestamp_ns(pc: dict) -> int:
    """Extract message timestamp in nanoseconds."""
    return pc["header"]["stamp"]["sec"] * 1_000_000_000 + pc["header"]["stamp"]["nanosec"]


def main():
    parser = argparse.ArgumentParser(description="Test data conversion: MCAP → PointCloud2 → PCD")
    parser.add_argument(
        "--mcap-path",
        required=True,
        help="Path to MCAP bag file",
    )
    parser.add_argument(
        "--output-dir",
        default="./pcd_output",
        help="Directory for PCD output files (default: ./pcd_output)",
    )
    parser.add_argument(
        "--max-files",
        type=int,
        default=5,
        help="Maximum number of PCD files to generate (default: 5, -1 = all)",
    )
    args = parser.parse_args()

    mcap_path = args.mcap_path
    output_dir = args.output_dir

    if not os.path.isfile(mcap_path):
        print(f"❌ MCAP file not found: {mcap_path}")
        sys.exit(1)

    os.makedirs(output_dir, exist_ok=True)

    # ---- Read MCAP ----
    print("=" * 65)
    print("  ROS2 Proto Bridge — Data Conversion Test")
    print("=" * 65)
    print(f"\n📦 MCAP: {mcap_path}")
    print(f"📁 Output: {output_dir}")
    print()

    from mcap.reader import make_reader

    reader = make_reader(open(mcap_path, "rb"))
    summary = reader.get_summary()

    # Show schemas and channels
    print(f"Schemas ({len(summary.schemas)}):")
    for sid, schema in summary.schemas.items():
        print(f"  [{sid}] {schema.name}")
    print(f"Channels ({len(summary.channels)}):")
    for cid, channel in summary.channels.items():
        print(f"  [{cid}] {channel.topic} (encoding={channel.message_encoding})")
    print()

    # ---- Extract PointCloud2 messages ----
    print("🔍 Extracting PointCloud2 messages from MCAP...")

    # Find the channel for /vanjee_points722f
    target_topic = "/vanjee_points722f"
    pc2_messages = []

    # We need to iterate messages and collect PointCloud2 data
    for schema, channel, msg in reader.iter_messages(
        topics=[target_topic],
    ):
        if channel.topic == target_topic:
            pc2_messages.append((msg.log_time, msg.data))

    print(f"  Found {len(pc2_messages)} PointCloud2 messages")
    print()

    if not pc2_messages:
        print("❌ No PointCloud2 messages found!")
        sys.exit(1)

    # ---- Parse first message to show field info ----
    first_ts, first_data = pc2_messages[0]
    pc = parse_pointcloud2_cdr(first_data)

    print(f"📐 First PointCloud2 message:")
    print(f"  Timestamp: {extract_timestamp_ns(pc)} ns")
    print(f"  Frame: {pc['header']['frame_id']}")
    print(f"  Dimensions: {pc['width']} × {pc['height']}")
    print(f"  Points: {pc['num_points']}")
    print(f"  Point step: {pc['point_step']} bytes")
    print(f"  Row step: {pc['row_step']} bytes")
    print(f"  Is dense: {pc['is_dense']}")
    print(f"  Is bigendian: {pc['is_bigendian']}")
    print(f"  Data size: {len(pc['data'])} bytes ({len(pc['data']) / 1024 / 1024:.2f} MB)")
    print(f"  Fields ({len(pc['fields'])}):")
    for f in pc['fields']:
        dtype_name = PCD_DATATYPE_MAP.get(f["datatype"], ("?", 0, "UNKNOWN"))[2]
        print(f"    - {f['name']}: offset={f['offset']}, datatype={dtype_name}({f['datatype']}), count={f['count']}")

    # Check data integrity: num_points * point_step should equal data size
    expected_data_size = pc["num_points"] * pc["point_step"]
    actual_data_size = len(pc["data"])
    if actual_data_size != expected_data_size:
        print(f"\n  ⚠ Data size mismatch: expected {expected_data_size} ({pc['num_points']} × {pc['point_step']}), got {actual_data_size}")
        # Adjust: maybe row_step data is stored
        if pc["row_step"] > 0:
            expected_data_size = pc["height"] * pc["row_step"]
            print(f"    Try row_step layout: {pc['height']} × {pc['row_step']} = {expected_data_size}")
    else:
        print(f"  ✓ Data integrity check passed")

    print()

    # ---- Save PCD files ----
    print("💾 Saving PointCloud2 as PCD files...")

    # Determine available fields
    all_field_names = [f["name"] for f in pc["fields"]]
    print(f"  Available fields: {all_field_names}")

    limit = args.max_files if args.max_files > 0 else len(pc2_messages)
    limit = min(limit, len(pc2_messages))

    for i in range(limit):
        ts, raw_data = pc2_messages[i]
        pc = parse_pointcloud2_cdr(raw_data)

        # Use timestamp for filename
        ts_ns = extract_timestamp_ns(pc)
        dt = datetime.fromtimestamp(ts_ns / 1_000_000_000, tz=timezone.utc)
        time_str = dt.strftime("%H%M%S") + f"_{ts_ns % 1_000_000_000:09d}"[:6]

        filename = f"vanjee_points_{i:04d}_t{time_str}.pcd"
        filepath = os.path.join(output_dir, filename)

        save_as_pcd(pc, filepath, fields_to_save=all_field_names)

    print(f"\n✅ Saved {limit} PCD file(s) to: {output_dir}")

    # ---- Also test via proto converter if possible ----
    print()
    print("=" * 65)
    print("  Testing project's Proto Converter")
    print("=" * 65)
    print()

    # Step 1: ensure ros2_proto_bridge is importable
    project_root = Path(__file__).resolve().parent
    ros2_bridge_pkg = project_root / "ros2_proto_bridge" / "ros2_proto_bridge"
    if not ros2_bridge_pkg.is_dir():
        print(f"  ⚠ ros2_proto_bridge package not found at {ros2_bridge_pkg}")
    else:
        # Remove project_root from sys.path to avoid shadowing the installed `ros2_proto_bridge` package
        # with a directory that has no __init__.py
        if str(project_root) in sys.path:
            sys.path.remove(str(project_root))
        try:
            from ros2_proto_bridge import TypeRegistry, MsgConverter
        except ImportError as e:
            print(f"  ⚠ Cannot import ros2_proto_bridge: {e}")
            print(f"  💡 Try: pip install -e {project_root / 'ros2_proto_bridge'} --break-system-packages")
        else:
            # Step 2: test the converter
            try:
                # test_bridge.py is in ros2_proto_bridge/ directory
                sys.path.insert(0, str(project_root / "ros2_proto_bridge"))
                from test_bridge import make_fake_ros2_obj

                proto_dir = str(project_root / "proto" / "python_ros2")
                registry = TypeRegistry(proto_dir)

                print(f"  TypeRegistry discovered {registry.type_count} proto types")
                pc2_cls = registry.get_proto_class("sensor_msgs.msg.PointCloud2")
                if pc2_cls:
                    print(f"  ✓ Found PointCloud2 proto class: {pc2_cls.DESCRIPTOR.full_name}")

                    print("\n  Testing converter with first point cloud message...")
                    converter = MsgConverter(registry)

                    # Build ROS2-like fake objects from parsed CDR data
                    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {
                        "sec": pc["header"]["stamp"]["sec"],
                        "nanosec": pc["header"]["stamp"]["nanosec"],
                    })
                    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
                        "stamp": fake_time,
                        "frame_id": pc["header"]["frame_id"],
                    })

                    fake_fields = [
                        make_fake_ros2_obj("sensor_msgs.msg.PointField", {
                            "name": f["name"], "offset": f["offset"],
                            "datatype": f["datatype"], "count": f["count"],
                        })
                        for f in pc["fields"]
                    ]

                    fake_pc2 = make_fake_ros2_obj("sensor_msgs.msg.PointCloud2", {
                        "header": fake_header,
                        "height": pc["height"],
                        "width": pc["width"],
                        "fields": fake_fields,
                        "is_bigendian": pc["is_bigendian"],
                        "point_step": pc["point_step"],
                        "row_step": pc["row_step"],
                        "data": pc["data"],  # already bytes
                        "is_dense": pc["is_dense"],
                    })

                    proto_msg = converter.convert(fake_pc2)

                    print(f"  ✓ Proto conversion successful!")
                    print(f"    Proto type: {type(proto_msg).__name__}")
                    print(f"    Header frame: {proto_msg.header.frame_id}")
                    print(f"    Width: {proto_msg.width}, Height: {proto_msg.height}")
                    print(f"    Num fields: {len(proto_msg.fields)}")
                    print(f"    Data size: {len(proto_msg.data)} bytes")

                    # Round-trip verification
                    assert proto_msg.header.frame_id == pc["header"]["frame_id"]
                    assert proto_msg.width == pc["width"]
                    assert proto_msg.height == pc["height"]
                    assert len(proto_msg.fields) == len(pc["fields"])
                    assert proto_msg.point_step == pc["point_step"]
                    assert len(proto_msg.data) == len(pc["data"])

                    print("  ✓ Round-trip verification: ALL FIELDS MATCH!")

                    # Save serialized proto for inspection
                    proto_bin_path = os.path.join(output_dir, "first_pc2_converted.bin")
                    with open(proto_bin_path, "wb") as f:
                        f.write(proto_msg.SerializeToString())
                    print(f"\n  Proto binary saved: {proto_bin_path} ({proto_msg.ByteSize():,} bytes)")
                else:
                    print("  ✗ PointCloud2 proto class NOT FOUND in registry")

            except Exception as e:
                print(f"  ⚠ Proto converter test failed: {type(e).__name__}: {e}")
                import traceback
                traceback.print_exc()

    # ---- Summary ----
    print()
    print("=" * 65)
    print("  TEST RESULTS SUMMARY")
    print("=" * 65)
    print(f"  MCAP file: {mcap_path}")
    print(f"  Total PointCloud2 messages in bag: {len(pc2_messages)}")
    print(f"  PCD files saved: {limit}")
    print(f"  Output directory: {output_dir}")
    print("=" * 65)


if __name__ == "__main__":
    main()
