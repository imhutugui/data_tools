#!/usr/bin/env python3
"""
mcap2pcd — Convert MCAP bag PointCloud2 messages to PCD files

Converts sensor_msgs/msg/PointCloud2 from any MCAP ROS2 bag into
standard ASCII PCD files with full float32/float64 precision preservation.

Usage:
  # Single file
  python3 mcap2pcd.py /path/to/bag.mcap

  # Specify output directory and topic
  python3 mcap2pcd.py /path/to/bag.mcap -o ./pcd_output --topic /lidar/points

  # Batch convert all MCAP files in a directory
  python3 mcap2pcd.py /path/to/data/**/*.mcap

  # Convert only first 10 frames
  python3 mcap2pcd.py /path/to/bag.mcap --max-frames 10

  # Show available topics without converting
  python3 mcap2pcd.py /path/to/bag.mcap --list-topics

  # Filter NaN points
  python3 mcap2pcd.py /path/to/bag.mcap --drop-nan
"""

import argparse
import glob
import os
import struct
import sys
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import List, Optional, Tuple


# ============================================================================
# CDR (Common Data Representation) Little-Endian Decoder
# ============================================================================

class CdrDecoder:
    """Read ROS2 CDR Little-Endian encoded messages from a byte buffer."""

    CDR_HEADER_SIZE = 4  # PL_CDR_LE: 0x00 0x01 0x00 0x00

    def __init__(self, data: bytes, offset: int = 0):
        self._data = data
        self._off = offset + self.CDR_HEADER_SIZE

    def remaining(self) -> int:
        return len(self._data) - self._off

    def align(self, alignment: int) -> None:
        misalign = self._off % alignment
        if misalign:
            self._off += alignment - misalign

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
        length = self.read_uint32()
        raw = self._data[self._off:self._off + length]
        self._off += length
        if raw and raw[-1] == 0:
            raw = raw[:-1]
        return raw.decode('utf-8', errors='replace')

    def read_sequence_uint8(self) -> bytes:
        length = self.read_uint32()
        chunk = self._data[self._off:self._off + length]
        self._off += length
        return chunk


# ============================================================================
# PointCloud2 CDR Parser
# ============================================================================

def parse_pointcloud2(data: bytes) -> dict:
    """
    Parse a CDR-encoded sensor_msgs/msg/PointCloud2 message.

    Returns dict with keys:
      header, height, width, fields, is_bigendian,
      point_step, row_step, data, is_dense, num_points
    """
    dec = CdrDecoder(data)
    sec = dec.read_int32()
    nanosec = dec.read_uint32()
    frame_id = dec.read_string()
    header = {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": frame_id}

    height = dec.read_uint32()
    width = dec.read_uint32()

    n_fields = dec.read_uint32()
    fields = []
    for _ in range(n_fields):
        name = dec.read_string()
        offset = dec.read_uint32()
        datatype = dec.read_uint8()
        dec.align(4)
        count = dec.read_uint32()
        fields.append({"name": name, "offset": offset, "datatype": datatype, "count": count})

    is_bigendian = dec.read_bool()
    dec.align(4)
    point_step = dec.read_uint32()
    row_step = dec.read_uint32()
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


# ============================================================================
# Point Cloud Decoding
# ============================================================================

_DATATYPE_NAMES = {
    1: "INT8", 2: "UINT8", 3: "INT16", 4: "UINT16",
    5: "INT32", 6: "UINT32", 7: "FLOAT32", 8: "FLOAT64",
}

_DATATYPE_SIZES = {
    1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8,
}


def decode_point_value(datatype: int, data: bytes, offset: int) -> float:
    """Decode a single point field value from raw binary."""
    if datatype == 1:
        return float(struct.unpack_from('<b', data, offset)[0])
    elif datatype == 2:
        return float(struct.unpack_from('<B', data, offset)[0])
    elif datatype == 3:
        return float(struct.unpack_from('<h', data, offset)[0])
    elif datatype == 4:
        return float(struct.unpack_from('<H', data, offset)[0])
    elif datatype == 5:
        return float(struct.unpack_from('<i', data, offset)[0])
    elif datatype == 6:
        return float(struct.unpack_from('<I', data, offset)[0])
    elif datatype == 7:
        return struct.unpack_from('<f', data, offset)[0]
    elif datatype == 8:
        return struct.unpack_from('<d', data, offset)[0]
    else:
        raise ValueError(f"Unknown datatype: {datatype}")


def format_pcd_value(v: float, datatype: int) -> str:
    """Format a point field value for PCD ASCII output with full precision."""
    if v != v:  # NaN
        return "nan"
    if datatype in (1, 2, 3, 4, 5, 6):  # integer types
        return f"{int(v)}"
    elif datatype == 7:  # FLOAT32
        return f"{v:.9g}"
    elif datatype == 8:  # FLOAT64
        return f"{v:.17g}"
    else:
        return f"{v:.9g}"


def extract_point_values(pc: dict, fields_to_extract: Optional[List[str]] = None
                         ) -> Tuple[List[str], List[List[str]]]:
    """
    Extract point values from a parsed PointCloud2 message.

    Returns (field_names, rows) where each row is a list of formatted value strings.
    """
    point_step = pc["point_step"]
    raw_data = pc["data"]
    num_points = pc["num_points"]
    field_index = {f["name"]: f for f in pc["fields"]}

    if fields_to_extract is None:
        fields_to_extract = [f["name"] for f in pc["fields"]]

    header = []
    pcd_sizes = []
    pcd_types = []
    seen_intensity = False

    for name in fields_to_extract:
        f = field_index[name]
        dtype = f["datatype"]
        header.append(name)
        pcd_sizes.append(str(_DATATYPE_SIZES.get(dtype, 4)))
        type_char = "I" if dtype in (1, 3, 5) else ("U" if dtype in (2, 4, 6) else "F")
        pcd_types.append(type_char)

    rows = []
    for i in range(num_points):
        pt_off = i * point_step
        vals = []
        for name in fields_to_extract:
            f = field_index[name]
            v = decode_point_value(f["datatype"], raw_data, pt_off + f["offset"])
            vals.append(format_pcd_value(v, f["datatype"]))
        rows.append(vals)

    return header, rows, pcd_sizes, pcd_types


# ============================================================================
# PCD Writer
# ============================================================================

_PCD_HEADER_TMPL = \
    "VERSION 0.7\n" \
    "FIELDS {fields}\n" \
    "SIZE {sizes}\n" \
    "TYPE {types}\n" \
    "COUNT {count}\n" \
    "WIDTH {width}\n" \
    "HEIGHT 1\n" \
    "VIEWPOINT 0 0 0 0 0 0 0 1\n" \
    "POINTS {points}\n" \
    "DATA {data_format}\n"


def _pcd_header_text(header: List[str], sizes: List[str], types: List[str],
                     num_points: int, data_format: str = "ascii") -> str:
    """Build the PCD header section as text."""
    return _PCD_HEADER_TMPL.format(
        fields=" ".join(header),
        sizes=" ".join(sizes),
        types=" ".join(types),
        count=" ".join(["1"] * len(header)),
        width=num_points,
        points=num_points,
        data_format=data_format,
    )


def write_pcd_ascii(output_path: str, header: List[str], sizes: List[str],
                    types: List[str], rows: List[List[str]]) -> None:
    """Write point cloud data as ASCII PCD file."""
    num_points = len(rows)
    with open(output_path, "w") as f:
        f.write(_pcd_header_text(header, sizes, types, num_points, "ascii"))
        for row in rows:
            f.write(" ".join(row) + "\n")


def _serialize_binary_fields(fields: List[dict], selected_fields: List[str],
                              raw_data: bytes, point_step: int,
                              start_offset: int) -> bytes:
    """
    Pack one point's worth of binary field data.

    Returns packed bytes in the order specified by *selected_fields*.
    """
    field_index = {f["name"]: f for f in fields}
    parts = []
    for name in selected_fields:
        f = field_index[name]
        off = start_offset + f["offset"]
        dtype = f["datatype"]
        if dtype in (1, 2):  # INT8, UINT8 — 1 byte each
            parts.append(raw_data[off:off+1])
        elif dtype == 3:  # INT16
            parts.append(raw_data[off:off+2])
        elif dtype == 4:  # UINT16
            parts.append(raw_data[off:off+2])
        elif dtype == 5:  # INT32
            parts.append(raw_data[off:off+4])
        elif dtype == 6:  # UINT32
            parts.append(raw_data[off:off+4])
        elif dtype == 7:  # FLOAT32
            parts.append(raw_data[off:off+4])
        elif dtype == 8:  # FLOAT64
            parts.append(raw_data[off:off+8])
        else:
            raise ValueError(f"Unknown datatype: {dtype}")
    return b"".join(parts)


def write_pcd_binary(output_path: str, header: List[str], sizes: List[str],
                     types: List[str], fields_meta: List[dict],
                     selected_fields: List[str], raw_data: bytes,
                     point_step: int, num_points: int) -> None:
    """Write point cloud data as binary PCD file (DATA binary).

    Binary PCD writes the raw point data directly after the text header,
    which is significantly more compact than ASCII and preserves exact
    floating-point bit patterns (including NaN).
    """
    with open(output_path, "wb") as f:
        # Write header as text (encoded to bytes)
        header_text = _pcd_header_text(header, sizes, types, num_points, "binary")
        f.write(header_text.encode('ascii'))

        # Write all points as raw binary
        for i in range(num_points):
            packed = _serialize_binary_fields(
                fields_meta, selected_fields, raw_data, point_step,
                i * point_step
            )
            f.write(packed)


# ============================================================================
# MCAP Reading
# ============================================================================

def get_mcap_topics(mcap_path: str) -> List[Tuple[str, str, int]]:
    """Scan MCAP file and return (topic, schema_name, msg_count) for each channel."""
    from mcap.reader import make_reader
    reader = make_reader(open(mcap_path, "rb"))
    summary = reader.get_summary()
    topics = []
    if summary is None:
        return topics
    for cid, channel in summary.channels.items():
        schema = summary.schemas.get(channel.schema_id)
        schema_name = schema.name if schema else "unknown"
        # message_count may not be present in older mcap library versions
        msg_count = getattr(channel, 'message_count', None) or 0
        topics.append((channel.topic, schema_name, msg_count))
    return topics


def find_pc2_topics(mcap_path: str) -> List[Tuple[str, int]]:
    """Find all PointCloud2 topics in an MCAP file."""
    topics = get_mcap_topics(mcap_path)
    pc2_topics = []
    for topic, schema_name, count in topics:
        if "PointCloud2" in schema_name:
            pc2_topics.append((topic, count))
    # Also match if schema name is just 'PointCloud2' without the ns
    if not pc2_topics:
        for topic, schema_name, count in topics:
            if "point_cloud" in topic.lower() or "lidar" in topic.lower() or "points" in topic.lower():
                pc2_topics.append((topic, count))
    return pc2_topics


def read_mcap_messages(mcap_path: str, topic: str):
    """Iterate over messages for a specific topic in an MCAP file."""
    from mcap.reader import make_reader
    reader = make_reader(open(mcap_path, "rb"))
    for schema, channel, msg in reader.iter_messages(topics=[topic]):
        if channel.topic == topic:
            yield msg.data


# ============================================================================
# Progress Indicator
# ============================================================================

class ProgressBar:
    """Simple progress bar for frame conversion."""

    def __init__(self, total: int, width: int = 50):
        self.total = total
        self.width = width
        self.start_time = time.time()
        self._current = 0

    def update(self, n: int = 1):
        self._current += n
        pct = self._current / self.total * 100 if self.total > 0 else 0
        filled = int(self.width * self._current / self.total) if self.total > 0 else 0
        bar = "█" * filled + "░" * (self.width - filled)

        elapsed = time.time() - self.start_time
        rate = self._current / elapsed if elapsed > 0 else 0
        eta = (self.total - self._current) / rate if rate > 0 else 0

        sys.stdout.write(f"\r  [{bar}] {self._current}/{self.total} "
                         f"({pct:.0f}%)  {rate:.0f} frames/s  ETA {eta:.0f}s")
        sys.stdout.flush()

    def done(self):
        elapsed = time.time() - self.start_time
        print(f"\n  ✅ Completed {self._current} frames in {elapsed:.1f}s "
              f"({self._current / elapsed:.1f} frames/s)")


# ============================================================================
# CLI
# ============================================================================

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Convert PointCloud2 messages from MCAP bag files to PCD files.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s /path/to/bag.mcap
  %(prog)s /path/to/bag.mcap -o ./pcd_output --topic /lidar/points
  %(prog)s /path/to/data/**/*.mcap --max-frames 10
  %(prog)s /path/to/bag.mcap --list-topics
  %(prog)s /path/to/bag.mcap --drop-nan
        """,
    )
    parser.add_argument("input", nargs="+", help="MCAP file(s) or glob pattern")
    parser.add_argument("-o", "--output-dir", default="./pcd_output",
                        help="Output directory for PCD files (default: ./pcd_output)")
    parser.add_argument("--topic", default=None,
                        help="PointCloud2 topic to convert (auto-detect if not specified)")
    parser.add_argument("--max-frames", type=int, default=0,
                        help="Maximum number of frames to convert per file (0 = all)")
    parser.add_argument("--fields", nargs="*", default=None,
                        help="Fields to include in PCD (default: all available)")
    parser.add_argument("--list-topics", action="store_true",
                        help="List available topics and exit")
    parser.add_argument("--drop-nan", action="store_true",
                        help="Drop points with NaN coordinates")
    parser.add_argument("--no-progress", action="store_true",
                        help="Disable progress bar")
    parser.add_argument("--name-prefix", default=None,
                        help="Prefix for output PCD filenames (default: topic-derived name)")
    parser.add_argument("--format", choices=["ascii", "binary"], default="ascii",
                        help="PCD data format: 'ascii' (human-readable, larger) or "
                             "'binary' (compact, exact byte preservation) (default: ascii)")
    return parser


def process_mcap_file(
    mcap_path: str,
    output_dir: str,
    topic: Optional[str],
    max_frames: int,
    fields: Optional[List[str]],
    drop_nan: bool,
    show_progress: bool,
    name_prefix: Optional[str],
    output_format: str = "ascii",
) -> dict:
    """Process a single MCAP file and return summary stats."""
    fname = os.path.basename(mcap_path)
    print(f"\n📦 [{fname}]")

    # Auto-detect topic
    if topic is None:
        pc2_topics = find_pc2_topics(mcap_path)
        if not pc2_topics:
            print("  ⚠ No PointCloud2 topics found. Available topics:")
            all_topics = get_mcap_topics(mcap_path)
            for t, s, c in all_topics:
                print(f"    {t:50s} {s:30s} ({c} msgs)")
            return {"file": fname, "skipped": True, "reason": "no_pc2_topic"}

        # If only one PC2 topic found, use it
        if len(pc2_topics) == 1:
            topic = pc2_topics[0][0]
            total_msgs = pc2_topics[0][1]
            print(f"  📍 Auto-detected topic: {topic} ({total_msgs} msgs)")
        else:
            print(f"  📍 Multiple PointCloud2 topics found. Use --topic to specify:")
            for t, c in pc2_topics:
                print(f"    {t} ({c} msgs)")
            return {"file": fname, "skipped": True, "reason": "multiple_topics"}
    else:
        # Verify topic exists
        all_topics = get_mcap_topics(mcap_path)
        topic_names = [t for t, _, _ in all_topics]
        if topic not in topic_names:
            print(f"  ❌ Topic '{topic}' not found in {fname}")
            print(f"     Available topics: {', '.join(topic_names[:10])}")
            return {"file": fname, "skipped": True, "reason": "topic_not_found"}
        topic_info = next(((t, s, c) for t, s, c in all_topics if t == topic), (None, None, 0))
        total_msgs = topic_info[2]
        print(f"  📍 Topic: {topic} ({total_msgs} msgs)")

    # Parse first message to get field info
    first_data = None
    for msg_data in read_mcap_messages(mcap_path, topic):
        first_data = msg_data
        break

    if first_data is None:
        print(f"  ❌ No messages found for topic '{topic}'")
        return {"file": fname, "skipped": True, "reason": "no_messages"}

    pc = parse_pointcloud2(first_data)
    available_fields = [f["name"] for f in pc["fields"]]
    print(f"  📐 PointCloud2: {pc['width']}x{pc['height']} "
          f"({pc['num_points']} pts/msg), {len(available_fields)} fields")
    print(f"     Fields: {available_fields}")
    print(f"     Format: {output_format.upper()}")

    # Select fields
    if fields:
        selected_fields = [f for f in fields if f in available_fields]
        missing = [f for f in fields if f not in available_fields]
        if missing:
            print(f"  ⚠ Fields not found: {missing}")
    else:
        selected_fields = available_fields

    # Determine output prefix
    prefix = name_prefix or os.path.splitext(fname)[0]
    safe_prefix = "".join(c if c.isalnum() or c in '-_' else '_' for c in prefix)

    os.makedirs(output_dir, exist_ok=True)

    # Determine conversion limit
    total_known = total_msgs > 0
    if total_known:
        limit = max_frames if max_frames > 0 else total_msgs
        limit = min(limit, total_msgs)
    else:
        # Total unknown (mcap lib may not provide message_count)
        limit = max_frames if max_frames > 0 else 2_147_483_647  # effectively unlimited

    print(f"  💾 Converting to PCD...")
    if show_progress and total_known:
        pbar = ProgressBar(limit)
    elif show_progress:
        pbar = None
        sys.stdout.write("  Converting...")

    converted = 0
    total_points = 0
    nan_points = 0
    file_sizes = []

    # Pre-compute NaN field indices for drop_nan
    if drop_nan:
        nan_field_indices = []
        for coord in ('x', 'y', 'z'):
            if coord in selected_fields:
                nan_field_indices.append(selected_fields.index(coord))
        if not nan_field_indices:
            # Fallback: first 3 fields
            nan_field_indices = [0, 1, 2]

    for msg_idx, msg_data in enumerate(read_mcap_messages(mcap_path, topic)):
        if converted >= limit:
            break

        # Skip the first message (already parsed for field info)
        if msg_idx == 0 and first_data is not None:
            pc = parse_pointcloud2(first_data)
            # Skip field extraction for first msg — use the pre-parsed field info
        else:
            pc = parse_pointcloud2(msg_data)

        num_points = pc["num_points"]
        total_points += num_points

        # Create filename with timestamp (needed before writer calls)
        ts_ns = (pc["header"]["stamp"]["sec"] * 1_000_000_000
                 + pc["header"]["stamp"]["nanosec"])
        dt = datetime.fromtimestamp(ts_ns / 1_000_000_000, tz=timezone.utc)
        time_str = dt.strftime("%H%M%S") + f"_{ts_ns % 1_000_000_000:09d}"[:6]
        safe_topic = topic.strip("/").replace("/", "_")
        filename = f"{safe_prefix}_{safe_topic}_{msg_idx:04d}_t{time_str}.pcd"
        filepath = os.path.join(output_dir, filename)

        if output_format == "binary":
            # Binary mode: write raw bytes directly — no string formatting needed
            header, _, sizes, types = extract_point_values(pc, selected_fields)
            if drop_nan:
                # Binary mode NaN filtering: check actual float bytes
                field_map = {f_["name"]: f_ for f_ in pc["fields"]}
                pt_step = pc["point_step"]
                raw = pc["data"]
                valid_indices = []
                for pt_i in range(num_points):
                    is_nan = False
                    for idx in nan_field_indices:
                        name = selected_fields[idx]
                        f = field_map[name]
                        off = pt_i * pt_step + f["offset"]
                        if f["datatype"] == 7:  # FLOAT32
                            v = struct.unpack_from('<f', raw, off)[0]
                            if v != v:
                                is_nan = True
                                break
                        elif f["datatype"] == 8:  # FLOAT64
                            v = struct.unpack_from('<d', raw, off)[0]
                            if v != v:
                                is_nan = True
                                break
                    if not is_nan:
                        valid_indices.append(pt_i)
                nan_points += num_points - len(valid_indices)
                num_points = len(valid_indices)

                # Rebuild compact binary with only valid points
                if valid_indices:
                    new_pt_step = sum(int(s) for s in sizes)
                    new_data = bytearray()
                    for pt_i in valid_indices:
                        for name in selected_fields:
                            f = field_map[name]
                            off = pt_i * pt_step + f["offset"]
                            sz = int(sizes[selected_fields.index(name)])
                            new_data.extend(raw[off:off+sz])
                else:
                    new_data = b""
                raw_data_bin = bytes(new_data)
                binary_pt_step = sum(int(s) for s in sizes)
            else:
                raw_data_bin = pc["data"]
                binary_pt_step = pc["point_step"]

            write_pcd_binary(
                filepath, header, sizes, types,
                pc["fields"], selected_fields,
                raw_data_bin, binary_pt_step, num_points,
            )
        else:
            # ASCII mode: format values as text
            header, rows, sizes, types = extract_point_values(pc, selected_fields)

            if drop_nan:
                valid_rows = []
                nan_count = 0
                for row in rows:
                    is_nan = any(row[idx] == "nan" for idx in nan_field_indices)
                    if is_nan:
                        nan_count += 1
                        continue
                    valid_rows.append(row)
                nan_points += nan_count
                rows = valid_rows

            write_pcd_ascii(filepath, header, sizes, types, rows)

        file_sizes.append(os.path.getsize(filepath))
        converted += 1

        if show_progress and total_known:
            pbar.update()
        elif show_progress and converted % 50 == 0:
            sys.stdout.write(f" {converted}")
            sys.stdout.flush()

    if show_progress and total_known:
        pbar.done()
    elif show_progress:
        print(f"  done. {converted} frames converted.")

    avg_size = sum(file_sizes) / len(file_sizes) if file_sizes else 0
    print(f"  ✅ {converted} PCD files -> {output_dir}/")
    print(f"     Avg file size: {avg_size / 1024:.0f} KB")
    if drop_nan:
        print(f"     Filtered NaN points: {nan_points:,}")

    return {
        "file": fname,
        "topic": topic,
        "frames": converted,
        "points_per_frame": pc["num_points"],
        "fields": selected_fields,
        "output_dir": output_dir,
        "total_frames_in_bag": total_msgs if total_known else converted,
        "nan_filtered": drop_nan,
    }


def main():
    parser = build_parser()
    args = parser.parse_args()

    # Expand input patterns
    input_files = []
    for pattern in args.input:
        expanded = glob.glob(pattern, recursive=True)
        if expanded:
            input_files.extend(sorted(expanded))
        elif os.path.isfile(pattern):
            input_files.append(pattern)
        else:
            print(f"⚠ No files matched: {pattern}")

    if not input_files:
        print("❌ No input files found!")
        sys.exit(1)

    # Remove duplicates
    input_files = list(dict.fromkeys(input_files))

    print("=" * 65)
    print("  🗺️  mcap2pcd — MCAP to PCD Converter")
    print("=" * 65)
    print(f"  Input files: {len(input_files)}")
    print(f"  Output dir:  {args.output_dir}")
    print(f"  Max frames:  {'all' if args.max_frames == 0 else args.max_frames}")
    print(f"  Drop NaN:    {'yes' if args.drop_nan else 'no'}")
    print("=" * 65)

    # List topics mode
    if args.list_topics:
        print("\n📋 Topic listing mode:")
        for fp in input_files:
            fname = os.path.basename(fp)
            print(f"\n  [{fname}]")
            topics = get_mcap_topics(fp)
            if not topics:
                print("    (no topics found)")
                continue
            # Group by schema
            for t, s, c in sorted(topics, key=lambda x: (x[1], x[0])):
                print(f"    {t:55s} {s:30s} ({c:,} msgs)")
        return

    # Process each file
    all_results = []
    for fp in input_files:
        if not os.path.isfile(fp):
            print(f"\n⚠ Skipping (not a file): {fp}")
            continue
        result = process_mcap_file(
            mcap_path=fp,
            output_dir=args.output_dir,
            topic=args.topic,
            max_frames=args.max_frames,
            fields=args.fields,
            drop_nan=args.drop_nan,
            show_progress=not args.no_progress,
            name_prefix=args.name_prefix,
            output_format=args.format,
        )
        all_results.append(result)

    # Summary
    converted = [r for r in all_results if not r.get("skipped")]
    skipped = [r for r in all_results if r.get("skipped")]

    print("\n" + "=" * 65)
    print("  📋 Conversion Summary")
    print("=" * 65)
    print(f"  Files processed:  {len(input_files)}")
    print(f"  Converted:        {len(converted)}")
    print(f"  Skipped:          {len(skipped)}")
    if converted:
        total_frames = sum(r["frames"] for r in converted)
        total_points = sum(r["frames"] * r["points_per_frame"] for r in converted)
        print(f"  PCD files:        {total_frames}")
        print(f"  Total points:     {total_points:,}")
        print(f"  Output directory: {args.output_dir}")
    if skipped:
        for r in skipped:
            print(f"  ⚠ {r['file']}: {r.get('reason', 'unknown')}")
    print("=" * 65)

    # Return non-zero if nothing was converted
    if not converted:
        sys.exit(1)


if __name__ == "__main__":
    main()
