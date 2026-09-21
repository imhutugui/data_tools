#!/usr/bin/env python3
"""
转换精度验证脚本
将原始 MCAP CDR 二进制数据与 PCD ASCII 输出进行逐点对比，
检查是否存在精度损失。

用法：
    python3 tools/validate_conversion.py --mcap /path/to/data.mcap \
        --pcd-dir /path/to/pcd_output [--pcd-index 0] \
        [--topic /vanjee_points722f] [--output-dir /tmp/pcd_validation]

前置：先用 tools/test_conversion.py 从 MCAP 生成 PCD 输出目录。
"""

import argparse
import struct
import json
import sys
import os
from pathlib import Path
from typing import List, Tuple

# ---------------------------------------------------------------------------
# Re-use CDR decoder from test_conversion (inline to keep this self-contained)
# ---------------------------------------------------------------------------

class CdrDecoder:
    CDR_HEADER_SIZE = 4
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
        self._off += 1; return v
    def read_uint8(self) -> int:
        v, = struct.unpack_from('<B', self._data, self._off)
        self._off += 1; return v
    def read_int16(self) -> int:
        self.align(2)
        v, = struct.unpack_from('<h', self._data, self._off)
        self._off += 2; return v
    def read_uint16(self) -> int:
        self.align(2)
        v, = struct.unpack_from('<H', self._data, self._off)
        self._off += 2; return v
    def read_int32(self) -> int:
        self.align(4)
        v, = struct.unpack_from('<i', self._data, self._off)
        self._off += 4; return v
    def read_uint32(self) -> int:
        self.align(4)
        v, = struct.unpack_from('<I', self._data, self._off)
        self._off += 4; return v
    def read_float32(self) -> float:
        self.align(4)
        v, = struct.unpack_from('<f', self._data, self._off)
        self._off += 4; return v
    def read_float64(self) -> float:
        self.align(8)
        v, = struct.unpack_from('<d', self._data, self._off)
        self._off += 8; return v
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


# ---------------------------------------------------------------------------
# Binary CDR → raw point values (float64 for comparison)
# ---------------------------------------------------------------------------

def parse_raw_points_cdr(data: bytes) -> dict:
    """Parse PointCloud2 CDR and return raw binary data + metadata."""
    dec = CdrDecoder(data)
    sec = dec.read_int32()
    nanosec = dec.read_uint32()
    frame_id = dec.read_string()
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
        "header": {"stamp": {"sec": sec, "nanosec": nanosec}, "frame_id": frame_id},
        "height": height, "width": width,
        "fields": fields, "is_bigendian": is_bigendian,
        "point_step": point_step, "row_step": row_step,
        "data": point_data, "is_dense": is_dense,
        "num_points": height * width,
    }


def decode_field_binary(data: bytes, offset: int, datatype: int) -> Tuple[float, bytes]:
    """Decode one field from binary. Returns (value_as_float64, raw_bytes)."""
    if datatype == 1:   # INT8
        raw = data[offset:offset+1]
        v, = struct.unpack_from('<b', raw, 0)
        return float(v), raw
    elif datatype == 2: # UINT8
        raw = data[offset:offset+1]
        v, = struct.unpack_from('<B', raw, 0)
        return float(v), raw
    elif datatype == 3: # INT16
        raw = data[offset:offset+2]
        v, = struct.unpack_from('<h', raw, 0)
        return float(v), raw
    elif datatype == 4: # UINT16
        raw = data[offset:offset+2]
        v, = struct.unpack_from('<H', raw, 0)
        return float(v), raw
    elif datatype == 5: # INT32
        raw = data[offset:offset+4]
        v, = struct.unpack_from('<i', raw, 0)
        return float(v), raw
    elif datatype == 6: # UINT32
        raw = data[offset:offset+4]
        v, = struct.unpack_from('<I', raw, 0)
        return float(v), raw
    elif datatype == 7: # FLOAT32
        raw = data[offset:offset+4]
        v, = struct.unpack_from('<f', raw, 0)
        return float(v), raw
    elif datatype == 8: # FLOAT64
        raw = data[offset:offset+8]
        v, = struct.unpack_from('<d', raw, 0)
        return v, raw
    else:
        return float('nan'), b''


def get_field_values_from_binary(pc: dict, field_name: str) -> List[Tuple[float, bytes]]:
    """Extract all values and raw bytes for a given field from binary point data."""
    field_info = None
    for f in pc["fields"]:
        if f["name"] == field_name:
            field_info = f
            break
    if field_info is None:
        return []

    point_step = pc["point_step"]
    raw = pc["data"]
    n = pc["num_points"]
    values = []
    for i in range(n):
        off = i * point_step + field_info["offset"]
        v, r = decode_field_binary(raw, off, field_info["datatype"])
        values.append((v, r))
    return values


def get_field_values_from_pcd(filepath: str, field_name: str, field_index: int) -> List[float]:
    """Extract all values for a given field (by column index) from ASCII PCD."""
    with open(filepath) as f:
        lines = f.readlines()

    data_start = 0
    for i, line in enumerate(lines):
        if line.strip().startswith("DATA ascii"):
            data_start = i + 1
            break

    values = []
    for line in lines[data_start:]:
        line = line.strip()
        if not line:
            continue
        parts = line.split()
        if field_index < len(parts):
            v = float(parts[field_index])
            values.append(v)
    return values


# ---------------------------------------------------------------------------
# Precision analysis
# ---------------------------------------------------------------------------

def analyze_precision(
    field_name: str,
    binary_values: List[Tuple[float, bytes]],
    pcd_values: List[float],
    pcd_format_precision: int = 6,
) -> dict:
    """Compare binary vs PCD values for one field."""
    n = min(len(binary_values), len(pcd_values))
    if n == 0:
        return {"field": field_name, "status": "no_data", "n": n}

    diffs_abs = []
    diffs_rel = []
    exact_matches = 0
    max_abs_diff = 0.0
    max_rel_diff = 0.0
    max_abs_diff_idx = -1
    max_rel_diff_idx = -1
    mismatches = []

    for i in range(n):
        bv, raw_bytes = binary_values[i]
        pv = pcd_values[i]

        # Check for NaN in either
        b_nan = bv != bv
        p_nan = pv != pv

        if b_nan and p_nan:
            exact_matches += 1
            continue
        elif b_nan != p_nan:
            mismatches.append({
                "index": i,
                "binary": "NaN" if b_nan else bv,
                "pcd": "NaN" if p_nan else pv,
                "diff_abs": float('inf'),
                "diff_rel": float('inf'),
                "issue": "NaN mismatch",
            })
            continue

        abs_diff = abs(bv - pv)
        diffs_abs.append(abs_diff)

        if abs(bv) > 1e-30:
            rel_diff = abs_diff / abs(bv)
        else:
            rel_diff = abs_diff if abs_diff > 0 else 0.0
        diffs_rel.append(rel_diff)

        if abs_diff > max_abs_diff:
            max_abs_diff = abs_diff
            max_abs_diff_idx = i
        if rel_diff > max_rel_diff:
            max_rel_diff = rel_diff
            max_rel_diff_idx = i

        if abs_diff == 0.0:
            exact_matches += 1
        else:
            if len(mismatches) < 20:  # keep first 20 mismatches
                mismatches.append({
                    "index": i,
                    "binary": round(bv, 12),
                    "pcd": round(pv, 12),
                    "diff_abs": round(abs_diff, 12),
                    "diff_rel": round(rel_diff, 12),
                    "raw_bytes": raw_bytes.hex(),
                })

    # Check if the binary float32 can be exactly recovered from the PCD text
    float32_ulps = 0
    ulp_info = []
    for i in range(min(n, 2000)):  # check first 2000
        bv, raw_bytes = binary_values[i]
        if bv != bv:  # skip NaN
            continue
        # What value would we get if we read PCD text back as float32?
        pv = pcd_values[i]
        # Convert pv back to float32 (simulate PCD → float32 read)
        pv_f32 = struct.unpack('<f', struct.pack('<f', pv))[0]
        bv_f32 = struct.unpack('<f', struct.pack('<f', bv))[0]
        if pv_f32 != bv_f32:
            float32_ulps += 1
            if len(ulp_info) < 10:
                ulp_info.append({
                    "index": i,
                    "original_f32": bv_f32,
                    "pcd_then_f32": pv_f32,
                    "diff": pv_f32 - bv_f32,
                })

    # Statistical summary
    result = {
        "field": field_name,
        "n_points": n,
        "exact_matches": exact_matches,
        "diff_count": len(diffs_abs),
        "max_abs_diff": round(max_abs_diff, 12),
        "max_abs_diff_idx": max_abs_diff_idx,
        "max_rel_diff": round(max_rel_diff, 12),
        "max_rel_diff_idx": max_rel_diff_idx,
        "mean_abs_diff": round(sum(diffs_abs) / len(diffs_abs), 12) if diffs_abs else 0,
        "mean_rel_diff": round(sum(diffs_rel) / len(diffs_rel), 12) if diffs_rel else 0,
        "pcd_format_precision": pcd_format_precision,
        "float32_degraded_points": float32_ulps,
        "float32_degraded_examples": ulp_info[:5],
        "mismatch_samples": mismatches[:20],
    }

    # Determine pass/fail
    if mismatches:
        result["verdict"] = "⚠️ 部分不一致"
    elif float32_ulps > 0:
        result["verdict"] = "✅ 数值一致但 float32 读写有舍入差异"
    else:
        result["verdict"] = "✅ 完全一致"

    return result


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="转换精度验证：原始 MCAP CDR ↔ PCD ASCII 逐点对比")
    parser.add_argument("--mcap", required=True, help="MCAP 文件路径")
    parser.add_argument("--pcd-dir", required=True,
                        help="PCD 输出目录（由 tools/test_conversion.py 生成）")
    parser.add_argument("--pcd-index", type=int, default=0,
                        help="取目录中第几个 PCD（按文件名排序，默认 0 = 第一个）")
    parser.add_argument("--topic", default="/vanjee_points722f",
                        help="要对比的 PointCloud2 topic（默认 /vanjee_points722f）")
    parser.add_argument("--output-dir", default=None,
                        help="验证报告输出目录（默认 <pcd-dir>/../pcd_validation）")
    args = parser.parse_args()

    mcap_path = args.mcap
    if not os.path.isfile(mcap_path):
        print(f"❌ MCAP 文件不存在: {mcap_path}")
        sys.exit(1)

    pcd_dir = Path(args.pcd_dir)
    pcd_files = sorted(pcd_dir.glob("*.pcd"))
    if args.output_dir:
        output_dir = Path(args.output_dir)
    else:
        output_dir = pcd_dir.parent / "pcd_validation"
    output_dir.mkdir(parents=True, exist_ok=True)

    if not pcd_files:
        print(f"❌ No PCD files found in {pcd_dir}")
        sys.exit(1)

    if not (0 <= args.pcd_index < len(pcd_files)):
        print(f"❌ --pcd-index {args.pcd_index} 超出范围（共 {len(pcd_files)} 个 PCD）")
        sys.exit(1)

    first_pcd = pcd_files[args.pcd_index]

    print("=" * 70)
    print("  🔬 转换精度验证：原始 MCAP CDR ↔ PCD ASCII 逐点对比")
    print("=" * 70)

    # ---- 1. Read MCAP ----
    print("\n📦 读取 MCAP 二进制数据...")
    from mcap.reader import make_reader

    reader = make_reader(open(mcap_path, "rb"))
    target_topic = args.topic
    first_data = None
    for schema, channel, msg in reader.iter_messages(topics=[target_topic]):
        if channel.topic == target_topic:
            first_data = msg.data
            break

    if first_data is None:
        print("❌ No messages found!")
        sys.exit(1)

    print(f"  原始 CDR 数据大小: {len(first_data):,} bytes")

    # ---- 2. Parse CDR binary ----
    print("\n🔧 解析 CDR 二进制数据...")
    pc = parse_raw_points_cdr(first_data)
    print(f"  点云: {pc['num_points']} 点, {len(pc['fields'])} 字段")

    fields = [f["name"] for f in pc["fields"]]
    field_datatypes = {f["name"]: f["datatype"] for f in pc["fields"]}
    print(f"  字段: {fields}")
    print(f"  数据类型: {field_datatypes}")
    print(f"  Point step: {pc['point_step']} bytes")

    # Field index in PCD (same order as fields)
    pcd_field_order = fields  # same order as written

    print(f"\n📄 PCD 文件: {first_pcd.name}")

    # ---- 3. Per-field comparison ----
    print("\n" + "-" * 70)
    print("  📊 逐字段对比分析")
    print("-" * 70)

    all_results = {}
    overall_verdict = "✅ 全部一致 — 精度无损"

    for field_name in fields:
        print(f"\n  🔹 字段: {field_name}")
        sys.stdout.flush()

        # Extract binary values
        bin_vals = get_field_values_from_binary(pc, field_name)
        if not bin_vals:
            print(f"     ⚠ 字段 {field_name} 不在二进制数据中，跳过")
            continue

        # Extract PCD values
        field_idx = pcd_field_order.index(field_name)
        pcd_vals = get_field_values_from_pcd(str(first_pcd), field_name, field_idx)

        print(f"     二进制: {len(bin_vals)} 值 | PCD: {len(pcd_vals)} 值")

        # Analyze
        dtype = field_datatypes.get(field_name, 0)
        result = analyze_precision(field_name, bin_vals, pcd_vals)
        all_results[field_name] = result

        # Print summary for this field
        if result["exact_matches"] == result["n_points"]:
            print(f"     ✅ {result['exact_matches']:,}/{result['n_points']:,} 完全一致")
        elif result["diff_count"] > 0:
            pct = result["diff_count"] / result["n_points"] * 100
            print(f"     {result['verdict']}")
            print(f"     匹配: {result['exact_matches']:,}/{result['n_points']:,}")
            print(f"     差异: {result['diff_count']:,} ({pct:.4f}%)")
            print(f"     最大绝对差: {result['max_abs_diff']:.12f} (idx={result['max_abs_diff_idx']})")
            print(f"     最大相对差: {result['max_rel_diff']:.12e} (idx={result['max_rel_diff_idx']})")
            print(f"     平均绝对差: {result['mean_abs_diff']:.12e}")
            print(f"     平均相对差: {result['mean_rel_diff']:.12e}")

            if result["float32_degraded_points"] > 0:
                print(f"     ⚠ float32 精度降级: {result['float32_degraded_points']} 点")
                for ex in result.get("float32_degraded_examples", []):
                    print(f"        idx {ex['index']}: original={ex['original_f32']}, "
                          f"readback={ex['pcd_then_f32']}, diff={ex['diff']}")

            if result.get("mismatch_samples"):
                print(f"     前几个差异样本:")
                for m in result["mismatch_samples"][:5]:
                    print(f"        [{m['index']}] binary={m['binary']}  pcd={m['pcd']}  "
                          f"diff={m['diff_abs']}  raw={m.get('raw_bytes','')}")

        if result.get("verdict", "").startswith("⚠"):
            overall_verdict = "⚠️ 存在差异，需要进一步分析"

    # ---- 4. Overall summary ----
    print("\n" + "=" * 70)
    print("  📋 验证总结")
    print("=" * 70)
    print(f"  MCAP: {mcap_path}")
    print(f"  PCD:  {first_pcd}")
    print(f"  点数: {pc['num_points']:,}")
    print(f"  字段: {fields}")
    print()

    for field_name in fields:
        r = all_results.get(field_name, {})
        if not r:
            continue
        status = r.get("verdict", "❓ 未知")
        exact = r.get("exact_matches", 0)
        total = r.get("n_points", 0)
        pct = exact / total * 100 if total > 0 else 0
        degraded = r.get("float32_degraded_points", 0)
        degraded_str = f" ⚠ {degraded} float32 degraded" if degraded else ""
        print(f"  {field_name:15s}  {status:30s}  {exact:>6,}/{total:<6,} ({pct:6.2f}%){degraded_str}")

    print()
    print(f"  {'='*66}")
    print(f"  结论: {overall_verdict}")
    print(f"  {'='*66}")

    # ---- 5. Save results ----
    report = {
        "mcap_file": mcap_path,
        "pcd_file": str(first_pcd),
        "num_points": pc["num_points"],
        "fields": fields,
        "overall_verdict": overall_verdict,
        "per_field": all_results,
    }

    report_path = output_dir / "validation_report.json"
    with open(report_path, "w") as f:
        json.dump(report, f, indent=2, default=str)
    print(f"\n  📁 完整报告保存: {report_path}")

    # ---- 6. Machine-readable summary ----
    print("\n✅ 验证完成!")


if __name__ == "__main__":
    main()
