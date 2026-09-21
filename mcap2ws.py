#!/usr/bin/env python3
"""
MCAP to WebSocket Publisher (Protobuf)

Reads a MCAP file, extracts LiDAR (PointCloud2) and IMU messages,
converts them to Protocol Buffer format, and publishes via WebSocket
as binary protobuf messages.

Protocol: Each WebSocket message is a binary frame with format:
  [1 byte type] + [protobuf payload]
  Type 0x01 = LidarFrame
  Type 0x02 = ImuData

Usage:
  python3 mcap2ws.py /path/to/data.mcap --ws-port 8765
  python3 mcap2ws.py /path/to/data.mcap --ws-port 8765 --lidar-topic /lidar/topic
  python3 mcap2ws.py /path/to/data.mcap --ws-port 8765 --list-topics
"""

import argparse
import asyncio
import struct
import sys
from collections import defaultdict
from typing import Optional

import numpy as np
from mcap.reader import make_reader

# Use mcap_ros2 CDR reader for reliable CDR binary parsing
from mcap_ros2._cdr import CdrReader

# Import generated protobuf classes
import os
_script_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_script_dir, 'standalone_odometry/proto_gen/python'))
try:
    from standalone_odometry.msg import LidarImuData_pb2
except ImportError as e:
    print(f"Error importing protobuf classes: {e}")
    print("Make sure to generate protobuf classes first:")
    print("  cd standalone_odometry && mkdir -p proto_gen/python && protoc --python_out=proto_gen/python --proto_path=proto proto/standalone_odometry/msg/LidarImuData.proto")
    sys.exit(1)

# Try to import websockets
try:
    import websockets
except ImportError:
    print("Error: websockets library not found. Install with: pip install websockets")
    sys.exit(1)


# Message type constants (1 byte prefix)
MSG_LIDAR_FRAME = 0x01
MSG_IMU_DATA = 0x02


def pack_message(msg_type: int, proto_bytes: bytes) -> bytes:
    """Pack a protobuf message with 1-byte type prefix."""
    return bytes([msg_type]) + proto_bytes


def parse_cdr_imu(data: bytes) -> Optional[bytes]:
    """Parse a ROS2 Imu message from CDR-encoded data.

    Imu message layout:
      std_msgs/Header header:
        builtin_interfaces/Time stamp:
          int32 sec
          uint32 nanosec
        string frame_id
      geometry_msgs/Quaternion orientation:
        float64 x, y, z, w
      float64[9] orientation_covariance
      geometry_msgs/Vector3 angular_velocity:
        float64 x, y, z
      float64[9] angular_velocity_covariance
      geometry_msgs/Vector3 linear_acceleration:
        float64 x, y, z
      float64[9] linear_acceleration_covariance
    """
    try:
        r = CdrReader(data)

        # Read header.stamp
        stamp_sec = r.int32()
        stamp_nanosec = r.uint32()
        stamp = stamp_sec + stamp_nanosec * 1e-9

        # Read and skip header.frame_id
        _frame_id = r.string()

        # Skip orientation (4 x float64)
        for _ in range(4):
            r.float64()

        # Skip orientation_covariance (9 x float64)
        for _ in range(9):
            r.float64()

        # Read angular_velocity (Vector3 = 3 x float64)
        wx = r.float64()
        wy = r.float64()
        wz = r.float64()

        # Skip angular_velocity_covariance (9 x float64)
        for _ in range(9):
            r.float64()

        # Read linear_acceleration (Vector3 = 3 x float64)
        ax = r.float64()
        ay = r.float64()
        az = r.float64()

        imu_data = LidarImuData_pb2.ImuData()
        imu_data.timestamp = stamp
        imu_data.ax = ax
        imu_data.ay = ay
        imu_data.az = az
        imu_data.wx = wx
        imu_data.wy = wy
        imu_data.wz = wz
        return imu_data.SerializeToString()

    except Exception as e:
        print(f"  Error parsing Imu CDR: {e}")
        return None


def parse_cdr_pointcloud2(data: bytes) -> Optional[bytes]:
    """Parse a ROS2 PointCloud2 message from CDR-encoded data.

    PointCloud2 message layout:
      std_msgs/Header header:
        builtin_interfaces/Time stamp:
          int32 sec
          uint32 nanosec
        string frame_id
      uint32 height
      uint32 width
      sensor_msgs/PointField[] fields:  (uint32 length + elements)
      bool is_bigendian
      uint32 point_step
      uint32 row_step
      uint8[] data:  (uint32 length + elements)
      bool is_dense
    """
    try:
        r = CdrReader(data)

        # Read header.stamp
        stamp_sec = r.int32()
        stamp_nanosec = r.uint32()
        stamp = stamp_sec + stamp_nanosec * 1e-9

        # Skip header.frame_id
        _frame_id = r.string()

        # Read height and width
        height = r.uint32()
        width = r.uint32()

        # Read fields array (PointField[])
        # In CDR, sequences are: uint32 length followed by the elements
        num_fields = r.uint32()
        field_offsets = {}
        for _ in range(num_fields):
            name = r.string()
            offset = r.uint32()
            datatype = r.uint8()   # uint8 field datatype
            count = r.uint16()     # uint16 field count (note: padded to 4 bytes in the struct but count is 2 bytes)
            # Actually PointField is: string name (4 len + data), uint32 offset, uint8 datatype, uint16 count
            # Wait - let me re-read the ROS2 definition:
            # string name, uint32 offset, uint8 datatype, uint32 count
            # So after uint8, there's 3 bytes padding, then uint32 count
            # But the CdrReader handles alignment automatically, so after uint8() the alignment for uint32 will skip padding
            # Actually, in CDR, a uint8 is 1 byte, then the next uint32 needs 4-byte alignment
            # The CdrReader handles this automatically in its _align method
            pass
        
        # Hmm, that's wrong. Let me re-examine the CDR structure.
        # Actually I need to re-read - because I already consumed offset and datatype
        # but I didn't read count properly.
        
        print(f"  ERROR: parse_cdr_pointcloud2 needs rewrite")
        return None
        
    except Exception as e:
        print(f"  Error parsing PointCloud2 CDR: {e}")
        return None


def parse_cdr_pointcloud2_v2(data: bytes) -> Optional[bytes]:
    """Parse a ROS2 PointCloud2 message using manual byte parsing.

    PointField CDR layout (each field is aligned individually):
      - string name: uint32 len + data (aligned to 4)
      - uint32 offset (aligned to 4)
      - uint8 datatype
      - pad (3 bytes) -> to align uint32 count to 4
      - uint32 count (aligned to 4)
    
    Total per field: 4 (name len) + N (name) + padding to 4 + 4 + 1 + 3 + 4 = varies
    """
    try:
        r = CdrReader(data)

        # Read header.stamp
        stamp_sec = r.int32()
        stamp_nanosec = r.uint32()
        stamp = stamp_sec + stamp_nanosec * 1e-9

        # Skip header.frame_id
        _frame_id = r.string()

        # Read height and width
        height = r.uint32()
        width = r.uint32()

        # Read fields array
        num_fields = r.uint32()
        fields = []
        for _ in range(num_fields):
            field = {}
            field['name'] = r.string()
            field['offset'] = r.uint32()
            field['datatype'] = r.uint8()
            # After uint8, CdrReader aligns to 4 for the uint32 count
            field['count'] = r.uint32()
            fields.append(field)

        # Map field names
        field_offsets = {}
        for f in fields:
            field_offsets[f['name']] = f

        # Read is_bigendian (bool)
        is_bigendian = r.boolean()
        # After bool, align to 4 for uint32
        point_step = r.uint32()
        row_step = r.uint32()

        # Read uint8[] data (sequence: uint32 length + elements)
        data_length = r.uint32()
        point_data = r.data[r.offset:r.offset + data_length]
        r.seek(data_length)

        num_points = data_length // point_step if point_step > 0 else 0
        if num_points == 0:
            return None

        # Build protobuf LidarFrame
        lidar_frame = LidarImuData_pb2.LidarFrame()
        lidar_frame.begin_time = stamp
        lidar_frame.end_time = stamp
        lidar_frame.lidar_type = 0

        # Pre-allocate protobuf arrays
        lidar_frame.x.extend([0.0] * num_points)
        lidar_frame.y.extend([0.0] * num_points)
        lidar_frame.z.extend([0.0] * num_points)
        lidar_frame.intensity.extend([0.0] * num_points)
        lidar_frame.time_offset.extend([0.0] * num_points)

        # Helper to read field value at a specific offset in the point data
        # PointField datatype: 1=int8, 2=uint8, 3=int16, 4=uint16,
        # 5=int32, 6=uint32, 7=float32, 8=float64
        def read_field_value(raw_data, byte_offset, dtype):
            if dtype == 1:  # int8
                return float(struct.unpack_from('<b', raw_data, byte_offset)[0])
            elif dtype == 2:  # uint8
                return float(raw_data[byte_offset])
            elif dtype == 3:  # int16
                return float(struct.unpack_from('<h', raw_data, byte_offset)[0])
            elif dtype == 4:  # uint16
                return float(struct.unpack_from('<H', raw_data, byte_offset)[0])
            elif dtype == 5:  # int32
                return float(struct.unpack_from('<i', raw_data, byte_offset)[0])
            elif dtype == 6:  # uint32
                return float(struct.unpack_from('<I', raw_data, byte_offset)[0])
            elif dtype == 7:  # float32
                return float(struct.unpack_from('<f', raw_data, byte_offset)[0])
            elif dtype == 8:  # float64
                return struct.unpack_from('<d', raw_data, byte_offset)[0]
            return 0.0

        has_x = 'x' in field_offsets
        has_y = 'y' in field_offsets
        has_z = 'z' in field_offsets
        has_intensity = 'intensity' in field_offsets
        has_time = 'time' in field_offsets
        has_t = 't' in field_offsets
        has_timestamp = 'timestamp' in field_offsets

        for i in range(num_points):
            po = i * point_step

            if has_x:
                lidar_frame.x[i] = read_field_value(point_data, po + field_offsets['x']['offset'], field_offsets['x']['datatype'])
            if has_y:
                lidar_frame.y[i] = read_field_value(point_data, po + field_offsets['y']['offset'], field_offsets['y']['datatype'])
            if has_z:
                lidar_frame.z[i] = read_field_value(point_data, po + field_offsets['z']['offset'], field_offsets['z']['datatype'])
            if has_intensity:
                lidar_frame.intensity[i] = read_field_value(point_data, po + field_offsets['intensity']['offset'], field_offsets['intensity']['datatype'])
            if has_time:
                lidar_frame.time_offset[i] = read_field_value(point_data, po + field_offsets['time']['offset'], field_offsets['time']['datatype'])
            elif has_t:
                lidar_frame.time_offset[i] = read_field_value(point_data, po + field_offsets['t']['offset'], field_offsets['t']['datatype'])
            elif has_timestamp:
                lidar_frame.time_offset[i] = read_field_value(point_data, po + field_offsets['timestamp']['offset'], field_offsets['timestamp']['datatype'])

        return lidar_frame.SerializeToString()

    except Exception as e:
        print(f"  Error parsing PointCloud2 CDR: {e}")
        return None


# =============================================================================
# WebSocket server
# =============================================================================

async def publisher(websocket):
    """Handle WebSocket connection - send serialized protobuf data to client."""
    global mcap_data_queue

    print(f"Client connected: {websocket.remote_address}")

    try:
        for msg_type, proto_bytes in mcap_data_queue:
            try:
                packed = pack_message(msg_type, proto_bytes)
                await websocket.send(packed)
                await asyncio.sleep(0.001)
            except websockets.exceptions.ConnectionClosed:
                print("Client disconnected")
                break
    except Exception as e:
        print(f"Error sending data: {e}")

    print("Finished sending all data")


async def start_server(host, port):
    """Start WebSocket server."""
    print(f"Starting WebSocket server on ws://{host}:{port}")
    print(f"Waiting for a client to connect...")

    async with websockets.serve(publisher, host, port):
        await asyncio.Future()  # Run forever


# =============================================================================
# MCAP loading
# =============================================================================

def load_mcap(filepath: str, lidar_topic: Optional[str] = None,
              imu_topic: Optional[str] = None, max_frames: int = -1):
    """Load MCAP file and extract lidar/IMU data using direct CDR parsing."""
    global mcap_data_queue

    print(f"Loading MCAP file: {filepath}")

    try:
        with open(filepath, 'rb') as f:
            reader = make_reader(f)

            # Discover topics
            topics = {}
            for schema, channel, message in reader.iter_messages():
                if channel.topic not in topics:
                    topics[channel.topic] = {
                        'schema_name': schema.name,
                        'msg_count': 0,
                    }
                    print(f"  Topic: {channel.topic} -> {schema.name}")
                topics[channel.topic]['msg_count'] += 1

            print(f"\nFound {len(topics)} topics")

            # Auto-detect lidar and IMU topics if not specified
            if lidar_topic is None:
                for topic, info in topics.items():
                    if 'PointCloud2' in info['schema_name']:
                        lidar_topic = topic
                        print(f"Auto-detected LiDAR topic: {lidar_topic}")
                        break

            if imu_topic is None:
                for topic, info in topics.items():
                    if 'Imu' in info['schema_name']:
                        imu_topic = topic
                        print(f"Auto-detected IMU topic: {imu_topic}")
                        break

            if lidar_topic is None and imu_topic is None:
                print("Error: Could not find PointCloud2 or Imu topics")
                sys.exit(1)

            # Second pass: parse CDR data directly
            lidar_frames = 0
            imu_msgs = 0
            mcap_data_queue.clear()

            f.seek(0)
            reader = make_reader(f)

            for schema, channel, message in reader.iter_messages():
                if max_frames > 0 and lidar_frames >= max_frames:
                    if channel.topic != imu_topic:
                        continue

                if channel.topic == lidar_topic:
                    proto_bytes = parse_cdr_pointcloud2_v2(message.data)
                    if proto_bytes:
                        mcap_data_queue.append((MSG_LIDAR_FRAME, proto_bytes))
                        lidar_frames += 1
                        if lidar_frames % 50 == 0:
                            print(f"  Processed {lidar_frames} LiDAR frames, {imu_msgs} IMU messages")

                elif imu_topic and channel.topic == imu_topic:
                    proto_bytes = parse_cdr_imu(message.data)
                    if proto_bytes:
                        mcap_data_queue.append((MSG_IMU_DATA, proto_bytes))
                        imu_msgs += 1

            print(f"\nTotal: {lidar_frames} LiDAR frames, {imu_msgs} IMU messages")

    except FileNotFoundError:
        print(f"Error: File not found: {filepath}")
        sys.exit(1)
    except Exception as e:
        print(f"Error loading MCAP: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)


# =============================================================================
# Topic listing
# =============================================================================

def list_topics(filepath: str):
    """List all topics in the MCAP file."""
    try:
        with open(filepath, 'rb') as f:
            reader = make_reader(f)

            topics = defaultdict(lambda: {'schema': '', 'count': 0})

            for schema, channel, message in reader.iter_messages():
                t = channel.topic
                topics[t]['schema'] = schema.name
                topics[t]['count'] += 1

            print(f"\nTopics in {filepath}:")
            print(f"{'Topic':<50} {'Type':<40} {'Count':<10}")
            print("-" * 100)
            for topic, info in sorted(topics.items()):
                print(f"{topic:<50} {info['schema']:<40} {info['count']:<10}")

    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)


def main():
    parser = argparse.ArgumentParser(description="MCAP to WebSocket Publisher (Protobuf)")
    parser.add_argument("mcap_file", help="Path to MCAP file")
    parser.add_argument("--ws-host", default="0.0.0.0", help="WebSocket host (default: 0.0.0.0)")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket port (default: 8765)")
    parser.add_argument("--lidar-topic", help="LiDAR topic (auto-detected if not specified)")
    parser.add_argument("--imu-topic", help="IMU topic (auto-detected if not specified)")
    parser.add_argument("--max-frames", type=int, default=-1, help="Max LiDAR frames to publish")
    parser.add_argument("--list-topics", action="store_true", help="List topics and exit")

    args = parser.parse_args()

    if args.list_topics:
        list_topics(args.mcap_file)
        return

    # Load MCAP data and convert to protobuf
    load_mcap(args.mcap_file, args.lidar_topic, args.imu_topic, args.max_frames)

    if not mcap_data_queue:
        print("No data to publish")
        sys.exit(1)

    print(f"Loaded {len(mcap_data_queue)} protobuf messages. Starting WebSocket server...")

    # Start WebSocket server
    asyncio.run(start_server(args.ws_host, args.ws_port))


# Global queue for (msg_type, proto_bytes) tuples
mcap_data_queue: list[tuple[int, bytes]] = []


if __name__ == "__main__":
    main()
