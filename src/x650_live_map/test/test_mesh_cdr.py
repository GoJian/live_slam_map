"""The raw mesh parser against messages serialized by ROS itself."""
import numpy as np
import pytest

from x650_live_map import mesh_cdr

rclpy_ser = pytest.importorskip("rclpy.serialization")
msgs = pytest.importorskip("nvblox_msgs.msg")


def make(frame="odom", blocks=((1, -2, 3), (0, 0, 0)), clear=False):
    from geometry_msgs.msg import Point32
    m = msgs.Mesh()
    m.header.frame_id = frame
    m.header.stamp.sec, m.header.stamp.nanosec = 1797332889, 500_000_000
    m.block_size_m = 0.8
    m.clear = clear
    for k, (x, y, z) in enumerate(blocks):
        m.block_indices.append(msgs.Index3D(x=x, y=y, z=z))
        b = msgs.MeshBlock()
        if k == 0:
            b.vertices = [Point32(x=0.1 * i, y=-0.2 * i, z=1.5) for i in range(5)]
            b.normals = list(b.vertices)
            b.triangles = [0, 1, 2, 2, 3, 4]
        m.blocks.append(b)
    return rclpy_ser.serialize_message(m)


@pytest.mark.parametrize("frame", ["odom", "o", "map_frame_long_name"])
def test_parse_matches_message(frame):
    me = mesh_cdr.parse(make(frame))
    assert me.frame_id == frame and me.block_size == pytest.approx(0.8)
    assert me.stamp == pytest.approx(1797332889.5)
    assert me.indices.tolist() == [[1, -2, 3], [0, 0, 0]]
    assert me.vertices[0].shape == (5, 3) and np.allclose(me.vertices[0][4], [0.4, -0.8, 1.5])
    assert me.triangles[0].tolist() == [0, 1, 2, 2, 3, 4]
    assert len(me.vertices[1]) == 0                      # deleted block
    assert me.clear is False


def test_clear_flag_and_empty_message():
    me = mesh_cdr.parse(make(blocks=(), clear=True))
    assert me.clear is True and len(me.indices) == 0


def test_truncated_buffer_raises():
    with pytest.raises(ValueError):
        mesh_cdr.parse(make()[:60])
