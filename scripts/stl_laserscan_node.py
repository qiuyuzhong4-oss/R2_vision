#!/usr/bin/env python3

import math
import struct
from pathlib import Path

import numpy as np
import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def load_binary_stl(path, scale):
    raw = Path(path).read_bytes()
    if len(raw) < 84:
        raise RuntimeError(f"STL file is too small: {path}")
    triangle_count = struct.unpack_from("<I", raw, 80)[0]
    expected_size = 84 + triangle_count * 50
    if expected_size != len(raw):
        raise RuntimeError(f"Only binary STL is supported, got unexpected size for {path}")

    triangles = np.empty((triangle_count, 3, 3), dtype=np.float64)
    offset = 84
    for i in range(triangle_count):
        values = struct.unpack_from("<9f", raw, offset + 12)
        triangles[i] = np.array(values, dtype=np.float64).reshape(3, 3) * scale
        offset += 50
    return triangles


def grow_mask(mask, iterations):
    iterations = max(0, int(iterations))
    height, width = mask.shape
    for _ in range(iterations):
        grown = mask.copy()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                src_y0 = max(0, -dy)
                src_y1 = min(height, height - dy)
                src_x0 = max(0, -dx)
                src_x1 = min(width, width - dx)
                dst_y0 = max(0, dy)
                dst_y1 = min(height, height + dy)
                dst_x0 = max(0, dx)
                dst_x1 = min(width, width + dx)
                grown[dst_y0:dst_y1, dst_x0:dst_x1] |= mask[src_y0:src_y1, src_x0:src_x1]
        mask = grown
    return mask


def mark_grid_point(mask, min_x, min_y, resolution, point):
    height, width = mask.shape
    ix = int(math.floor((float(point[0]) - min_x) / resolution))
    iy = int(math.floor((float(point[1]) - min_y) / resolution))
    if 0 <= ix < width and 0 <= iy < height:
        mask[iy, ix] = True


def mark_projected_edge(mask, min_x, min_y, resolution, start, end):
    xy_length = math.hypot(float(end[0] - start[0]), float(end[1] - start[1]))
    steps = max(1, int(math.ceil(xy_length / resolution)))
    for step in range(steps + 1):
        t = step / steps
        point = start * (1.0 - t) + end * t
        mark_grid_point(mask, min_x, min_y, resolution, point)


def mark_projected_triangle_outline(mask, min_x, min_y, resolution, tri):
    for start, end in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
        mark_projected_edge(mask, min_x, min_y, resolution, start, end)
    mark_grid_point(mask, min_x, min_y, resolution, tri.mean(axis=0))


def mark_slope_endpoint_and_side_masks(
    clear_mask,
    protected_mask,
    min_x,
    min_y,
    resolution,
    tri,
    normal,
    clear_slope_protect_vertical_enable,
    clear_slope_protect_min_z,
    clear_slope_end_max_z_delta,
    clear_slope_end_perpendicular_dot_max,
    clear_slope_side_parallel_dot_min,
):
    normal_z = float(normal[2])
    if abs(normal_z) <= 1e-9:
        return 0, 0

    slope_dir = np.array(
        [-float(normal[0]) / normal_z, -float(normal[1]) / normal_z],
        dtype=np.float64,
    )
    slope_len = float(np.linalg.norm(slope_dir))
    if slope_len <= 1e-9:
        return 0, 0
    slope_dir /= slope_len

    end_edges = 0
    side_edges = 0
    for start, end in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
        edge_xy = np.array([float(end[0] - start[0]), float(end[1] - start[1])], dtype=np.float64)
        edge_len = float(np.linalg.norm(edge_xy))
        if edge_len <= resolution * 0.5:
            continue

        edge_dir = edge_xy / edge_len
        alignment = abs(float(np.dot(edge_dir, slope_dir)))
        z_delta = abs(float(end[2] - start[2]))

        if z_delta <= clear_slope_end_max_z_delta and alignment <= clear_slope_end_perpendicular_dot_max:
            mark_projected_edge(clear_mask, min_x, min_y, resolution, start, end)
            end_edges += 1
        elif (
            clear_slope_protect_vertical_enable
            and z_delta > clear_slope_end_max_z_delta
            and max(float(start[2]), float(end[2])) >= clear_slope_protect_min_z
            and alignment >= clear_slope_side_parallel_dot_min
        ):
            mark_projected_edge(protected_mask, min_x, min_y, resolution, start, end)
            side_edges += 1

    return end_edges, side_edges


def fill_projected_triangle(mask, min_x, min_y, resolution, tri_xy):
    height, width = mask.shape
    x_min = float(tri_xy[:, 0].min())
    x_max = float(tri_xy[:, 0].max())
    y_min = float(tri_xy[:, 1].min())
    y_max = float(tri_xy[:, 1].max())
    ix0 = max(0, int(math.floor((x_min - min_x) / resolution)) - 1)
    ix1 = min(width - 1, int(math.floor((x_max - min_x) / resolution)) + 1)
    iy0 = max(0, int(math.floor((y_min - min_y) / resolution)) - 1)
    iy1 = min(height - 1, int(math.floor((y_max - min_y) / resolution)) + 1)
    if ix0 > ix1 or iy0 > iy1:
        return

    a = tri_xy[0]
    b = tri_xy[1]
    c = tri_xy[2]
    denom = ((b[1] - c[1]) * (a[0] - c[0])) + ((c[0] - b[0]) * (a[1] - c[1]))
    if abs(float(denom)) <= 1e-12:
        mark_projected_edge(mask, min_x, min_y, resolution, a, b)
        mark_projected_edge(mask, min_x, min_y, resolution, b, c)
        mark_projected_edge(mask, min_x, min_y, resolution, c, a)
        return

    eps = 1e-9
    for iy in range(iy0, iy1 + 1):
        y = min_y + (iy + 0.5) * resolution
        for ix in range(ix0, ix1 + 1):
            x = min_x + (ix + 0.5) * resolution
            w_a = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denom
            w_b = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / denom
            w_c = 1.0 - w_a - w_b
            if w_a >= -eps and w_b >= -eps and w_c >= -eps:
                mask[iy, ix] = True


def rasterize_stl_obstacles(
    stl_path,
    scale,
    resolution,
    obstacle_min_z,
    obstacle_max_z,
    vertical_normal_abs_z_max,
    vertical_span_min,
    dilate_cells,
    clear_slope_enable,
    clear_slope_normal_abs_z_min,
    clear_slope_normal_abs_z_max,
    clear_slope_min_z_span,
    clear_slope_dilate_cells,
    clear_slope_protect_vertical_enable,
    clear_slope_protect_min_z,
    clear_slope_max_z,
    clear_slope_mid_abs_z_min,
    clear_slope_mid_abs_z_max,
    clear_slope_end_max_z_delta,
    clear_slope_end_perpendicular_dot_max,
    clear_slope_side_parallel_dot_min,
):
    triangles = load_binary_stl(stl_path, scale)
    vertices = triangles.reshape(-1, 3)
    min_x = math.floor((float(vertices[:, 0].min()) - resolution) / resolution) * resolution
    min_y = math.floor((float(vertices[:, 1].min()) - resolution) / resolution) * resolution
    max_x = math.ceil((float(vertices[:, 0].max()) + resolution) / resolution) * resolution
    max_y = math.ceil((float(vertices[:, 1].max()) + resolution) / resolution) * resolution
    width = int(math.ceil((max_x - min_x) / resolution)) + 1
    height = int(math.ceil((max_y - min_y) / resolution)) + 1

    mask = np.zeros((height, width), dtype=bool)
    clear_mask = np.zeros((height, width), dtype=bool)
    protected_mask = np.zeros((height, width), dtype=bool)
    clear_slope_triangles = 0
    clear_slope_end_edges = 0
    protected_slope_side_edges = 0
    for tri in triangles:
        edge_a = tri[1] - tri[0]
        edge_b = tri[2] - tri[0]
        normal = np.cross(edge_a, edge_b)
        norm = float(np.linalg.norm(normal))
        if norm <= 1e-9:
            continue

        abs_normal_z = abs(float(normal[2] / norm))
        z_min = float(tri[:, 2].min())
        z_max = float(tri[:, 2].max())
        vertical_span = z_max - z_min
        if z_max < obstacle_min_z or z_min > obstacle_max_z:
            continue
        slope_clear_candidate = (
            clear_slope_enable
            and vertical_span >= clear_slope_min_z_span
            and z_max <= clear_slope_max_z
            and (
                clear_slope_normal_abs_z_min <= abs_normal_z <= clear_slope_normal_abs_z_max
                or clear_slope_mid_abs_z_min <= abs_normal_z < clear_slope_mid_abs_z_max
            )
        )
        if slope_clear_candidate:
            end_edges, side_edges = mark_slope_endpoint_and_side_masks(
                clear_mask=clear_mask,
                protected_mask=protected_mask,
                min_x=min_x,
                min_y=min_y,
                resolution=resolution,
                tri=tri,
                normal=normal,
                clear_slope_protect_vertical_enable=clear_slope_protect_vertical_enable,
                clear_slope_protect_min_z=clear_slope_protect_min_z,
                clear_slope_end_max_z_delta=clear_slope_end_max_z_delta,
                clear_slope_end_perpendicular_dot_max=clear_slope_end_perpendicular_dot_max,
                clear_slope_side_parallel_dot_min=clear_slope_side_parallel_dot_min,
            )
            clear_slope_triangles += 1
            clear_slope_end_edges += end_edges
            protected_slope_side_edges += side_edges

        if abs_normal_z > vertical_normal_abs_z_max:
            continue
        if vertical_span < vertical_span_min:
            continue

        mark_projected_triangle_outline(mask, min_x, min_y, resolution, tri)

    mask = grow_mask(mask, dilate_cells)
    clear_cells = int(clear_mask.sum())
    cleared_obstacle_cells = 0
    protected_obstacle_cells = 0
    if clear_slope_enable:
        clear_mask = grow_mask(clear_mask, clear_slope_dilate_cells)
        protected_mask = grow_mask(protected_mask, dilate_cells + clear_slope_dilate_cells)
        clear_cells = int(clear_mask.sum())
        protected_obstacle_cells = int((mask & clear_mask & protected_mask).sum())
        clearable_mask = clear_mask & ~protected_mask
        cleared_obstacle_cells = int((mask & clearable_mask).sum())
        mask &= ~clearable_mask

    ys, xs = np.where(mask)
    obstacle_xy = np.column_stack((
        min_x + (xs.astype(np.float64) + 0.5) * resolution,
        min_y + (ys.astype(np.float64) + 0.5) * resolution,
    ))
    clear_stats = {
        "clear_slope_triangles": clear_slope_triangles,
        "clear_slope_end_edges": clear_slope_end_edges,
        "protected_slope_side_edges": protected_slope_side_edges,
        "clear_cells": clear_cells,
        "cleared_obstacle_cells": cleared_obstacle_cells,
        "protected_obstacle_cells": protected_obstacle_cells,
    }
    return obstacle_xy, (min_x, min_y, max_x, max_y), int(mask.sum()), clear_stats


class StlLaserScanNode(Node):
    def __init__(self):
        super().__init__("stl_laserscan")

        self.declare_parameter("stl_path", "")
        self.declare_parameter("entity_name", "R2")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("stl_scale", 0.001)
        self.declare_parameter("grid_resolution", 0.03)
        self.declare_parameter("obstacle_min_z", 0.08)
        self.declare_parameter("obstacle_max_z", 2.2)
        self.declare_parameter("vertical_normal_abs_z_max", 0.25)
        self.declare_parameter("vertical_span_min", 0.05)
        self.declare_parameter("dilate_cells", 1)
        self.declare_parameter("clear_slope_enable", True)
        self.declare_parameter("clear_slope_normal_abs_z_min", 0.5)
        self.declare_parameter("clear_slope_normal_abs_z_max", 0.98)
        self.declare_parameter("clear_slope_mid_abs_z_min", 0.25)  # Secondary range to clear ramp end transitions
        self.declare_parameter("clear_slope_mid_abs_z_max", 0.6)
        self.declare_parameter("clear_slope_min_z_span", 0.05)
        self.declare_parameter("clear_slope_dilate_cells", 4)
        self.declare_parameter("clear_slope_protect_vertical_enable", True)
        self.declare_parameter("clear_slope_protect_min_z", 0.12)
        self.declare_parameter("clear_slope_max_z", 0.65)
        self.declare_parameter("clear_slope_end_max_z_delta", 0.08)
        self.declare_parameter("clear_slope_end_perpendicular_dot_max", 0.35)
        self.declare_parameter("clear_slope_side_parallel_dot_min", 0.85)
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("angle_min", -math.pi)
        self.declare_parameter("angle_max", math.pi)
        self.declare_parameter("angle_increment", 0.0043)
        self.declare_parameter("range_min", 0.45)
        self.declare_parameter("range_max", 17.5)
        self.declare_parameter("use_inf", True)

        self.entity_name = self.get_parameter("entity_name").value
        self.frame_id = self.get_parameter("frame_id").value
        self.angle_min = float(self.get_parameter("angle_min").value)
        self.angle_max = float(self.get_parameter("angle_max").value)
        self.angle_increment = float(self.get_parameter("angle_increment").value)
        self.range_min = float(self.get_parameter("range_min").value)
        self.range_max = float(self.get_parameter("range_max").value)
        self.use_inf = bool(self.get_parameter("use_inf").value)
        self.bin_count = int(math.ceil((self.angle_max - self.angle_min) / self.angle_increment))
        self.pose = None

        stl_path = self.get_parameter("stl_path").value
        self.obstacles, bounds, obstacle_cells, clear_stats = rasterize_stl_obstacles(
            stl_path=stl_path,
            scale=float(self.get_parameter("stl_scale").value),
            resolution=float(self.get_parameter("grid_resolution").value),
            obstacle_min_z=float(self.get_parameter("obstacle_min_z").value),
            obstacle_max_z=float(self.get_parameter("obstacle_max_z").value),
            vertical_normal_abs_z_max=float(self.get_parameter("vertical_normal_abs_z_max").value),
            vertical_span_min=float(self.get_parameter("vertical_span_min").value),
            dilate_cells=int(self.get_parameter("dilate_cells").value),
            clear_slope_enable=bool(self.get_parameter("clear_slope_enable").value),
            clear_slope_normal_abs_z_min=float(self.get_parameter("clear_slope_normal_abs_z_min").value),
            clear_slope_normal_abs_z_max=float(self.get_parameter("clear_slope_normal_abs_z_max").value),
            clear_slope_min_z_span=float(self.get_parameter("clear_slope_min_z_span").value),
            clear_slope_dilate_cells=int(self.get_parameter("clear_slope_dilate_cells").value),
            clear_slope_protect_vertical_enable=bool(
                self.get_parameter("clear_slope_protect_vertical_enable").value),
            clear_slope_protect_min_z=float(self.get_parameter("clear_slope_protect_min_z").value),
            clear_slope_max_z=float(self.get_parameter("clear_slope_max_z").value),
            clear_slope_mid_abs_z_min=float(self.get_parameter("clear_slope_mid_abs_z_min").value),
            clear_slope_mid_abs_z_max=float(self.get_parameter("clear_slope_mid_abs_z_max").value),
            clear_slope_end_max_z_delta=float(self.get_parameter("clear_slope_end_max_z_delta").value),
            clear_slope_end_perpendicular_dot_max=float(
                self.get_parameter("clear_slope_end_perpendicular_dot_max").value),
            clear_slope_side_parallel_dot_min=float(self.get_parameter("clear_slope_side_parallel_dot_min").value),
        )
        self.get_logger().info(
            "Loaded STL scan obstacles: cells=%d points=%d bounds=(%.2f, %.2f)-(%.2f, %.2f), "
            "slope_clear_triangles=%d slope_clear_end_edges=%d protected_slope_side_edges=%d "
            "slope_clear_cells=%d cleared_obstacle_cells=%d protected_obstacle_cells=%d"
            % (
                obstacle_cells,
                len(self.obstacles),
                bounds[0],
                bounds[1],
                bounds[2],
                bounds[3],
                clear_stats["clear_slope_triangles"],
                clear_stats["clear_slope_end_edges"],
                clear_stats["protected_slope_side_edges"],
                clear_stats["clear_cells"],
                clear_stats["cleared_obstacle_cells"],
                clear_stats["protected_obstacle_cells"],
            )
        )

        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.state_sub = self.create_subscription(
            ModelStates,
            "/gazebo/model_states",
            self.model_states_callback,
            10,
        )

        rate = max(1.0, float(self.get_parameter("publish_rate").value))
        self.timer = self.create_timer(1.0 / rate, self.publish_scan)

    def model_states_callback(self, msg):
        try:
            index = msg.name.index(self.entity_name)
        except ValueError:
            return
        pose = msg.pose[index]
        self.pose = (
            float(pose.position.x),
            float(pose.position.y),
            yaw_from_quaternion(pose.orientation),
        )

    def publish_scan(self):
        if self.pose is None:
            return

        robot_x, robot_y, robot_yaw = self.pose
        dx = self.obstacles[:, 0] - robot_x
        dy = self.obstacles[:, 1] - robot_y
        ranges = np.hypot(dx, dy)
        valid = (ranges >= self.range_min) & (ranges <= self.range_max)
        if not np.any(valid):
            scan_ranges = np.full(self.bin_count, math.inf if self.use_inf else self.range_max, dtype=np.float32)
        else:
            local_angles = np.arctan2(dy[valid], dx[valid]) - robot_yaw
            local_angles = (local_angles + math.pi) % (2.0 * math.pi) - math.pi
            indices = np.floor((local_angles - self.angle_min) / self.angle_increment).astype(np.int32)
            valid_indices = (indices >= 0) & (indices < self.bin_count)
            scan_ranges = np.full(self.bin_count, math.inf if self.use_inf else self.range_max, dtype=np.float32)
            np.minimum.at(scan_ranges, indices[valid_indices], ranges[valid][valid_indices])

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = self.angle_min
        msg.angle_max = self.angle_max
        msg.angle_increment = self.angle_increment
        msg.scan_time = 0.1
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = scan_ranges.tolist()
        self.scan_pub.publish(msg)


def main():
    rclpy.init()
    node = StlLaserScanNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
