#!/usr/bin/env python3
"""Render the camera-to-drive architecture with time-aligned archive examples."""

import argparse
from collections import defaultdict
from contextlib import closing
import math
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import patheffects
from matplotlib.colors import LinearSegmentedColormap, ListedColormap
from PIL import Image as PILImage, ImageOps
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrowPatch, PathPatch, Polygon, Rectangle
from matplotlib.path import Path as PlotPath
import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image, LaserScan
from tf2_msgs.msg import TFMessage
from ultralytics import YOLO

from bag_sqlite import bag_messages, bag_metadata
from render_archive_figures import rgb_image
from replay_scan_filter import MODEL_DIR, ReplayScan


FIGURE = Path(__file__).resolve().parents[1] / "manuscript/figures/pipeline.pdf"
TOPICS = {"/camera/image_raw": Image, "/scan": LaserScan,
          "/local_costmap/costmap": OccupancyGrid, "/local_plan": NavPath,
          "/odom": Odometry, "/tf": TFMessage}
INK, MUTED, TEAL = "#1a3440", "#47616d", "#08756e"
GOLD, AMBER = "#ffbf56", "#ad6324"
NOTE = {"fontsize": 7.2, "color": MUTED}

def header_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_snapshot(bag, seconds, timing=None):
    info = bag_metadata(bag)
    start = info["starting_time"]["nanoseconds_since_epoch"]
    target = start + round(seconds * 1e9)
    messages = defaultdict(list)
    window = (target - 1_000_000_000, target + 1_000_000_000)
    for stamp, topic, payload in bag_messages(bag, info, TOPICS, window):
        messages[topic].append((stamp, deserialize_message(payload, TOPICS[topic])))
    if any(not messages[topic] for topic in TOPICS):
        missing = ", ".join(topic for topic in TOPICS if not messages[topic])
        raise ValueError(f"{bag.name}: missing {missing} near {seconds:g} s")

    scans = {header_ns(scan): scan for _, scan in messages["/scan"]}
    matches = [(time, image, scans[header_ns(image)])
               for time, image in messages["/camera/image_raw"]
               if target <= time and header_ns(image) in scans]
    if not matches:
        raise ValueError(f"{bag.name}: no exact RGB/scan acquisition match after {seconds:g} s")
    time, image, scan = matches[0]
    nearby = []
    elapsed = (time - start) / 1e9
    print(f"{bag.name}: RGB at {elapsed:.3f} s ({time} ns); matching acquisition {header_ns(image)} ns")
    if timing is not None:
        timing.update(rgb_elapsed_s=round(elapsed, 6), acquisition_ns=header_ns(image))
    for topic in ("/local_costmap/costmap", "/local_plan", "/odom"):
        stamp, msg = min(messages[topic], key=lambda row: abs(row[0] - time))
        if abs(stamp - time) > 300_000_000:
            raise ValueError(f"{bag.name}: {topic} is more than 300 ms from the RGB recorder time")
        offset_ms = (stamp - time) / 1e6
        if timing is not None:
            timing[topic + "_minus_rgb_ms"] = round(offset_ms, 3)
        print(f"{topic}: {offset_ms:+.1f} ms from the RGB recorder time")
        nearby.append(msg)

    costmap, path, odom = nearby
    if path.header.frame_id != costmap.header.frame_id:
        raise ValueError("the local path and costmap must share a frame")
    transform = None
    if odom.header.frame_id != costmap.header.frame_id:
        transforms = [tf for _, entry in messages["/tf"] for tf in entry.transforms
                      if tf.header.frame_id == costmap.header.frame_id and tf.child_frame_id == odom.header.frame_id]
        if not transforms:
            raise ValueError("no recorded transform from the odometry frame to the costmap frame")
        transform = min(transforms, key=lambda tf: abs(header_ns(tf) - header_ns(odom))).transform
    return np.asarray(rgb_image(image)), scan, costmap, path, odom, transform


def scan_offset(bag):
    info = bag_metadata(bag)
    start = info["starting_time"]["nanoseconds_since_epoch"]
    offsets = set()
    with closing(bag_messages(bag, info, ("/tf", "/tf_static"), (start, start + 15_000_000_000))) as records:
        for _, _, payload in records:
            for tf in deserialize_message(payload, TFMessage).transforms:
                if (tf.header.frame_id, tf.child_frame_id) != ("base_link", "lidar_link"):
                    continue
                p, q = tf.transform.translation, tf.transform.rotation
                if (q.x, q.y, q.z, abs(q.w)) != (0., 0., 0., 1.):
                    raise ValueError("expected parallel base and scan axes")
                offsets.add((p.y, p.x))
    if len(offsets) != 1:
        raise ValueError("expected one recorded base-to-scan offset")
    return offsets.pop()


def boundary_sample(rgb, scan):
    replay = ReplayScan()
    model = YOLO(str(MODEL_DIR / "best_openvino_model"), task="segment")
    floor = replay.segment_floor(model, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    rows = np.where(floor[replay.y_min_scan:] == 0, replay.row_indices, -1).max(axis=0)
    columns = np.flatnonzero(rows >= 0)
    ranges = np.asarray(scan.ranges)
    if ranges.size != replay.num_channels:
        raise ValueError("the recorded scan and deployed lookup table have different channel counts")
    # The ROS LaserScan reverses the LUT channels so that positive bearing is left.
    bins = ranges.size - 1 - replay.col_to_ch_lut[columns]
    distances = replay.distance_lut[rows[columns], columns]
    minimum = np.full(ranges.size, np.inf)
    np.minimum.at(minimum, bins, distances)
    eligible = (np.isfinite(distances) & (distances == minimum[bins]) &
                (ranges[bins] >= scan.range_min) & (ranges[bins] <= scan.range_max))
    visible = np.flatnonzero(eligible)
    if not floor.any() or not visible.size:
        raise ValueError("choose an image with a visible floor and a boundary contributing to the recorded scan")
    central = visible[np.abs(columns[visible] - floor.shape[1] / 2) <= .17 * floor.shape[1]]
    region = central if central.size else visible
    selected = region[np.argmin(distances[region])]
    u, v, channel = int(columns[selected]), int(rows[columns[selected]]), int(bins[selected])
    raw = float(distances[selected])
    print(f"LUT pixel ({u}, {v}) -> scan bin {channel}: {raw:.3f} m before filtering; {ranges[channel]:.3f} m recorded")
    return floor, rows, replay.y_min_scan, u, v, channel, raw


def yaw(orientation):
    q = orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def costmap_in_robot_frame(costmap, path, odom, transform):
    if not path.poses:
        raise ValueError("the selected local path is empty")
    pose = odom.pose.pose
    robot_x, robot_y = pose.position.x, pose.position.y
    pose_yaw = yaw(pose.orientation)
    if transform is not None:
        turn = yaw(transform.rotation)
        a, b = math.cos(turn), math.sin(turn)
        robot_x, robot_y = (a * robot_x - b * robot_y + transform.translation.x,
                            b * robot_x + a * robot_y + transform.translation.y)
        pose_yaw += turn
    c, s = math.cos(pose_yaw), math.sin(pose_yaw)

    def relative(world_x, world_y):
        dx, dy = world_x - robot_x, world_y - robot_y
        return -s * dx + c * dy, c * dx + s * dy

    info = costmap.info
    origin = info.origin
    gx, gy = np.meshgrid(np.arange(info.width + 1) * info.resolution,
                         np.arange(info.height + 1) * info.resolution)
    a, b = math.cos(yaw(origin.orientation)), math.sin(yaw(origin.orientation))
    x, y = relative(origin.position.x + a * gx - b * gy, origin.position.y + b * gx + a * gy)
    cost = np.asarray(costmap.data).reshape(info.height, info.width)
    px, py = relative(np.array([p.pose.position.x for p in path.poses]),
                      np.array([p.pose.position.y for p in path.poses]))
    return x, y, cost, px, py


def scene_panel(figure, rgb, floor, rows, band, u, v):
    scale_x, scale_y = rgb.shape[1] / floor.shape[1], rgb.shape[0] / floor.shape[0]
    px, py = (u + .5) * scale_x - .5, (v + .5) * scale_y - .5
    # Use the same crop in both panels; all inference and bin selection use the full frame.
    height, width = rgb.shape[:2]
    crop_width = .8 * width
    crop_height = min(height, crop_width * (.217 * 3.70) / (.296 * 5.14))
    left = np.clip(px - crop_width / 2, 0, width - crop_width)
    top = np.clip(py - .83 * crop_height, 0, height - crop_height)
    for y, segmented in ((.574, False), (.293, True)):
        axis = figure.add_axes((.021, y, .296, .217))
        if segmented:
            axis.add_patch(Rectangle((-.5, -.5), width, height, facecolor=INK, edgecolor="none"))
            # Draw each horizontal run at its exact mask pixel edges as one filled vector path.
            edges = np.diff(np.pad(floor.astype("int8"), ((0, 0), (1, 1))), axis=1)
            row, start = np.nonzero(edges == 1)
            _, stop = np.nonzero(edges == -1)
            x0, x1 = start * scale_x - .5, stop * scale_x - .5
            y0, y1 = row * scale_y - .5, (row + 1) * scale_y - .5
            rectangles = np.stack([np.column_stack((x0, y0)), np.column_stack((x1, y0)),
                                   np.column_stack((x1, y1)), np.column_stack((x0, y1))], axis=1)
            axis.add_patch(PathPatch(PlotPath.make_compound_path_from_polys(rectangles),
                                     facecolor="#80c6b5", edgecolor="none"))
            cols = np.flatnonzero(rows >= 0)
            axis.scatter((cols + .5) * scale_x - .5, (rows[cols] + .5) * scale_y - .5,
                         color="#ffe1a0", s=.9, linewidth=0)
            axis.axhline(band * scale_y, lw=.6, ls=(0, (4, 3)), color="white", alpha=.8)
        else:
            axis.imshow(rgb)
        axis.scatter(px, py, s=29, facecolor="none", edgecolor=INK, linewidth=2, zorder=4)
        axis.scatter(px, py, s=29, facecolor="none", edgecolor=GOLD, linewidth=1.05, zorder=5)
        axis.set(xlim=(left, left + crop_width), ylim=(top + crop_height, top))
        axis.set_axis_off()
    figure.text(.025, .812, "RGB image", **NOTE)
    figure.text(.025, .54, "YOLO11 floor mask", **NOTE)
    swatch(figure, .027, .253, "#80c6b5", "Floor")
    swatch(figure, .150, .253, INK, "Non-floor")


def swatch(figure, x, y, color, label):
    figure.add_artist(Rectangle((x, y-.009), .017, .018, transform=figure.transFigure,
                                facecolor=color, edgecolor=MUTED, linewidth=.35))
    figure.text(x+.024, y, label, va="center", **NOTE)


def projection_panel(figure, raw, bearing):
    ax = figure.add_axes((.353, .60, .292, .185), xlim=(0, 1), ylim=(0, 1))
    ax.set_axis_off()
    ax.add_patch(Rectangle((0, .27), 1, .10, color="#ecf2ee"))
    ax.plot([0, 1], [.37, .37], lw=.9, color="#759789")
    ax.plot([.17, .17], [.37, .81], lw=.8, ls="--", c=MUTED)
    ax.add_patch(Rectangle((.033, .74), .09, .16, color=INK))
    ax.add_patch(Polygon([(.125, .79), (.176, .75), (.176, .88), (.125, .84)], color=INK))
    ax.plot([.176, .86], [.811, .37], color=AMBER, lw=1.2)
    ax.scatter(.86, .37, s=31, color=GOLD, edgecolor=INK, linewidth=.8, zorder=4)
    ax.text(.52, .77, f"{bearing:+.1f}°", size=7.4, color=INK)
    ax.text(.075, .51, r"$h$", size=8, color=INK)
    ax.annotate("", xy=(.86, .12), xytext=(.17, .12),
                arrowprops={"arrowstyle": "<->", "color": MUTED, "lw": .8, "shrinkA": 0, "shrinkB": 0})
    ax.text(.515, .12, f"{raw:.2f} m", ha="center", va="center", fontsize=8.5, color=INK,
            weight="semibold", bbox={"facecolor":"white","edgecolor":"none","pad":1.7})
    figure.text(.351, .812, r"LUT: $u$ → bearing, $v$ → forward", fontsize=6.9, color=MUTED)
    figure.text(.351, .54, "Temporal filter → /scan", **NOTE)


def scan_panel(figure, scan, channel):
    ax = figure.add_axes((.345, .275, .302, .255))
    angle = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
    ranges = np.asarray(scan.ranges)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    view = np.linspace(scan.angle_min, scan.angle_max, 100)
    # Lateral coordinates are positive to the robot's left in both plan views.
    ax.fill(np.r_[0, 4.6*np.sin(view), 0], np.r_[0, 4.6*np.cos(view), 0], color="#edf3f5")
    for distance in (2, 4):
        ax.plot(distance*np.sin(view), distance*np.cos(view), lw=.65, color="#acc2c7")
    ax.plot([0, 0], [0, 4.6], lw=.6, ls=(0, (2, 3)), color="#a4b9bf")
    ax.scatter(ranges[valid]*np.sin(angle[valid]), ranges[valid]*np.cos(angle[valid]),
               s=5, color="#315f72", edgecolor="none")
    left, forward = ranges[channel]*np.sin(angle[channel]), ranges[channel]*np.cos(angle[channel])
    ax.plot([0, left], [0, forward], color=AMBER, lw=1)
    ax.scatter(left, forward, color=GOLD, edgecolor=INK, s=34, linewidth=.8, zorder=5)
    ax.scatter(0, 0, color=INK, marker="^", s=16, zorder=4)
    ax.annotate(f"{ranges[channel]:.2f} m", (left, forward), xytext=(9, -7), textcoords="offset points",
                fontsize=7.6, weight="bold", color=INK,
                path_effects=[patheffects.withStroke(linewidth=2, foreground="white")])
    ax.set(xlim=(2.85, -2.85), ylim=(-.3, 4.8), aspect="equal")
    ax.set_axis_off()
    figure.text(.351, .252, "2-frame entry and clearing", **NOTE)
    figure.text(.351, .218, r"Range EMA, $\alpha=0.6$", **NOTE)
    return left, forward


def navigation_panel(figure, grid, path, odom, transform, endpoint):
    x, y, cost, px, py = costmap_in_robot_frame(grid, path, odom, transform)
    ax = figure.add_axes((.683, .37, .303, .42))
    cmap = LinearSegmentedColormap.from_list("local_cost", ("#f3f3ee", "#d7dde0", "#96acb7", "#546981", "#263a52"))
    levels = cmap(np.linspace(0, 1, 101))
    levels[99] = matplotlib.colors.to_rgba("#5e587d")
    levels[100] = matplotlib.colors.to_rgba("#202f43")
    cmap = ListedColormap(levels)
    ax.set_facecolor("#fff")
    ax.pcolormesh(x, y, np.ma.masked_less(cost, 0), cmap=cmap, vmin=0, vmax=100, rasterized=True)
    ax.plot(px, py, lw=1.8, color=TEAL, path_effects=[patheffects.withStroke(linewidth=3, foreground="white")])
    ax.scatter(*endpoint, s=38, color=GOLD, edgecolor=INK, linewidth=.9, zorder=4)
    ax.scatter(0, 0, marker="^", s=29, color=INK, edgecolor="white", linewidth=.55, zorder=5)
    ax.set(xlim=(1.85, -1.85), ylim=(-.45, 3.22), aspect="equal", xticks=[], yticks=[])
    for spine in ax.spines.values():
        spine.set(edgecolor="#becad0", linewidth=.55)
    halo = [patheffects.withStroke(linewidth=2.4, foreground="white")]
    ax.plot([1.61, .61], [-.24, -.24], lw=1.25, color=INK, path_effects=halo)
    ax.text(1.11, -.13, "1 m", ha="center", va="bottom", size=6.8, color=INK, path_effects=halo)
    figure.text(.682, .812, "Robot-frame costmap", **NOTE)
    figure.add_artist(Line2D([.689, .722], [.328, .328], transform=figure.transFigure, lw=2.3, color=TEAL))
    figure.text(.737, .328, "Path", va="center", **NOTE)
    figure.add_artist(Line2D([.839], [.328], transform=figure.transFigure, marker="^",
                             markersize=4, markerfacecolor=INK, markeredgecolor=INK))
    figure.text(.859, .328, "Robot", va="center", **NOTE)
    swatch(figure, .685, .276, levels[0], "Free")
    swatch(figure, .839, .276, levels[56], "Graded")
    swatch(figure, .685, .233, levels[99], "Inscribed")
    swatch(figure, .839, .233, levels[100], "Lethal")


def platform_photo(figure):
    photo = (Path(__file__).resolve().parents[2] / "IJCAS/ICCAS/IJCAS/paper/experiment2_setup.jpeg")
    with PILImage.open(photo) as source:
        archived = ImageOps.exif_transpose(source).convert("RGB")
    if archived.size != (4032, 3024):
        raise ValueError("unexpected archived hall setup photograph")
    crop = archived.crop((3300, 970, 3780, 1560))
    shadow_lift = [round(255 * (level / 255) ** .75) for level in range(256)]
    ax = figure.add_axes((.807, .010, .175, .192))
    ax.imshow(crop.point(shadow_lift * 3))
    ax.set_axis_off()



def draw(rgb, scan, grid, path, odom, transform, destination, *, offset):
    figure = plt.figure(figsize=(5.14, 3.70), facecolor="white")
    floor, rows, band, u, v, channel, raw = boundary_sample(rgb, scan)
    for x, title in ((.019, "(a)  Floor boundary"), (.35, "(b)  Virtual scan"), (.683, "(c)  Navigation")):
        figure.add_artist(Line2D([x, x + .297], [.949, .949], transform=figure.transFigure, lw=1.4, color=INK))
        figure.text(x, .872, title, fontsize=9.2, weight="bold", color=INK)
    for x in (.333, .666):
        figure.add_artist(Line2D([x, x], [.233, .835], transform=figure.transFigure, lw=.5, color="#cbd6d9"))
    scene_panel(figure, rgb, floor, rows, band, u, v)
    projection_panel(figure, raw, math.degrees(scan.angle_min + channel * scan.angle_increment))
    left, forward = scan_panel(figure, scan, channel)
    endpoint = (left + offset[0], forward + offset[1])
    navigation_panel(figure, grid, path, odom, transform, endpoint)
    print(f"Selected base-frame endpoint: lateral {endpoint[0]:.3f} m, forward {endpoint[1]:.3f} m")
    for x in (.327, .66):
        figure.add_artist(FancyArrowPatch((x-.013, .896), (x+.013, .896), transform=figure.transFigure,
                          arrowstyle="-|>", mutation_scale=7, lw=.7, color=MUTED))
    figure.add_artist(Rectangle((.019, .025), .961, .171, transform=figure.transFigure,
                                facecolor="#edf3f3", edgecolor="none", zorder=0))
    platform_photo(figure)
    for x, label in ((.038, "Goal"), (.187, "Planner + controller"), (.663, "OMO-R1")):
        figure.text(x, .125, label, color=INK, weight="semibold", fontsize=8)
    for a, b in ((.112, .178), (.485, .652)):
        figure.add_artist(FancyArrowPatch((a, .14), (b, .14), transform=figure.transFigure,
                          arrowstyle="-|>", color=INK, mutation_scale=8, lw=.85))
    figure.text(.566, .152, "/cmd_vel", ha="center", color=INK, fontsize=6.9)
    figure.add_artist(Line2D([.722, .722, .34], [.111, .057, .057], transform=figure.transFigure,
                             color=TEAL, lw=.85))
    figure.add_artist(FancyArrowPatch((.34, .055), (.34, .112), transform=figure.transFigure,
                      arrowstyle="-|>", color=TEAL, mutation_scale=8, lw=.85))
    figure.text(.529, .047, "Wheel odometry + TF", ha="center", fontsize=7, color=TEAL,
                bbox={"facecolor":"#edf3f3","edgecolor":"none","pad":1.5})
    destination.parent.mkdir(parents=True, exist_ok=True)
    with plt.rc_context({"pdf.fonttype": 42}):
        figure.savefig(destination, dpi=330, metadata={"Title": "V-LiDAR perception and local navigation",
                                                     "CreationDate": None})
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("seconds", type=float, help="recorder offset in seconds")
    parser.add_argument("--output", type=Path, default=FIGURE)
    parser.add_argument("--expect-stamp", type=int, help="verify the shared RGB and scan acquisition time in ns")
    args = parser.parse_args()
    snapshot = read_snapshot(args.bag, args.seconds)
    if args.expect_stamp is not None and header_ns(snapshot[1]) != args.expect_stamp:
        parser.error("acquisition stamp differs from the selected paper frame")
    draw(*snapshot, args.output, offset=scan_offset(args.bag))


if __name__ == "__main__":
    main()
