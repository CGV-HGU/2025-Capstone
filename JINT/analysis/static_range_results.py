"""Summarize single-channel, tape-referenced measurements from the four hall placements."""

import argparse
import csv
import math
from pathlib import Path
from statistics import mean, median

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from bag_sqlite import bag_messages, bag_metadata
from paired_field_results import nonnegative
from recompute_numeric_supplement import write_rows
from scan_recorder_timing import IMAGE, SCAN, TOPIC_TYPES, header_timestamp


LAYOUTS = {"hall_range_01": (2.5, 0), "hall_range_02": (3, 0),
           "hall_range_03": (4, 0), "hall_range_04": (3, 20)}
STATS = ("scan_bin_index", "scan_bin_bearing_deg", "total_scans", "valid_scans",
         "unstamped_scans", "rgb_matched_scans", "median_scan_m", "signed_error_m",
         "mean_signed_error_m", "mae_m", "min_scan_m", "q1_scan_m", "q3_scan_m", "max_scan_m")


def scan_window(directory, bearing):
    info = bag_metadata(directory)
    for topic in info["topics_with_message_count"]:
        meta = topic["topic_metadata"]
        if meta["name"] in TOPIC_TYPES and (meta["type"] != TOPIC_TYPES[meta["name"]]
                                            or meta["serialization_format"] != "cdr"):
            raise ValueError(f"{directory}: unexpected type or encoding on {meta['name']}")
    start = info["starting_time"]["nanoseconds_since_epoch"]
    window = (start + 2_000_000_000, start + 12_000_000_000)
    seen, rgb, valid = set(), set(), []
    channel, angle, unstamped = None, None, 0
    for _, topic, payload in bag_messages(directory, info, (IMAGE, SCAN), window):
        stamp = header_timestamp(payload)
        if topic == IMAGE:
            if stamp > 0:
                rgb.add(stamp)
            continue
        if stamp <= 0:
            unstamped += 1
            continue
        if stamp in seen:
            continue
        seen.add(stamp)
        scan = deserialize_message(payload, LaserScan)
        if not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
            raise ValueError(f"{directory}: invalid scan increment")
        idx = round((math.radians(bearing) - scan.angle_min) / scan.angle_increment)
        if not 0 <= idx < len(scan.ranges):
            raise ValueError(f"{directory}: direction {bearing} outside recorded scan")
        actual = math.degrees(scan.angle_min + idx * scan.angle_increment)
        if channel is not None and (channel != idx or abs(actual - angle) > 1e-4):
            raise ValueError(f"{directory}: scan geometry changed inside the window")
        channel, angle = idx, actual
        value = scan.ranges[idx]
        if math.isfinite(value) and scan.range_min <= value <= scan.range_max:
            valid.append(value)
    stats = dict(scan_bin_index=channel, scan_bin_bearing_deg=angle, total_scans=len(seen),
                 valid_scans=len(valid), unstamped_scans=unstamped, rgb_matched_scans=len(seen & rgb))
    full_window = info["duration"]["nanoseconds"] >= 12_000_000_000
    return stats, valid, full_window


def summarize(sheet, bags):
    with sheet.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {"scene_id", "nominal_distance_m", "target_bearing_deg", "tape_distance_m",
                    "configuration_id", "rgb_alignment", "bag_id", "analysis_start_s", "analysis_end_s"}
        headers = reader.fieldnames or []
        if not required <= set(headers) or len(set(headers)) != len(headers):
            raise ValueError("missing or duplicate static field-sheet columns")
        entries = list(reader)
    if any(None in row or None in row.values() for row in entries):
        raise ValueError("wrong number of cells on the static sheet")
    if len(entries) != len(LAYOUTS) or {r["scene_id"] for r in entries} != set(LAYOUTS):
        raise ValueError("retain all four planned scene IDs, including missing placements")
    used, results = set(), []
    for row in entries:
        scene = row["scene_id"]
        nominal, bearing = LAYOUTS[scene]
        if (float(row["nominal_distance_m"]), float(row["target_bearing_deg"]),
                float(row["analysis_start_s"]), float(row["analysis_end_s"])) != (nominal, bearing, 2, 12):
            raise ValueError(f"{scene}: planned geometry or analysis window changed")
        tape = nonnegative(row["tape_distance_m"].strip())
        alignment = row["rgb_alignment"].strip() or "unknown"
        if alignment not in {"yes", "no", "unknown"} or tape == 0:
            raise ValueError(f"{scene}: use positive tape distance and yes/no/unknown RGB alignment")
        result = dict(scene_id=scene, target_bearing_deg=bearing, nominal_distance_m=nominal,
                      tape_distance_m=tape, rgb_alignment=alignment,
                      configuration_id=row["configuration_id"].strip(), status="no bag")
        result.update(dict.fromkeys(STATS))
        results.append(result)
        bag_id = row["bag_id"].strip()
        if not bag_id:
            continue
        directory = (bags / Path(bag_id).expanduser()).resolve()
        if directory in used:
            raise ValueError(f"{scene}: the same bag is assigned to two placements")
        used.add(directory)
        stats, values, full_window = scan_window(directory, bearing)
        result.update(stats)
        if values:
            result["median_scan_m"] = median(values)
            q1, q3 = np.percentile(values, [25, 75], method="linear")
            result.update(min_scan_m=min(values), q1_scan_m=q1, q3_scan_m=q3, max_scan_m=max(values))
        if not full_window:
            result["status"] = "short window"
        elif not stats["total_scans"]:
            result["status"] = "no stamped scans"
        elif not values:
            result["status"] = "no valid range"
        elif not stats["rgb_matched_scans"] or alignment != "yes":
            result["status"] = "RGB unverified"
        elif tape is None:
            result["status"] = "no tape distance"
        else:
            errors = [v - tape for v in values]
            result.update(status="assessed", signed_error_m=median(values) - tape,
                          mean_signed_error_m=mean(errors), mae_m=mean(map(abs, errors)))
    if not used:
        raise ValueError("no bag recorded on the static sheet")
    return results


def number(value):
    return "---" if value is None else f"{value:.3f}"


def table(rows):
    lines = [r"\subsection{Static range at the reference hall}",
             r"Each placement used the nearest angular channel throughout seconds 2--12 "
             r"(end excluded) of its recording. Counts use distinct positive scan acquisition "
             r"timestamps. Tape distances were measured radially from the floor projection of the lens. "
             r"Bias and mean absolute error (MAE) use the finite in-range returns for each "
             r"placement with verified target alignment. Successive scans share the same setup.",
             r"\begin{table}[htbp]\centering\small",
             r"\caption{Stationary target measurements. Distances and errors are in metres. "
             r"Counts give valid returns over distinct stamped scans.}\label{tab:static-range}",
             r"\begin{tabular}{@{}lrrrrrl@{}}\toprule",
             r"Nominal & Tape & Valid/total & Median & Bias & MAE & Status \\ \midrule"]
    for row in rows:
        count = "---" if row["total_scans"] is None else f"{row['valid_scans']}/{row['total_scans']}"
        label = f"{row['nominal_distance_m']:.2f} m, {row['target_bearing_deg']}$^\\circ$"
        fields = [label, number(row["tape_distance_m"]), count, number(row["median_scan_m"]),
                  number(row["mean_signed_error_m"]), number(row["mae_m"]), row["status"]]
        lines.append(" & ".join(fields) + r" \\")
    lines.extend([r"\bottomrule\end{tabular}\end{table}"])
    by_scene = {r["scene_id"]: r for r in rows}
    left, front = by_scene["hall_range_04"], by_scene["hall_range_02"]
    if (left["status"] == front["status"] == "assessed" and left["configuration_id"]
            and left["configuration_id"] == front["configuration_id"]):
        difference = left["signed_error_m"] - front["signed_error_m"]
        lines.append(f"At the two nominal 3.00~m placements, the left-minus-forward difference "
                     f"in median signed range error was {difference:+.3f}~m.")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sheet", type=Path)
    parser.add_argument("--bags", type=Path, default=Path.home() / "data/bags")
    parser.add_argument("--public-csv", required=True, type=Path)
    parser.add_argument("--tex", required=True, type=Path)
    args = parser.parse_args()
    if len({p.resolve() for p in (args.sheet, args.public_csv, args.tex)}) != 3:
        parser.error("use separate paths for the input and both outputs")
    try:
        rows = summarize(args.sheet, args.bags)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    write_rows(args.public_csv, rows)
    args.tex.write_text(table(rows), encoding="utf-8")


if __name__ == "__main__":
    main()
