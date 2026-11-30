"""Convert a fixed-obstacle field sheet into a manuscript table and a de-identified run list."""

import argparse
from collections import Counter
import csv
from datetime import datetime
from pathlib import Path
from statistics import median

from paired_field_results import SITES, check_attempt, nonnegative, tex


PUBLIC = ("trial_id", "site", "method", "configuration_id", "target_distance_m", "target_radius_m",
          "obstacle_passed", "contact", "manual_intervention", "end_distance_measured_m",
          "physical_outcome", "end_reason", "nav2_status")
RUN_DATA = ("end_time_iso8601", *PUBLIC[6:], "bag_path", "result_json")
REQUIRED = {*PUBLIC, *RUN_DATA, "start_time_iso8601", "observer", "video_file", "notes"}
OBSTACLES = {"chair": "chair", "lectern": "wheeled lectern"}


def validate_run(row):
    start = datetime.fromisoformat(row["start_time_iso8601"].replace("Z", "+00:00"))
    end = row["end_time_iso8601"]
    if end:
        stop = datetime.fromisoformat(end.replace("Z", "+00:00"))
        if (start.tzinfo is None) != (stop.tzinfo is None):
            raise ValueError("use the same time-zone convention for start and end")
        if stop < start:
            raise ValueError("end time precedes start")
    if row["site"] not in SITES or row["method"] != "V-LiDAR" or not row["configuration_id"]:
        raise ValueError("enter a planned site, V-LiDAR method and the verified configuration ID")
    if nonnegative(row["target_distance_m"]) != 10 or nonnegative(row["target_radius_m"]) != 0.5:
        raise ValueError("this table uses a 10 m target with a 0.50 m endpoint radius")
    if row["end_reason"] == "external_interference":
        if (row["physical_outcome"] != "unassessable" or not end or not row["notes"]
                or not (row["observer"] or row["video_file"]) or row["contact"] == "yes"):
            raise ValueError("external stop needs dated, documented interference and no confirmed obstacle contact")
        for key in ("obstacle_passed", "contact", "manual_intervention"):
            if row[key] not in ("yes", "no", "unknown", ""):
                raise ValueError(f"invalid {key}")
        nonnegative(row["end_distance_measured_m"])
        return "external_interference"
    verdict = row["physical_outcome"] or "unassessable"
    check_attempt(dict(row, actual_method=row["method"], end_time=end, nav2_elapsed_s="",
                       physical_outcome=verdict))
    return verdict


def read_runs(path):
    runs, seen = [], set()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        headers = reader.fieldnames or []
        if REQUIRED.difference(headers) or len(set(headers)) != len(headers):
            raise ValueError("missing or duplicate field-sheet columns")
        for line, raw in enumerate(reader, 2):
            if None in raw or None in raw.values():
                raise ValueError(f"line {line}: wrong number of cells")
            row = {key: value.strip() for key, value in raw.items()}
            if not any(row.values()):
                continue
            trial = row["trial_id"]
            if not trial or trial in seen:
                raise ValueError(f"line {line}: empty or duplicate trial ID {trial!r}")
            seen.add(trial)
            if not row["start_time_iso8601"]:
                if any(row[key] for key in RUN_DATA):
                    raise ValueError(f"{trial}: run data without a start time")
                continue
            try:
                row.setdefault("obstacle_type", "chair")  # Original chair sheets predate this column.
                if row["obstacle_type"] not in OBSTACLES:
                    raise ValueError("record the obstacle type (chair or lectern)")
                row["physical_outcome"] = validate_run(row)
            except ValueError as err:
                raise ValueError(f"{trial}: {err}") from err
            runs.append(row)
    if not runs:
        raise ValueError("no starts recorded; build the current paper without --chair-log")
    if len({(row["site"], row["configuration_id"], row["obstacle_type"]) for row in runs}) != 1:
        raise ValueError("multiple sites, configurations or obstacles; report the sessions separately")
    return runs


def make_tex(runs):
    counts = Counter(r["physical_outcome"] for r in runs)
    site = SITES[runs[0]["site"]]
    obstacle = OBSTACLES[runs[0]["obstacle_type"]]
    rows = [("Starts", len(runs)), ("Physical successes", counts["success"]),
            ("Physical failures", counts["failure"]), ("Documented external stops", counts["external_interference"]),
            ("Unassessable starts", counts["unassessable"])]
    passage = []
    for r in runs:
        if not (r["observer"] or r["video_file"]):
            continue
        if r["obstacle_passed"] == "no" or r["contact"] == "yes":
            passage.append(False)
        elif r["obstacle_passed"] == "yes" and r["contact"] == "no":
            passage.append(True)
    rows.append(("Contact-free passage (yes / assessable)",
                 f"{sum(passage)} / {len(passage)}" if passage else "---"))
    for field, label in (("contact", "Obstacle contact"), ("manual_intervention", "Manual intervention")):
        observed = [r[field] for r in runs if r[field] in ("yes", "no") and (r["observer"] or r["video_file"])]
        rows.append((label + " (yes / observed)", f"{observed.count('yes')} / {len(observed)}" if observed else "---"))
    distances = [float(r["end_distance_measured_m"]) for r in runs if r["end_distance_measured_m"] != ""]
    inside = sum(distance <= 0.50 for distance in distances)
    rows.append(("Within 0.50 m (yes / measured)", f"{inside} / {len(distances)}" if distances else "---"))
    if distances:
        rows.append(("Endpoint error, median [range] (m)",
                     f"{median(distances):.2f} [{min(distances):.2f}, {max(distances):.2f}]"))
    body = "\n".join(f"{label} & {value}" + r" \\" for label, value in rows)
    return r"""\subsection{Fixed-obstacle field observations}
The session used a stationary %s and a 10~m target in the %s (configuration \texttt{%s}).
Physical success required passing the obstacle without contact or manual intervention and stopping
with the axle midpoint within 0.50~m of the marked target, measured before repositioning.
Table~\ref{tab:chair-field} counts every recorded start. Contact-free passage and stopping within the radius
are also reported separately, using the starts assessable for each measure. The combined outcome also requires no intervention. The source package includes the run-level
observations and separate Nav2 statuses in \texttt{chair\_trials.csv}.
\begin{table}[htbp]
\caption{Field outcomes with a stationary %s.}\label{tab:chair-field}
\centering\begin{tabular}{lr}\toprule
Measure & Result \\ \midrule
%s
\bottomrule\end{tabular}
\end{table}
""" % (obstacle, site.lower(), tex(runs[0]["configuration_id"]), obstacle, body)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--tex", type=Path, required=True)
    parser.add_argument("--public-csv", type=Path, required=True)
    args = parser.parse_args()
    try:
        runs = read_runs(args.log)
    except ValueError as error:
        parser.error(str(error))
    args.tex.write_text(make_tex(runs), encoding="utf-8")
    with args.public_csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=(*PUBLIC, "obstacle_type"), extrasaction="ignore", lineterminator="\n")
        writer.writeheader()
        writer.writerows(runs)


if __name__ == "__main__":
    main()
