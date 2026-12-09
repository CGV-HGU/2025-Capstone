#!/usr/bin/env python3
"""Export numerical evidence for the JINT timing, filter, and trial results."""

import argparse
import csv
import inspect
from io import BytesIO, StringIO
from pathlib import Path
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import numpy as np
from ultralytics import YOLO

from audit_filter_settings import CLIPS, compare_clip, delayed_example, range_gate_episodes
from recompute_numeric_supplement import csv_rows, write_rows
from render_evidence_figures import (
    EVIDENCE, SUPPLEMENT_AFFILIATION, SUPPLEMENT_AUTHORS, SUPPLEMENT_JOURNAL,
    SUPPLEMENT_TITLE, CORRESPONDING_EMAIL,
)
from replay_scan_filter import MODEL_DIR, ReplayScan, RoiChecker, replay
from scan_recorder_timing import read_timestamps
from screening_onsets import onset_samples, write_onset_tables
from marking_range_replay import episodes as marking_episodes, summarize as marking_summary


ANALYSIS = Path(__file__).resolve().parent
METHODS = {
    "V-LiDAR, PyTorch": "vl_latency_ms",
    "V-LiDAR, OpenVINO FP16": "vl_openvino_latency_ms",
    "MiDaS v2.1 Small, PyTorch": "midas_latency_ms",
    "Depth Anything V2 Small, PyTorch": "da_latency_ms",
}
TIMING_BAGS = (
    "nav_test_11_26", "nav_trail_1_26", "nav_bridge_01", "nav_bridge_02",
    "nav_bridge_03", "nav_bridge_04", "nav_bridge_05", "vlidar_run01", "vlidar_run02",
)
TRIAL_CSVS = (
    "hall_session_2026-09-21.csv", "hall_session_2026-09-21_nav_logs.csv", "bridge_session_2026-11-27_audit.csv",
    "bridge_session_2026-11-27_rgb_odom_pairs.csv", "bridge_session_2026-11-27_image_continuity.csv",
    "class5_session_2026-11-27.csv", "class5_20_recovery_costmap.csv", "class5_20_chair_scan.csv",
    "class5_session_2026-11-27_progress.csv", "bridge_session_2026-11-27_end_states.csv",
    "bridge_session_2026-11-27_cart_scan.csv", "followup_rgb_samples.csv", "followup_rgb_review.csv",
    "box_approach_cues.csv", "hall_goal_paths.csv", "hall_goal_excursions.csv",
    "floor_class_scan_replay.csv", "c_bridge_2026-11-28_29_field_adjudication.csv",
    "c_bridge_sunlight_v2_overlap.csv",
    "lectern_field.csv", "lectern_goals.csv", "lectern_ranges.csv",
    "progress_cell_ranges.csv", "lectern_turn_samples.csv", "scan_frame_transforms.csv",
    "retained_field_scan_ranges.csv", "bridge_failure_forensics.csv",
    "projection_pose_sensitivity.csv", "projection_pitch_tradeoff.csv", "kinematic_braking_margins.csv",
    "active_goal_withheld_episodes.csv", "active_goal_marking_band_missed.csv",
    "bench_jint_cpu_openvino_e2e.csv", "bench_jint_cpu_openvino_e2e_frames.csv",
    "floor_class_cohort_check.csv", "bench_jint_cpu_openvino_resources.csv",
    "floor_segmentation_gt_frames.csv", "floor_segmentation_gt_summary.csv",
)


def retained_goal_rows():
    columns = ("trial_id", "goal_accepted_kst", "goal_end_kst", "nav2_status",
               "loaded_model_dir", "process_interval_evidence")
    for row in csv_rows(EVIDENCE / "navigation_2026-11-28_29_model_log_audit.csv"):
        if row["trial_id"] == "day_light_21":
            continue
        yield {column: row[column] for column in columns}


def source_timing_rows(bags):
    rows = []
    for bag in TIMING_BAGS:
        topics = read_timestamps(bags / bag)
        # Keep valid stamps positive so a zero acquisition stamp stays distinguishable.
        positive_stamps = (stamp for samples in topics.values() for pair in samples for stamp in pair if stamp > 0)
        origin = min(positive_stamps) - 1
        for topic, samples in topics.items():
            for source, recorder in samples:
                rows.append({"bag_id": bag, "topic": topic, "source_ns": source - origin if source else "",
                             "recorder_ns": recorder - origin})
    return rows


def build(destination, bags):
    cpu_frames = []
    for run in ("run01", "run02"):
        source = EVIDENCE / f"pytorch_comparison_{run}.csv"
        for frame in list(csv_rows(source))[1:]:
            for method, column in METHODS.items():
                cpu_frames.append({"clip": source.stem, "frame": frame["frame"],
                                   "method": method, "latency_ms": frame[column]})

    clips = (
        ("reflective_hall", bags / "vlidar_run01", 0.0, 12.0, False),
        ("bridge_pilot_1", bags / "nav_bridge_01", 11.078, 62.062, True),
        ("bridge_pilot_2", bags / "nav_bridge_02", 6.296, 45.940, True),
    )
    model = YOLO(str(MODEL_DIR / "best_openvino_model"), task="segment")
    with tempfile.TemporaryDirectory(prefix="jint-numeric-") as temporary:
        directory = Path(temporary)
        index = []
        for label, bag, start, duration, scan_stamped in clips:
            filename = f"{label}.npz"
            replay(bag, model, start, duration, scan_stamped, sample_output=directory / filename)
            index.append({"clip": label, "bag_id": bag.name, "start_s": start,
                          "stop_s": start + duration, "samples": filename})
        write_rows(directory / "retained_goal_status.csv", list(retained_goal_rows()))
        write_rows(directory / "filter_windows.csv", index)
        write_rows(directory / "cpu_frames.csv", cpu_frames)
        write_rows(directory / "scan_messages.csv", source_timing_rows(bags))
        write_package(destination, {file.name: file.read_bytes() for file in directory.iterdir()})


def _english_filter_source(source):
    """Translate deployed Korean comments cleanly for the standalone Online Resource 2 export."""
    replacements = {
        "시간적 EMA 필터 및 양방향 지속성 검증으로 반사광 노이즈 완전 제거:":
            "Temporal EMA filter with bidirectional persistence checks to suppress reflection noise:",
        "1. 신규 장애물 진입: 2프레임 연속 검출 시에만 등록 (1프레임 순간 반사광 노이즈 무시)":
            "1. New obstacle entry: register only after two consecutive finite detections.",
        "2. 장애물 추적: EMA 스무딩 (alpha=0.6)":
            "2. Obstacle tracking: EMA smoothing (alpha=0.6).",
        "3. 장애물 소멸: 2프레임 연속 미검출 시에만 inf 전환 (플리커링 방지)":
            "3. Obstacle clearing: switch to inf only after two consecutive nonfinite frames.",
        "4. 지속적 Freespace: inf 유지":
            "4. Persistent freespace: keep inf.",
        "# 장애물 감지 연속 카운터 갱신":
            "# Update consecutive obstacle detection counters",
        "# 장애물 미감지(inf) 연속 카운터 갱신":
            "# Update consecutive nonfinite (inf) counters",
        "# 1) 이미 추적 중인 장애물 유지 및 EMA 스무딩":
            "# 1) Keep tracked obstacles and update EMA smoothing",
        "# 2) 신규 장애물 진입: 2프레임 연속 검출 시에만 등록 (1프레임 순간 반사광 노이즈 필터링)":
            "# 2) Register new obstacles only after two consecutive detections",
        "# 3) 장애물 소멸 감지: 2프레임 연속 미검출 시에만 inf로 전환 (플리커링 방지)":
            "# 3) Clear tracked obstacles to inf only after two consecutive misses",
        "# 4) 빈 공간 유지 (확인되지 않은 1프레임 신규 노이즈 포함)":
            "# 4) Keep unconfirmed or clear channels as inf",
    }
    for src, dst in replacements.items():
        if src in source:
            source = source.replace(src, dst)
    source.encode("ascii")
    return source


def write_package(destination, contents):
    contents.pop("bridge_precheck.npz", None)
    windows = csv.DictReader(StringIO(contents["filter_windows.csv"].decode()))
    buf = StringIO()
    writer = csv.DictWriter(buf, fieldnames=windows.fieldnames, lineterminator="\n")
    writer.writeheader()
    selected = [r for r in windows if r["clip"] in CLIPS]
    if [r["clip"] for r in selected] != list(CLIPS):
        raise ValueError("replay window list differs from selected clips")
    writer.writerows(selected)
    contents["filter_windows.csv"] = buf.getvalue().encode()
    goals = list(retained_goal_rows())
    buf = StringIO()
    writer = csv.DictWriter(buf, fieldnames=goals[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(goals)
    contents["retained_goal_status.csv"] = buf.getvalue().encode()
    required = {"cpu_frames.csv", "filter_windows.csv", "scan_messages.csv", "retained_goal_status.csv"}
    required.update(clip + ".npz" for clip in CLIPS)
    missing = required.difference(contents)
    if missing:
        raise ValueError(f"Missing archived inputs: {', '.join(sorted(missing))}")
    # Ship the same initializer and filter used for replay, without requiring ROS or YOLO.
    portable_filter = (
        "from pathlib import Path\nfrom types import SimpleNamespace\nimport numpy as np\n\n"
        "MODEL_DIR = Path(__file__).resolve().parent\n\n\nclass ReplayScan:\n"
        + inspect.getsource(ReplayScan.__init__) + "\n"
        + _english_filter_source(inspect.getsource(RoiChecker.apply_temporal_filter))
    )
    contents["replay_scan_filter.py"] = portable_filter.encode("utf-8")
    for name in ("col_to_ch_lut.npy", "distance_lut_2d.npy"):
        contents[name] = (MODEL_DIR / name).read_bytes()
    for name in ("recompute_numeric_supplement.py", "scan_filter_metrics.py",
                 "scan_recorder_timing.py", "audit_filter_settings.py", "screening_onsets.py",
                 "marking_range_replay.py", "audit_projection_sensitivity.py"):
        contents[name] = (ANALYSIS / name).read_bytes()
    for name in TRIAL_CSVS:
        contents[name] = (EVIDENCE / name).read_bytes()
    training_log = "yolo11n_seg_train_results.csv"
    training_path = ANALYSIS.parents[1] / "experiments/logs/pc_extracted" / training_log
    if training_path.is_file() or training_log not in contents:
        contents[training_log] = training_path.read_bytes()
    contents["README.txt"] = readme().encode("utf-8")

    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as temporary:
        staging = Path(temporary)
        settings = []
        episodes = []
        onsets = []
        marking_samples, marking_statistics = [], []
        for clip in CLIPS:
            with np.load(BytesIO(contents[clip + ".npz"])) as data:
                settings.extend(compare_clip(clip, data))
                clip_episodes = list(range_gate_episodes(clip, data))
                episodes.extend(clip_episodes)
                onsets.extend(onset_samples(data, clip_episodes))
                if data["acquisition_elapsed_ns"].size:
                    samples = list(marking_episodes(clip, data))
                    marking_samples.extend(samples)
                    for duration, group in (("one", [r for r in samples if r["frames"] == 1]),
                                            ("two_or_more", [r for r in samples if r["frames"] >= 2])):
                        marking_statistics.append(marking_summary(clip, duration, group))
                if clip == "bridge_pilot_1":
                    write_rows(staging / "filter_case_trace.csv", delayed_example(data))
        write_rows(staging / "filter_setting_sensitivity.csv", settings)
        write_rows(staging / "filter_range_gate_episodes.csv", episodes)
        write_onset_tables(onsets, staging)
        write_rows(staging / "marking_range_episodes.csv", marking_samples)
        write_rows(staging / "marking_range_summary.csv", marking_statistics)
        for table in staging.glob("*.csv"):
            contents[table.name] = table.read_bytes()
        staged_zip = staging / "ESM_2.zip"
        with ZipFile(staged_zip, "w") as archive:
            for name in sorted(contents):
                archive.writestr(ZipInfo(name), contents[name], compress_type=ZIP_DEFLATED)
        staged_zip.replace(destination)


def readme():
    return f"""{' '.join(SUPPLEMENT_TITLE.splitlines())}
{SUPPLEMENT_JOURNAL} | Online Resource 2
{SUPPLEMENT_AUTHORS}
{' '.join(SUPPLEMENT_AFFILIATION.splitlines())}
Corresponding author: Sung Soo Hwang ({CORRESPONDING_EMAIL})

Numerical data for offline CPU timing, recorded scan cadence, paired temporal
filter results, and the recorded navigation diagnostics.

Unzip this archive and run `python3 recompute_numeric_supplement.py` with NumPy
installed. It creates 13 recomputed_*.csv files beside the script.

cpu_frames.csv contains legacy per-frame CPU processing times in milliseconds
(first sample excluded per recording); the matched PyTorch vs. OpenVINO FP16
benchmark reported in Table 5 is archived in bench_jint_cpu_openvino_e2e_frames.csv
and summarized in recomputed_cpu_openvino_e2e.csv. These are offline times on
decoded images.

yolo11n_seg_train_results.csv preserves the 100 epochs stored with the original
checkpoint. Section 3.1 uses the four mask (M) metrics in row 100. They summarize
the training run's validation set. Its split and per-class results are unknown.
Field RGB/scan replay checks a different quantity, recorded output agreement.

scan_messages.csv contains relative nanosecond timestamps. The same origin was
subtracted from both clocks within each recording. Blank source_ns denotes a
zero acquisition stamp. For the Section 5.3 cadence summary (DS-P1) use the seven nav_* IDs.
Setup 1 and Setup 2 correspond to nav_test_11_26 and nav_trail_1_26. The two
vlidar_run records support the historical source-stamp comparison in the text.

Section 3.3 refers to two archived Nav2 configurations. Both set the obstacle
marking limit to 5 m. The version with a 0.75 m inflation radius is available at
https://github.com/CGV-HGU/2025-Capstone/blob/e002382bbb8f9f32de024856223b73f772f5aebc/src/omo_r1_navigation2/param/omo_r1.yaml
The version matching the November 28 preparation hash uses 0.65 m:
https://github.com/CGV-HGU/2025-Capstone/blob/c1f4627275e999d49f06920ca41feb889a325847/src/omo_r1_navigation2/param/omo_r1.yaml
The preparation hash identifies the file. Its use in every archived run could
not be established.

scan_frame_transforms.csv lists the nine recorded RGB and virtual-scan frame identifiers
and static transforms sampled in those pilot and benchmark recordings.

filter_windows.csv gives the replay windows from recorder start, including the
one-second initialization period. Each NPZ contains paired bypass_m and enabled_m
float arrays with frames as rows and internal scan channels as columns. Bounds
for valid observations are 0.1 to 10 m. acquisition_elapsed_ns contains elapsed
image acquisition times for the moving clips, where frames match recorded scan
source stamps. It is empty for the fixed-scene clips sampled by recorder time.
For each initially withheld bin with a preceding and a following sample,
recomputed_filter_timing.csv counts confirmation while the bypass remains valid,
loss of the bypass return before confirmation, and right censoring at clip end.
Episode delays use only confirmed returns. An episode occupies one angular bin.

filter_setting_sensitivity.csv reports 12 combinations on each of three clips.
Confirmation is varied from one to three consecutive finite inputs. Clearing
requires two consecutive nonfinite inputs in all settings. The first 30 stored
frames initialize each replay. The deployed setting reproduces enabled_m on the
remaining frames within 0.00001 m. Mean absolute range steps use adjacent pairs
valid in the bypass and all 12 settings. In the two moving clips,
complete_raw_episodes counts runs of consecutive in-range inputs in one channel
whose start and end are observed inside the scoring window. never_valid counts
those with no in-range output during the run. first_in_range_p95_ms includes
zero delay for output at onset and excludes episodes with no output.
confirmed_p95_ms conditions on initially withheld episodes that were confirmed.
The per-clip nondominated flag uses mean range step, never_valid, and
first_in_range_p95_ms. These metrics describe recorded channels.

filter_case_trace.csv follows channel 28 (ROS bearing +21 degrees) relative to
the onset in Fig. 5(a). The range-gated replay marks inputs outside 0.1 to 10 m
as missing before applying the same two-frame confirmation, two-frame clearing,
and EMA. Times are measured between image acquisitions. The 5 m count in the
11-bin window uses the reference marking limit. Adjacent returns can represent
different surfaces. filter_range_gate_episodes.csv pairs the two rules over the
same complete raw episodes as the setting comparison. start_frame and channel
are zero-based indices in the stored arrays. A blank offset means no in-range
output during the episode; zero means an in-range output on its first frame.
An output can carry a previous track. The physical surface is unidentified.
Table 7 groups these records by clip and raw duration (one or at least two
frames). recomputed_screening_duration.csv also compares the two nonblank
first-frame offsets within each episode with output under both rules (showing
1-frame onset shifts in 190/387 [49.1%] and 84/192 [43.8%] multi-frame episodes
after >10 m resets in DS-P1 pilots 1 and 2, respectively).
To reproduce the three CSVs in the extracted directory, run:
python3 audit_filter_settings.py --supplement . --output recomputed_settings.csv --example recomputed_case.csv --episodes recomputed_gate.csv
The packaged replay module uses the original filter method and replay initializer
with the supplied lookup tables. This comparison requires Python 3.10+ and NumPy.

filter_onset_samples.csv follows all complete multi-frame episodes in the two
moving clips, including unchanged ones. Range is the raw input at the first
frame. The two previous-range columns are taken one frame before onset; inf
denotes a nonfinite range. Neighbors are only the two immediate angular bins (0.5 degrees each side)
at that frame in the screened replay; the focal bin is excluded and edges do
not wrap. A blank neighbor minimum means neither neighbor was in 0.1 to 10 m.
filter_onset_summary.csv gives linear quartiles and counts. The distance split
is at 5 m, inclusive on the near side, from the reference obstacle layer.
For raw_le5_neighbor_* use raw_le5 as denominator; for other counts use episodes.
An absent clip/group has zero episodes and no defined fraction or quantiles.
These are channel-level observations. Marked cells and physical surfaces cannot
be identified from the range threshold. To regenerate both tables run:
python3 screening_onsets.py --inputs . --output-dir reproduced

marking_range_episodes.csv and marking_range_summary.csv use complete per-channel
episodes bounded by raw ranges from 0.1 to 5 m, inclusive, after 30 warm-up
frames. First output is the first value within those same bounds while the
episode lasts. Missing times indicate no such output. Quartiles of B minus A
use only episodes reported by both. Raw episodes, including one-frame episodes,
use different boundaries than those in Table 7. Reproduce both CSVs with:
python3 marking_range_replay.py --inputs . --output-dir reproduced

floor_class_scan_replay.csv compares the scans reproduced using each candidate
floor-class ID with recorded scans at matching acquisition times in two bags.
Agreement measures reproducibility of the deployed output.

This archive supports recalculation of the reported scan and timing statistics.
hall_session_2026-09-21.csv gives the 20 historical hall endpoints relative to
nominal goals reconstructed from the first recorded odometry pose. Its entry
times are relative to recording start. The corresponding hall nav_logs CSV
joins goal client and navigator console results to the 20 bag intervals. Its
result duration starts at acceptance. The bridge session CSVs contain client
outcomes and RGB-odometry comparisons. The DS-C1 corridor session CSV
contains client outcomes, odometric goal distances, and recovery events for the
17 retained trials (from the original 20-trial corridor sequence, runs 04 and 12
were discarded after operator interruption during pedestrian interference or
contact after 60--65 s, and run 05 aborted at initialization without a saved
recording; original run indices 01--20 are preserved). The
run-20 costmap CSV gives pre/post grid counts and forward-motion timing. The
chair scan CSV gives sample selection, recorder offsets, projected ranges and
nearby grid costs for the two chair views. The corridor progress CSV covers all
logged failures. The event times use goal acceptance; command and grid offsets
use the local-clear time when present and the failure time otherwise. Blank
entries indicate observations outside the stated time windows. Trial
times for the bridge audit and DS-C1 corridor are relative to goal acceptance
unless the column specifies otherwise. These trial tables contain recorded
navigation diagnostics. External field assessments are separate.

progress_cell_ranges.csv locates the goal-disk cells with cost 99 or 100 on
the grids before and after nine corridor progress failures. Times use the same
anchors as the corridor progress CSV. Distances are planar cell-center ranges
from the recorded scan origin using the nearest wheel pose to each grid. Only
seven before-grids covered the entire goal disk. Their 96 high-cost cell
observations were 1.13 to 1.88 m from the scan origin. Cells can recur across
grids. Composite costs do not identify their source or age.

lectern_turn_samples.csv samples the first sustained left and right commands
in the November 30 second hall run. Each required forward speed above 0.02 m/s,
angular speed of at least 0.10 rad/s in that direction for 0.5 s, and command
gaps no greater than 0.15 s. Grid sectors span 0.5 to 2.5 m and 35 degrees to
each side of the recorded chassis heading. Signed time offsets are in recorder
time relative to the command, except odom_to_grid_ms (relative to the grid).
The grid 12 ms before the right command at 83.53 s showed cost zero in all 188
left-sector cells. The operator's departure observation has no matched timestamp.

c_bridge_2026-11-28_29_field_adjudication.csv records the operator's retrospective
obstacle-passage labels for a later set of 20 retained bridge runs. Match runs by
date and goal acceptance time as trial IDs were reused. The 17 reported passages
include 15 Nav2 successes and two cancellations after passage. Two collisions
and one U-turn were reported. Loaded model directories varied during acquisition.
This set has no systematic independent endpoint distances or intervention labels.
The field_operator_note column is an English translation of the operator's
retrospective Korean notes (where reported 10 m goal completion reflects operator
or Nav2 logs rather than surveyed physical endpoints).
c_bridge_sunlight_v2_overlap.csv lists 47 dataset JPEGs reproduced byte for byte
from the retained camera messages. The frame index starts at zero in ascending
bag timestamp order for /camera/image_raw. The decoded three-channel array was
resized to 320 by 256 using OpenCV's default interpolation, then JPEG encoded
with its default settings. The digest covers the JPEG bytes. Rows from runs
18, 19 and 20 match 14/1, 12/3 and 14/3 training/validation files respectively.
Run 20 ended at 16:00:09 KST and the serving detector exited at 16:02:40 on
November 29. The v2 export metadata is dated 16:08:07 on the same robot.
The runtime logs name a directory without recording its weight hash.
recomputed_bridge_subsets.csv counts passage and Nav2 completion for all retained
runs, after removing the three source runs above, and for the original model
directory alone. The subsets overlap and the denominators exclude discarded takes.
retained_goal_status.csv gives the client status, model directory and timestamp
evidence for the 20 bridge and 20 baseline daylight records of November 28-29. The
daylight logs contain no corresponding operator classification. All 20 returned
Nav2 success. Neither the number of retained files nor a success returned by
the goal client establishes the number of physical successes across all starts.
The 57 runs above and this retained set have different inclusion and outcome rules.

hall_goal_paths.csv gives every wheel x and y sample in the active hall goal
interval, with nanoseconds from the logged client acceptance. The excursions
CSV gives peak absolute lateral position, linearly interpolated first forward
crossings of x=4.0 and 4.5 m, and the last active-goal pose. Blank crossings
indicate the station was never reached. Lateral position is relative to the
nominal centerline.

followup_rgb_samples.csv lists the recorder timestamps of the sampled forward
views. followup_rgb_review.csv describes the initial object and last view of
every retained follow-up recording. Operator motives use a field report only
where available. These annotations do not determine clearance or physical arrival.

box_approach_cues.csv includes recorder timestamps and horizontal box annotations
on 640 by 480 RGB frames. Pixel width is right_x_px minus left_x_px. The V-LiDAR
cue is the inverse of median finite range over the inner half of the box width.
Depth models report median relative disparity over a three-row strip. The
recomputation counts within-clip pairs with strictly different widths above the
specified margin and with increasing cue for the larger image. Pairs share
frames. The resulting counts describe these two approaches.

lectern_goals.csv lists the 20 baseline daylight hall goals (DS-H2). The
sunlight-tuned run 21 (excluded from ESM_2) is identifiable in the source model
log. The two Nov. 30 driving observations are retained separately in
lectern_field.csv for provenance; they are outside the navigation and scan-audit
cohorts. Both passed the
lectern. Run 02 was cancelled after intervention, contact status was unknown,
and neither physical endpoint was measured.
lectern_ranges.csv uses one channel per stationary placement from bag seconds
2 through 12 (end excluded). The tape origin was the floor projection of the
lens. The lectern panel was elevated on wheels. The alignment flag describes
physical target correspondence, not the availability of time-matched RGB.
The minimum, lower quartile, upper quartile, and maximum describe the published
scan within each fixed placement. Quartiles use linear interpolation. Table 4
reports 100 times the difference between the upper and lower quartiles in cm.
Blank range-error columns indicate that physical correspondence was unverified.
For the model sensitivity in Section 3.2 and Table 1, use the stored distance_lut_2d.npy
in meters, column 159 (nearest the principal point) on the resized 320 x 256
grid. Nearest to the frontal tape distances of 2.50, 3.00, and 4.00 m are rows
238, 220, and 196 respectively, indexed from zero. The centered difference
50 * abs(lut[row-1, 159] - lut[row+1, 159]) gives 2.26, 3.19, and 5.72 cm
per vertical pixel. The placement IQRs above describe filtered scan output.

Raw recordings are partially archived. For all five November 26 moving bridge pilots
(nav_bridge_01..05), original bags were absent from the robot PC at the November 30
inventory; Online Resource 2 retains timestamps (scan_messages.csv) and transforms
(scan_frame_transforms.csv) for all five, paired filter arrays and replay counts for
pilots 1 and 2, and class-replay counts for pilot 2 and Setup 1. For the November 27
exploratory bridge session (20 runs), 19 of 20 original bags were absent after ID
reuse (only run 13 remained in recovered storage); Online Resource 2 retains the
extracted audit, end-state, image-continuity, RGB-odometry, cart-scan, and
sampled-frame CSVs.

retained_field_scan_ranges.csv summarizes all /scan finite returns, > 10 m
unclipped counts, map-to-odom transform identity checks, and >= 1.0 s stationary
zero-command checks across the 57 selected Nov. 27--29 field bags; recomputed into
recomputed_retained_field_scans.csv. Blank displacement or yaw denotes no evaluable\nstop. The maximum displacement uses distance from the start of each interval;\nyaw span is the unwrapped maximum minus minimum. bridge_failure_forensics.csv records pre-cancel
scan, odometry, LUT bottom-row saturation bounds, and last costmap cell counts
for the two physical contact bridge runs (c_bridge_04 and c_bridge_19).
projection_pose_sensitivity.csv, projection_pitch_tradeoff.csv, and
kinematic_braking_margins.csv evaluate LUT range sensitivity under height/pitch
offsets, downward-pitch band bounds (including 5.0 m scan-band row retention),
and nominal DWB deceleration stopping travel vs observation band span
(reproduced by audit_projection_sensitivity.py and recompute_numeric_supplement.py).

active_goal_withheld_episodes.csv and active_goal_marking_band_missed.csv audit
full post-1s active-goal windows on acquisition-matched RGB-scan pairs for
c_bridge_14 (171 matched pairs out of 235 unique post-1s published /scan
timestamps; 104 matched frames share identical 141-channel 0.1-5.0 m band
membership) and class5_20 (1,240/1,240 matched pairs, all 1,240 identical across
all 141 channels). They report initially withheld 0.1-10.0 m replay episodes
(53 and 13, none <=5.0 m) and raw 0.1-5.0 m replay excursions whose replayed
filtered output stayed >5.0 m throughout (102 and 24 episodes, zero episodes
remaining nonfinite throughout [track_withheld=0], 100% EMA inertia on >5.0 m
tracks; the 13 two-frame cases come from 10 unique acquisition timestamps and
include human RGB visual inspection labels). ros_scan_index (140 - lut_channel),
pub_onset_m, pub_second_m, pub_min_m, and pub_in_5m_band cross-check the
published LaserScan.ranges at identical acq_stamp_ns and bearing, showing 4/10
bridge two-frame episodes (m05, m28, m37, m91; including both wheeled_blue_bin_base
returns) and 0/3 corridor two-frame episodes entered 0.1-5.0 m in the published
scan. Summarized into recomputed_active_goal_filter_audit.csv by
recompute_numeric_supplement.py; see also audit_withheld_channel_rgb.py.

bench_jint_cpu_openvino_e2e_frames.csv and bench_jint_cpu_openvino_e2e.csv record
and summarize the 198-frame matched CPU benchmark (PyTorch vs. OpenVINO FP16,
including pure inference and end-to-end 141-channel LaserScan projection across
V-LiDAR, MiDaS v2.1 Small, Depth Anything V2 Small relative, and Depth Anything
V2 Metric Indoor Small under PyTorch 4 / interop 1 / OpenCV 4 threads; reported
in Table 5, rendered in Online Resource 1 Fig. S2, and recomputed into
recomputed_cpu_openvino_e2e.csv). Note on evaluation node configuration:
default launch parameters in floor_detector.py were updated after the evaluated
field deployments; reproducing the evaluated pipeline requires setting
model_variant:=default and enable_mask_stabilizer:=false.

floor_class_cohort_check.csv records channel 0 vs channel 1 activation counts
across 300 sampled frames spanning all six retained RGB cohorts (DS-C1, DS-B2,
DS-H2, DS-H3, DS-P1, DS-M1; produced by audit_floor_class_cohorts.py for both
PyTorch best.pt and OpenVINO FP16 best_openvino_model), confirming 300/300 frames
with class-0 floor detections and 0/300 on class 1.

bench_jint_cpu_openvino_resources.csv records OpenVINO FP16 IR sizes (.xml+.bin),
isolated subprocess Peak RSS (VmHWM), and 198-frame CPU compute under matched
4-thread passive OpenMP waiting across V-LiDAR, MiDaS v2.1 Small, DA-V2 Small
(relative), and DA-V2 Metric Indoor Small.

floor_segmentation_gt_frames.csv and floor_segmentation_gt_summary.csv record
per-frame and per-cohort IoU, Precision, Recall, and F1 across 36 human-verified
frames (6 per RGB cohort; ADE20K Mask2Former initial drafts reviewed and refined
by an author) for both full-frame raw masks and deployed y>=120 scan-band masks.\nRecomputed GT summaries use the integer pixel counts of each frame before rounding.
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bags", type=Path, default=Path.home() / "data/bags")
    parser.add_argument("--output", type=Path, default=EVIDENCE / "ESM_2.zip")
    parser.add_argument("--from-archive", type=Path,
                        help="reuse the original timing samples and replay arrays from Online Resource 2")
    args = parser.parse_args()
    if args.from_archive:
        with ZipFile(args.from_archive) as archive:
            contents = {name: archive.read(name) for name in archive.namelist()}
        write_package(args.output, contents)
    else:
        build(args.output, args.bags)


if __name__ == "__main__":
    main()
