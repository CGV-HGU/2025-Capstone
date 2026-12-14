Dear Editor,

Please consider the substantially revised and expanded manuscript "V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation" for publication as a comprehensive resubmission to the International Journal of Control, Automation, and Systems (IJCAS). This submission is a complete overhaul addressing the handling Editorial Board Member and Reviewer 1–2 comments on our prior submission (Ms. No. JCAS-D-26-00860, "Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation").

In summary, the revised manuscript substantively addresses the technical concerns raised on JCAS-D-26-00860 through new onboard experiments, paired replays, and forensic field analyses, while explicitly separating surveyed absolute distance verification and closed-loop physical LiDAR comparisons into Limitations and Future Work:
1. ROI and Temporal-Filter Ablation: Quantitative evaluation of the y ≥ 120 scan band against glare and paired-replay ablations of the two-frame confirmation gate (α = 0.6) and pre-filter 0.1–10 m range screening (368 to 100 ms recovery delay).
2. Multi-Environment and Lighting Expansion: Expansion from a single corridor box to three indoor environments (hall, skybridge, and corridor) and six RGB datasets spanning bright daylight glare, shadows, and glossy floor reflections, achieving 0.888 mean IoU (0.959 median) across 36 human-verified frames.
3. Geometric Sensitivity and Resolution Formulation: Explicit ground-plane lookup equations with mounting height (Δh) and pitch (Δγ) sensitivity bounds, range-dependent spatial resolution (2.26–5.72 cm/px), and kinematic stopping margins (0.255–0.365 m).
4. Onboard CPU Comparison Against Dense MDE Baselines: Matched onboard CPU benchmarks on 198 frames showing 14.22 ms per-frame offline latency under default execution and, under a matched four-thread cap, 2.7 to 67 times lower cumulative CPU time than MiDaS v2.1 Small and Depth Anything V2 Small alongside scan-to-scan approach cues and callback cadences.
5. Failure-Mode Forensics and Costmap Linkage: Cell-level verification linking projected floor boundaries to Nav2 local costmap marking and quantitative diagnosis of three operational failure modes (lateral FOV exit, bottom-row clipping, and vision-independent wheel-odometry stalls).
6. Expanded Authorship (4 to 6 Authors) and Updated Author Order: Two additional coauthors (Hyunmo Kang and Minseok Lee) who contributed substantially to the expanded onboard benchmarking, field acquisition, forensic costmap/replay analyses, and manuscript drafting and revision have been added alongside the original four authors, and the updated author order (with Hyunwoo Gu as first author) has been agreed upon by all six authors to reflect contributions to the expanded journal manuscript.

The formatted manuscript spans 11 pages: the technical text, seven figures, nine tables, and all 24 references fit within the 10-page regular-paper guideline, with page 11 containing exclusively the biographies and photographs of all six authors across the expanded multi-environment and benchmark evaluations.

In 20 retained bridge runs with the deployed filter, the robot passed the obstacle 17 times and Nav2 reported 15 completed goals, while the two contact cases expose how obstacle disappearance outside lateral or bottom image bounds leaves stale costmap cells. Our ICCAS 2026 extended abstract, "Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation" (Ref. [8]), introduced the core scan concept in a single corridor; all expanded evaluations, dense MDE comparisons, paired filter replays, and costmap forensics in this manuscript are original contributions prepared exclusively for IJCAS.

[PENDING COAUTHOR APPROVAL: Before portal submission, confirm final approval with all six authors and replace this bracketed note with: "This manuscript is an original submission exclusively to IJCAS, the authors have no competing interests to declare, and all six authors have reviewed and approved the final manuscript and author order."]

Sincerely,

Sung Soo Hwang
Handong Global University
sshwang@handong.edu
