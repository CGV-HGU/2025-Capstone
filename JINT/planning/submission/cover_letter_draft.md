Dear Editor,

Please consider *V-LiDAR: Lightweight Monocular Virtual Scan Generation for Indoor Mobile Robot Navigation* as an original research paper for the *Journal of Intelligent & Robotic Systems*. We investigate how calibrated virtual planar scans from a single forward-facing RGB camera enter ROS 2 Navigation2 (Nav2) local planning around stationary obstacles, how temporal filtering and range limits govern marking latency, and where field runs exhibit blind-zone or odometry limitations.

On an Intel Core Ultra 7 155H CPU across 198 post-warmup frames under OpenVINO FP16 and 141-channel projection, V-LiDAR averaged 14.22 ms per frame (5.86 MB IR) versus 25.51 ms for MiDaS v2.1 Small (31.95 MB) and 474.24--478.08 ms for Depth Anything V2 Small (47.79 MB), cutting 4-thread CPU compute by 2.7x to 67x. In moving-robot replays, EMA filtering lowered frame-to-frame scan jitter by 26% and 23% at median delays of 136 and 100 ms, and pre-filter range gating shortened one carryover delay from 368 to 100 ms. The 57 selected field bags contained returns beyond 10 m in 48.27% of scans.

Across 36 human-verified frames from six retained multi-clip RGB cohorts, deployed floor segmentation achieved 0.888 mean IoU (0.959 median, 0.929 precision, 0.929 recall) inside the active scan band. A separate check detected floor in 300/300 sampled frames. Stationary lectern tests remained 100% valid (IQR 0.06--3.30 cm), while 20 bridge runs showed 17 operator-observed passages and 15 Nav2 completions; in the two contact runs, the bin left the camera field of view or clipped below the bottom image row before cancellation.

This paper expands upon our ICCAS 2026 extended abstract, *Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation* (session FrBT3.1; Ref. [8]; 39/50 corridor completions), adding: (1) calibration sensitivity analysis, DWB stopping margins, and matched OpenVINO FP16 CPU comparisons against three dense depth baselines; (2) paired filter replay, pre-filter 0.1--10 m screening, and a 57-bag range audit; and (3) multi-cohort costmap linkage, contact analysis, and separated outcome evaluation across 57 archived, 20 retained bridge, and 20 baseline hall runs, plus four stationary lectern placements.

This manuscript is prepared as an original research submission to the *Journal of Intelligent & Robotic Systems*; exclusive-submission, competing-interests, and final author-approval declarations are pending coauthor review.

Sincerely,

Sung Soo Hwang\
Handong Global University\
sshwang@handong.edu
