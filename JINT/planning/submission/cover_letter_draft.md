Dear Editor,

Please consider *V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation* as an original research paper for the *Journal of Intelligent & Robotic Systems*. This study presents a lightweight, task-oriented monocular perception framework that projects traversable floor boundaries directly into standard ROS 2 Navigation2 (Nav2) virtual 2D laser scans without modifying downstream planning or control, and characterizes its computational advantages, temporal-filtering behavior, and geometric operating limits in real indoor environments.

On an onboard Intel Core Ultra 7 155H CPU under OpenVINO FP16 with 141-channel projection, V-LiDAR achieves an average offline processing time of 14.22 ms per frame (7.86 ms under a 4-thread cap; 5.86 MB IR), cutting 4-thread CPU compute by 2.7x to 67x relative to MiDaS v2.1 Small and Depth Anything V2 Small (relative and Metric Indoor). Across 36 human-verified frames spanning six indoor RGB datasets, deployed scan-band floor segmentation reaches 0.888 mean IoU (0.959 median, 0.929 precision, 0.929 recall). In paired moving-robot replays, pre-filter 0.1--10 m range screening eliminates far-field exponential moving average carryover lag (reducing a 368 ms delay to 100 ms) without delaying common multi-frame 5 m detections, addressing unclipped returns >10 m observed across 48.27% of scan frames in 57 field recordings. Real-world deployments across halls, bridges, and corridors confirm virtual-scan navigation feasibility, achieving an 85% (17/20) obstacle passage rate and 15/20 Nav2 completions in bridge obstacle trials, alongside 20/20 baseline daylight hall completions and four stationary lectern precision placements; failure analysis isolates lateral field-of-view exit, bottom-row blind-zone clipping inside 2.18 m, and wheel-odometry stalls.

This paper substantially expands upon our ICCAS 2026 extended abstract, *Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation* (session FrBT3.1; Ref. [8]; 39/50 corridor completions), adding: (1) formal ground-plane projection and calibration sensitivity analysis alongside DWB stopping margins; (2) matched onboard CPU and resource benchmarks against three dense monocular depth baselines; (3) paired temporal-filter replay, pre-filter range screening, and a 57-recording range distribution audit; and (4) human-verified floor segmentation ground truth, multi-environment costmap linkage, and separated obstacle-passage versus planner-completion analysis.

This manuscript is prepared as an original research submission to the *Journal of Intelligent & Robotic Systems*; exclusive-submission, competing-interests, and final author-approval declarations are pending coauthor review.

Sincerely,

Sung Soo Hwang\
Handong Global University\
sshwang@handong.edu
