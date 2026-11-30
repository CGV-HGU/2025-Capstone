Dear Editor,

Please consider *From Monocular Floor Boundaries to Local Navigation with V-LiDAR* as an original research article for the *Journal of Intelligent & Robotic Systems*. We investigate how calibrated virtual scans from a monocular RGB camera enter local navigation around stationary obstacles on a wheeled robot running ROS 2 Navigation2, and where the recorded system exhibits limitations.

On identical inputs from two moving recordings, temporal filtering reduced frame-to-frame range changes by 26% and 23%. Of 228 and 166 initially withheld channel returns, 109 and 107 disappeared before confirmation. At the 10 m scan limit, screening inputs before filtering delayed some first outputs by one frame. At the 5 m marking limit, screening advanced output in 74 of 1,168 and 13 of 613 multi-frame episodes reported by both filters. The remaining paired times were unchanged. For Nav2 users, this illustrates why a filter should be evaluated at the range used by the obstacle layer. These comparisons measure scan availability in replay.

Among 57 archived runs, selected chair and cart observations could be traced from image boundaries to occupied or inflated costmap cells. In 20 later bridge recordings the operator reported 17 passages and Nav2 logged 15 goal completions. Two cancellations followed reported passage. At four fixed lectern placements the interquartile range of published scans varied from 0.06 to 3.30 cm. In two observed lectern runs the robot passed both times, and the operator stopped one after it veered right. Neither physical endpoint was measured.

Our earlier extended abstract, *Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation*, appears in the ICCAS 2026 technical program as paper FrBT3.1. It covers the initial floor-to-scan pipeline and the 50-trial single-corridor evaluation with monocular SLAM also described in the related IJCAS manuscript. A related IEEE Access submission used the same virtual scan approach, compared it with monocular depth methods, and reported a separate 20-trial hall session. It received a rejection on 12 November 2026. The related IJCAS manuscript also received a rejection. The JINT manuscript cites the ICCAS extended abstract. For the 20 archived hall recordings it verifies goal completion against the goal-client and navigator logs and recomputes the odometric endpoints. It also analyzes scan timing, filter behavior, and recovery across other sites.

Sincerely,

Sung Soo Hwang\
Handong Global University\
sshwang@handong.edu
