Dear Editor,

Please consider *From Monocular Floor Boundaries to Local Navigation with V-LiDAR* as an original research article for the *Journal of Intelligent & Robotic Systems*. We investigate how calibrated virtual scans from a monocular RGB camera enter local navigation around stationary obstacles on a wheeled robot running ROS 2 Navigation2, and where the recorded system exhibits limitations.

Our conference abstract introduced the floor-to-scan method. Here we quantify how filtering changes the observations available to a navigation stack. In two moving sequences it reduced adjacent range changes by 26% and 23%, while 109 of 228 and 107 of 166 initially withheld channel returns disappeared before confirmation. In one channel, an above-range input persisted in the filter state. Screening inputs before filtering shortened the time to an in-range output from 368 to 100 ms. Across both clips, screening produced an output during every multi-frame episode. For episodes reported under both rules, however, it often shifted the first valid output from the first to the second frame. This distinction between whether a range appears and when it appears is relevant when choosing a filter for local navigation.

Among 57 archived runs, selected chair and cart observations could be traced from image boundaries to occupied or inflated costmap cells. In 20 later bridge recordings the operator reported 17 passages and Nav2 logged 15 goal completions. Two cancellations followed reported passage. At four fixed lectern placements the interquartile range of published scans varied from 0.06 to 3.30 cm. In two observed lectern runs the robot passed both times, and the operator stopped one after it veered right. Neither physical endpoint was measured.

Our earlier extended abstract, *Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation*, appears in the ICCAS 2026 technical program as paper FrBT3.1. It covers the initial floor-to-scan pipeline and the 50-trial single-corridor evaluation with monocular SLAM also described in the related IJCAS manuscript. A related IEEE Access submission used the same virtual scan approach, compared it with monocular depth methods, and reported a separate 20-trial hall session. It received a rejection on 12 November 2026. The related IJCAS manuscript also received a rejection. The JINT manuscript cites the ICCAS extended abstract. For the 20 archived hall recordings it verifies goal completion against the goal-client and navigator logs and recomputes the odometric endpoints. It also analyzes scan timing, filter behavior, and recovery across other sites.

Sincerely,

Sung Soo Hwang\
Handong Global University\
sshwang@handong.edu
