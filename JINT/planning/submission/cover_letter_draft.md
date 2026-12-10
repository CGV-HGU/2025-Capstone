Dear Editor,

Please consider *V-LiDAR: Task-Oriented Monocular Virtual Scanning for Efficient Indoor Robot Navigation* for publication in the *Journal of Intelligent & Robotic Systems*. We study what information an indoor robot can obtain from the boundary of the floor in a single camera image and what happens to that information as an obstacle approaches the edge of the image.

V-LiDAR projects the floor boundary into a 2D scan that the standard ROS 2 Navigation2 stack can use. On the robot’s CPU, the scan took 14.22 ms per frame to generate in an offline benchmark. Under the same four-thread cap, the dense depth pipelines used 2.7 to 67 times as much cumulative CPU time over the same images. An identical-input replay exposed a consequence of the order of filtering operations. In one channel, screening a distant return before smoothing reduced the wait for a valid near return from 368 to 100 ms. In 20 retained bridge runs with the deployed filter, the robot passed the bin 17 times and Nav2 reported 15 completed goals. The two contact cases show how the bin or its base could leave the camera view before cancellation.

Our ICCAS 2026 extended abstract, *Vision-Based 2D Scan Generation for Obstacle Avoidance Using Floor Segmentation* (Ref. [8]), introduced the scan in a single corridor. This article adds field segmentation measurements, comparisons with dense depth pipelines, paired filter replays, and a spatial comparison of scan endpoints with local costmap cells during actual navigation.

This manuscript is prepared as an original research submission to the *Journal of Intelligent & Robotic Systems*; exclusive-submission, competing-interests, and final author-approval declarations are pending coauthor review.

Sincerely,

Sung Soo Hwang\
Handong Global University\
sshwang@handong.edu
