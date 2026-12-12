#!/usr/bin/env python3
"""Start the keep-in boundary distance publisher.

With the ROS 2 workspace sourced and the robot's TF available, run:

    ros2 run keepout_mask_publisher run_boundary_distance_publisher.py \
        --ros-args -p polygon_file:=/absolute/path/to/keepout.yaml

Watch /geofence/distance_to_boundary for distances in meters. In GPS mode
the node also needs robot_localization's /fromLL service and output frame.
"""

from keepout_mask_publisher.boundary_distance_publisher import main


if __name__ == '__main__':
    main()
