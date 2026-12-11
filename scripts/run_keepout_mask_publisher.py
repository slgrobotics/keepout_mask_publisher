#!/usr/bin/env python3

"""Run the adapter that publishes a keepout mask from YAML zones.

With the built workspace sourced and the map, localization, and mask servers
running, invoke:
    ros2 run keepout_mask_publisher run_keepout_mask_publisher.py \
        --ros-args -p polygon_file:=/absolute/path/to/polygon.yaml

The adapter publishes keepout_filter_mask after both vector servers rasterize the zones.
Use keepout_mask_publisher.launch.py to start the adapter and mask servers together.
"""

from keepout_mask_publisher.keepout_mask_publisher import main

if __name__ == '__main__':
    main()
