1 source /opt/ros/lyrical/setup.bash

2 rosdep install \
 --from-paths src/color_sorting_assignment \
 --ignore-src -r -y

3 colcon build --base-paths src \
 /home/muhammad/ros2_ws/src/bots/webots_ros2 \
 --packages-up-to color_sorting_assignment webots_ros2_driver \
 --symlink-install

4 source install/setup.bash

5 webots --stdout --stderr --mode=realtime \
 install/color_sorting_assignment/share/color_sorting_assignment/worlds/sorting_arena.wbt

6 python3 scripts/run_sorting_arena.py
