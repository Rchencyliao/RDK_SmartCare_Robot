把建图后保存的 lab_map.pgm 放在这个目录下。

建图完成后执行：
  ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: '/home/your_name/ros2_ws/src/slam_nav_pkg/maps/lab_map'}"
