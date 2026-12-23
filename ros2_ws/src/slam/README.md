# Original SLAM namespace use

See [navigation shared-map instructions](../navigation/README.md) for complete
owner/follower commands. Use one mapper only.

Identity is `ROS_NAMESPACE` / `namespace:=`. Map ownership follows `MASTER` /
`map_owner:=` (empty `map_owner` uses `MASTER`, else this robot). Only the
designated owner may launch SLAM.

```bash
# Preferred: .typerc has ROS_NAMESPACE=/robot_1 and MASTER=robot_1
ros2 launch slam slam.launch.py start_robot:=false
ros2 launch slam rviz_slam.launch.py
```

Or explicit:
```bash
ros2 launch slam slam.launch.py namespace:=robot_1 map_owner:=robot_1 start_robot:=false
ros2 launch slam rviz_slam.launch.py namespace:=robot_1
```

`namespace` defaults to exported ROS_NAMESPACE (empty by default). The driver
bringup must use the same namespace and prefixed odom/base/sensor frames.
`start_robot:=false` uses already running drivers; the default starts the existing
original robot include. CLI namespace overrides the environment.

slam_toolbox (default), gmapping and Cartographer retain their existing algorithms.
They use global `/tf`, `/tf_static`, common frame `map` and shared `/map` (and
map_metadata/map_updates where provided), while odom/base frames and scans belong
to the selected robot. No distributed ownership election or multi-robot map
merging is implemented. Never run two mappers/map_servers publishing the shared map.

The RViz map_save helper is a singleton service `/slam_toolbox/save_map` for the
shared map, with map_saver_cli explicitly reading `/map`. Run only one instance
of that helper (one rviz_slam launch). The default enable_save=false avoids
exposing the backend's competing save service; the helper preserves its existing
maps-directory behavior. Robot-specific scans in RViz use the selected namespace.

If Nav2 runs on the mapper, use `map_owner:=external use_localization:=false` in
navigation so AMCL does not also publish map-to-odom. Other robots use AMCL and
Nav2 against `/map`; they do not add their scans to this mapper's map.
