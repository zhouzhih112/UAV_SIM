# Embedded QGroundControl map for catkin_gcs

This directory builds a small Qt 5.15 helper process which reuses the
QGroundControl 4.2.4 `FlightMap.qml`, static `QGroundControl` QtLocation tile
provider and vehicle arrow resource. The helper is embedded into the PyQt5 GCS
as an X11 foreign window. Keeping it out of the PyQt5 process avoids loading the
GCS Qt 5.12 and QGC Qt 5.15 libraries into one address space.

The helper subscribes to these topics for UAV IDs 0 through 8:

```text
/plane_<id>/mavros/global_position/global  sensor_msgs/NavSatFix
/plane_<id>/mavros/local_position/pose     geometry_msgs/PoseStamped
```

Only valid GPS fixes produce map markers. The local pose quaternion supplies
heading. Missing GPS or unavailable network tiles do not stop the ENU table,
payload/video page, or the rest of the GCS.

## Build

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
bash ~/catkin_ws/src/catkin_gcs/qgc_map_bridge/build_qgc_map_bridge.sh
```

The script expects QGC source at `/home/lu/qgroundcontrol` and Qt 5.15.2 at the
location already selected by that source tree. Set `QGC_SOURCE_DIR` to override
the source location. It constructs a generated source overlay and does not edit
the QGC checkout.

## Run and diagnostics

Start ROS master before the GCS, then launch the GCS normally. The situation
page logs milestones with a `[QGC Map]` prefix. Useful checks are:

```bash
rostopic type /plane_0/mavros/global_position/global
rostopic echo -n 1 /plane_0/mavros/global_position/global
rosnode list | grep qgc_map_helper
```

The first valid fix is centered automatically. Use **定位集群** to fit all
currently valid UAV fixes. Closing the GCS asks the helper to stop and falls
back to SIGTERM/SIGKILL only if it does not respond.

Native embedding requires an X11 session (`QT_QPA_PLATFORM=xcb`). Under native
Wayland the widget reports a visible diagnostic instead of crashing the GCS.
