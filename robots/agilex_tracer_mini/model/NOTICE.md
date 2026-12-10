# Tracer Mini body model

`tracer_mini.stl` is a byte copy of `plugins/dviz/assets/tracer_mini.stl` in
dorobot-studio (SHA-256
`f13235431306a6b36264f9a3a56f24191c177c85bec0a1403a64e5c6ab8e065c`). The
full provenance is in `plugins/dviz/assets/NOTICE-tracer-mini.md` there.

## Source

It is derived from `tracer_mini_description/meshes/base_link.STL` of
tracer-mini-ros2 (<https://github.com/23garyd/tracer-mini-ros2>). That
package's `package.xml` declares the Apache License 2.0. The mesh was first
published by AgileX Robotics in ugv_gazebo_sim
(<https://github.com/agilexrobotics/ugv_gazebo_sim>).

## Changes

These changes were made for dviz by `plugins/dviz/tools/make_tracer_model.py`
in dorobot-studio:

- simplified by vertex clustering from 85,014 to 19,581 triangles;
- moved, not rotated or scaled, so that it sits in the robot's
  `base_footprint` frame (bounding box centred on x = −0.11 m, y = 0, lowest
  point at z = 0);
- normals recomputed.

## Licence

Apache License 2.0, <https://www.apache.org/licenses/LICENSE-2.0>.
