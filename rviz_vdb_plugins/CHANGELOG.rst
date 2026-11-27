^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rviz_vdb_plugins
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.2.1 (2026-11-27)
------------------
* add missing build deps
* Contributors: Séverin Lemaignan

0.2.0 (2026-11-27)
------------------
* vdb_ros: OpenVDB grids over ROS 2 (vdb_msgs, vdb_ros) and in rviz2 (rviz_vdb_plugins)
  - vdb_msgs/VdbGrid: one grid as an OpenVDB stream, compressed (blosc/zip),
  with an optional value -> labels legend (ValueLabels); delta fields
  reserved.
  - vdb_ros: toMsg()/fromMsg()/fromMsgAs<>(), legend helpers; round-trip tests.
  - rviz_vdb_plugins: VdbGrid display. Decoding and voxel extraction in a
  worker thread (TBB-parallel), chunked GPU upload; render modes surface
  voxels (default; tiles never expanded), all voxels, leaf blocks; colour by
  label/value/height/flat; include/exclude label globs, colour priority,
  legend; vdb_test_publisher for testing without a map. 1 M voxels: decode
  ~2-4 ms, surface extraction ~2-5 ms.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan
