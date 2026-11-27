# rviz_vdb_plugins

An rviz2 display for [OpenVDB](https://www.openvdb.org) grids published as
`vdb_msgs/msg/VdbGrid` (see `vdb_msgs` and `vdb_ros` in this repository).
It was written for reMap's semantic region grid (an `Int32Grid` whose voxels
hold a region index, with a legend region -> entity names), but it works with
any int32 / int64 / float / double / bool grid.

- Decoding and voxel extraction run in a worker thread. Only the latest
  message is processed; messages that arrive in the meantime are skipped.
- Boxes are drawn with `rviz_rendering::PointCloud` in *Boxes* mode (GPU
  instanced cubes), one box per voxel or per 8³ leaf block.
- Voxels can be coloured and filtered by the labels in the message legend.

## Usage

```bash
colcon build --packages-select rviz_vdb_plugins
source install/setup.bash

# synthetic test grid on /vdb_test (frame "map", 2 Hz)
ros2 run rviz_vdb_plugins vdb_test_publisher
# a static frame so that "map" exists for tf
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id world
rviz2 -d $(ros2 pkg prefix rviz_vdb_plugins)/share/rviz_vdb_plugins/rviz/vdb_test.rviz
```

In rviz: *Add* -> *By display type* -> `rviz_vdb_plugins/VdbGrid`, or *By
topic*. The `Topic` property has the usual QoS settings. If the publisher is
latched (`transient_local`), set *Durability Policy* to *Transient Local*
so that rviz gets the last grid when it subscribes.

The grid is placed with tf at the time in its header, from
`header.frame_id` to the fixed frame, as rviz's point cloud displays do.

## Properties

| Property | Default | |
|---|---|---|
| Render mode | Surface voxels | **Surface voxels**: drawn voxels with at least one face-neighbour that is not drawn. **All voxels**: every active voxel. **Leaf blocks**: one box per 8³ block that holds a drawn voxel. |
| ↳ Region boundaries | on | Surface mode: a voxel next to a voxel with a different value also counts as a surface voxel. Regions nested in others (an apple inside a gaze cone) then get their own shell. Turn it off to draw only the outer shell. |
| Max boxes | 2 000 000 | Safety cap. When it is hit, extraction stops and the status shows a warning. |
| Box scale | 1 | Box edge as a fraction of the voxel or block size. |
| Alpha | 1 | Opacity. |
| Color mode | Label | **Label**: a stable colour per label (a hash of the name). **Value**: the grid value hashed. **Height**: z in the fixed frame, from blue (low) to red (high). **Flat color**: one colour. |
| ↳ Color priority | (empty) | Label mode. A comma-separated glob list that picks which label colours a value with several labels (see below). |
| ↳ Color | grey | Flat color mode. |
| Include labels | (empty) | A comma-separated glob list, e.g. `apple_*,cereal_*`. Empty means all labels. |
| Exclude labels | (empty) | A comma-separated glob list, e.g. `gaze_*,face_*`. |
| Show unlabelled | on | Show voxels whose value has no labels in the legend. |
| Legend | | Read-only. The colour labels currently drawn, with their colours. Hover an entry for its box count. |

### Filter semantics

A voxel's value has a set of labels L from the message legend, for example
region 42 -> {apple_1, gaze_alice}. The display applies three rules:

1. It drops the labels of L that match an **exclude** pattern.
2. If no label is left, the voxel is hidden: all of its labels were excluded.
3. Otherwise the voxel is shown if the **include** list is empty, or if one of
   the remaining labels matches an include pattern.

With exclude `gaze_*`, the region {apple_1, gaze_alice}, where the apple
intersects alice's gaze cone, is still shown, as apple_1. The region
{gaze_alice} is hidden.

Values without labels (no legend entry, or an empty list) are shown if and
only if *Show unlabelled* is on. The include and exclude lists only apply to
labels.

The **colour label** of a shown value is picked in this order:

1. its first remaining label that matches the first *Color priority* pattern
   that matches any of them;
2. otherwise, its first remaining label that matches an include pattern;
3. otherwise, its first remaining label.

Patterns are `fnmatch` globs (`*`, `?`, `[...]`), separated by commas.
Spaces around a pattern are ignored.

### Status

| Entry | Contents |
|---|---|
| Message | size, compression, rate, value type, voxel size, legend size |
| Grid | decoded active voxels (tiles counted), leaves, tiles |
| Boxes | the number of boxes drawn; a warning when *Max boxes* was hit |
| Timing | decode time and extraction time (worker thread), and the upload time on the render thread |
| Dropped | messages skipped because a newer one arrived before they were processed |

Set the environment variable `RVIZ_VDB_VERBOSE=1` before starting rviz2 to
also log these status updates to the console.

## Design

- **Threading.** `processMessage()` runs on the render thread. It only looks
  up the tf, updates the message status and puts a job in a one-slot mailbox,
  which replaces any job not yet started. The worker thread decodes the
  message with `vdb_ros::fromMsg()`. It keeps the decoded grid, so that a
  property change re-extracts without decoding again. It then builds the
  per-value styles, extracts the boxes in parallel with TBB, and converts
  them to `PointCloud::Point`. The result goes to a one-slot mailbox as well.
  `update()`, on the render thread, takes the result and uploads it to the
  GPU in chunks of 200 k boxes per frame. Each chunk is its own `PointCloud`,
  built off-screen while the previous clouds stay visible, then swapped in.
  An upload in progress is finished before a newer result starts, so a large
  grid that is published faster than it uploads is still shown.
- **Surface extraction** (`src/voxel_extraction.cpp`) uses no rviz code and
  is unit-tested. It works on leaves and active tiles separately, in
  parallel.
  - **Leaf voxels.** Each active voxel checks its 6 face-neighbours. Inside
    the leaf it reads the leaf's buffer directly. Across the leaf border it
    uses a per-thread unsafe `ValueAccessor` (`probeValue()`), which also
    sees tiles. A neighbour hides the voxel's face unless it is inactive,
    filtered out, or (with *Region boundaries*) of another value.
  - **Tiles** (8³ and 128³ uniform blocks from `tools::prune`) are never
    voxelised. Only their shell voxels are visited, and each of them only
    probes the neighbours outside the tile.
  - **All voxels / Leaf blocks.** All voxels expands tiles. Leaf blocks
    expands tiles into 8³ blocks.
  - **Box cap.** A shared atomic counter enforces *Max boxes*.
  - **Filtering** is resolved once per distinct value, into a value -> style
    table. The hot loop only does a table lookup, with a one-entry cache.

## Performance

These figures were measured in the `som dev` container (24 cores; rviz on
Xvfb with llvmpipe). The benchmark is `test_voxel_extraction
--gtest_filter=*Benchmark*`: a synthetic reMap-like grid of 1.0 M active
voxels at 2 cm, pruned (1845 leaves, 1134 tiles), 444 kB with blosc.

| Step | All threads | 1 thread |
|---|---|---|
| decode | 2.4 ms | |
| surface extraction (135 k boxes, 7.4x fewer than voxels) | 1.6 ms | 8.5 ms |
| surface, exclude `gaze_*` | 1.0 ms | 2.1 ms |
| all voxels (1.0 M boxes) | 5.3 ms | 10.7 ms |
| leaf blocks (3 k boxes) | 0.3 ms | 0.2 ms |

In rviz, with the test publisher (`-p cone_length:=4.0 -p cone_angle:=35.0`):

| Grid | Mode | Boxes | Decode | Extraction | GPU upload |
|---|---|---|---|---|---|
| 1.54 M active voxels, 480 kB | Surface | 162 k | 4 ms | 5 ms (+ point conversion) | 21 ms (1 frame) |
| 1.6 M active voxels | All voxels | 1.6 M | 4 ms | 33 ms | 220 ms (9 frames of ~25 ms) |

The GPU upload into rviz's `PointCloud`, on the render thread, dominates the
cost. Surface mode keeps it small.

## Test publisher

`vdb_test_publisher` publishes a reMap-like region grid, latched
(`transient_local`, depth 1). The scene has:

- a floor slab;
- apple_1, apple_2, cereal_box_1 and cup_1;
- face_alice and face_bob, with the solid gaze cones gaze_alice and gaze_bob.
  Alice's cone sways, and the floor cuts the cones;
- an unlabelled blob whose value is not in the legend.

Overlaps get their own region index, as in reMap: the apple inside alice's
cone is the region {apple_1, gaze_alice}.

Parameters:

| Parameter | Default |
|---|---|
| `topic` | `/vdb_test` |
| `frame_id` | `map` |
| `rate` | 2.0 Hz |
| `voxel_size` | 0.02 |
| `cone_length` | 2.0 m |
| `cone_angle` | 15° |
| `compression` | `blosc` |
| `animate` | `true` |

`-p cone_length:=4.0 -p cone_angle:=35.0` gives about 1.5 M active voxels.

## Known limitations

- Boxes are axis-aligned in the grid's frame. A grid transform with a
  rotation (rather than a scale and translation) is placed correctly, voxel
  by voxel, but the boxes are not rotated with it. Non-linear (frustum)
  transforms are supported only through `indexToWorld()` per voxel.
- Transparency (*Alpha* < 1) is not depth-sorted, as for any rviz point
  cloud. It looks best in Surface mode.
- There is no per-box selection yet: clicking a box does not show its labels.
  The *Legend* property lists the drawn labels and their colours.
- Label colours are hashed, so two labels can get similar colours.
- `is_delta` messages (reserved in `VdbGrid`) are not supported: every
  message is treated as a complete grid.
