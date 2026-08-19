# bbs3d_relocalization — 3D-BBS global relocalization (CPU / edge)

A small, **reference** ROS 2 package that does **global relocalization** with
[**3D-BBS**](https://github.com/KOKIAOKI/3d_bbs) (Aoki et al., ICRA 2024): it
branch-and-bound matches a **single live 3D LiDAR scan** against a **prior
point-cloud map** and publishes the robot's global pose as the TF **`map -> odom`**.

It is built for an **RK3588 edge board** — ARM, **no NVIDIA GPU / no CUDA** — so it
links the **CPU** build of the BBS library (`libcpu_bbs3d.so`, built with
`-DBUILD_CUDA=OFF`). The exact same code runs on an x86 laptop for development.

> This repo is meant to be **read and understood**, not just run. The one node,
> [`src/bbs3d_relocalizer/src/relocalizer_node.cpp`](src/bbs3d_relocalizer/src/relocalizer_node.cpp),
> is ~180 lines and is the reference implementation everything below documents.

---

## 1. What it does, and why (global relocalization vs. local odometry)

A mobile robot usually has a **local odometry** source — here **FAST-LIO** — that
fuses IMU + LiDAR and publishes **`odom -> base_link`**. Odometry is smooth and
high-rate, but it **drifts**: it has no idea *where in the building* the robot is,
and its error grows without bound. It also cannot **recover** after the robot is
picked up and put down somewhere else ("kidnapped robot").

**3D-BBS provides the missing piece: a *global* pose.** Given a prior 3D map of the
environment and one current scan, branch-and-bound searches the *entire* map (no
initial guess needed) for the scan's pose. That global pose is published as
**`map -> odom`**, a slowly-updated correction that **pins the drifting odometry
frame to the map**.

The two layers compose through the TF tree:

```
map -> odom          (this node, 3D-BBS: global, slow ~0.2 Hz, corrects drift)
        odom -> base_link   (FAST-LIO: local, fast, smooth, drifts)
================================================
map -> base_link     (what Nav2 needs: where the robot is in the map, now)
```

So **BBS does not replace odometry — it sits on top of it.** FAST-LIO gives
short-term smoothness; BBS periodically removes the accumulated drift. Neither alone
is enough for map-based navigation; together they give Nav2 a correct, continuous
`map -> base_link`.

---

## 2. Data flow

```
      prior 3D map (PCD)                      live 3D LiDAR scan
   maps/house3d.pcd (94,624 pts)          /lidar3d/points (PointCloud2)
              |                                        |
              | set_tar_points()  (ONCE, at startup)   | set_src_points()  (each cycle,
              |                                         | after range-filter + downsample)
              v                                         v
   +----------------------------------------------------------------------+
   |                 3D-BBS  (CPU branch-and-bound scan matching)          |
   |     full search, NO initial guess; roll/pitch from IMU (small range)  |
   |                  localize()  ->  get_global_pose()                    |
   +----------------------------------------------------------------------+
              |
              |  T_map_lidar   (pose of the scan origin, expressed in map)
              v
      T_map_odom = T_map_lidar * (T_odom_lidar)^-1
              ^
              |  T_odom_lidar   from tf2 lookup  odom -> lidar_link
              |  (this is why FAST-LIO must already be running)
              |
              v
   broadcast TF:  map --> odom     (re-sent at 50 Hz, each stamp = now() + tf_tolerance)
              |
              v
   map->odom (BBS)  o  odom->base_link (FAST-LIO)  =  map->base_link   -->  Nav2
```

The node runs **two timers**:
* a **slow** timer (`reloc_period_sec`, default 5 s) that actually runs BBS and
  computes a fresh `map -> odom`;
* a **fast** timer (50 Hz) that just **re-broadcasts the latest** `map -> odom` so
  consumers always see a current transform (see [Lesson 1](#lesson-1-future-date-the-transform-tf_tolerance)).

---

## 3. Repository layout

```
bbs3d_relocalization/
├── README.md                          <- you are here
├── .gitignore
├── launch/
│   └── bbs3d_relocalizer.launch.py    <- launches ONLY relocalizer_node, sensible params
├── maps/
│   └── house3d.pcd                    <- example prior map (94,624 pts, ~1.1 MB, binary xyz)
├── tools/
│   └── gt_map_builder.py              <- build your own prior map from /lidar3d/points + /odom_gt
└── src/
    └── bbs3d_relocalizer/             <- the ROS 2 (ament_cmake) package
        ├── package.xml
        ├── CMakeLists.txt             <- links /usr/local/lib/libcpu_bbs3d.so + PCL + OpenMP
        └── src/
            └── relocalizer_node.cpp   <- THE reference node (read this)
```

The BBS **library itself is not vendored** here — you build it once from upstream
(next section) and it installs into `/usr/local`. This package just links against it.

---

## 4. Build

### 4.1 Build & install the CPU BBS library (once)

The only dependencies of the core library are **Eigen3 (>= 3.4.0)** and **OpenMP**.
**No CUDA.** (If your Eigen is older than 3.4.0, clone `3d_bbs` with `--recursive` so
it uses its bundled `thirdparty/Eigen` submodule instead.)

```bash
sudo apt install -y cmake build-essential libeigen3-dev libomp-dev

git clone https://github.com/KOKIAOKI/3d_bbs.git
cd 3d_bbs
mkdir build && cd build

# -DBUILD_CUDA=OFF  ==  CPU-only build. THIS is the RK3588 / no-GPU path.
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_CUDA=OFF
make -j
sudo make install
```

`sudo make install` writes:

```
/usr/local/lib/libcpu_bbs3d.so
/usr/local/include/cpu_bbs3d/            (bbs3d.hpp, voxelmaps.hpp)
/usr/local/include/discrete_transformation/
/usr/local/include/pointcloud_iof/
```

### 4.2 Refresh the linker cache — **REQUIRED** (real gotcha)

```bash
sudo ldconfig /usr/local/lib
```

The node **link-time** finds the library by absolute path, so `colcon build` succeeds
without this. But at **run time** the dynamic loader searches the `ldconfig` cache; if
`/usr/local/lib` isn't in it, the node dies immediately with:

```
error while loading shared libraries: libcpu_bbs3d.so: cannot open shared object file
```

Run `ldconfig` once after installing the library (re-run it if you reinstall).

### 4.3 Build this package

**Environment gotcha (conda / PYTHONPATH).** ROS 2 Humble needs the **system
python3.10** (the one with `rclpy`/`empy`). If a **conda** env or a **venv** is active,
its python shadows ROS and `colcon build` fails with cryptic `empy`/`em`/`rclpy`
errors. Strip them first:

```bash
conda deactivate 2>/dev/null || true   # leave any conda env (repeat if stacked)
unset PYTHONPATH                        # drop conda/venv site-packages from python's path
source /opt/ros/humble/setup.bash       # now system python + ROS are first
```

Then build:

```bash
cd bbs3d_relocalization
colcon build
source install/setup.bash
```

> On the machine this repo came from, the three env-fix lines are packaged as
> `~/nav_ws_bbs/ros_env.sh` — `source` that instead if you have it.

---

## 5. Run

**Prerequisites (this node does NOT start them):** FAST-LIO (or any source of the
`odom -> ... -> lidar_link` TF chain) and a live `/lidar3d/points` stream must already
be running — for example the `fastlio_gazebo_sim` repo, or the real robot's stack.

```bash
ros2 launch launch/bbs3d_relocalizer.launch.py
# or override the map / knobs:
ros2 launch launch/bbs3d_relocalizer.launch.py map_pcd:=/path/to/your_map.pcd num_threads:=6
```

You should see, at startup and then every `reloc_period_sec`:

```
[relocalizer_node]: loaded prior map: 94624 points from .../maps/house3d.pcd
[relocalizer_node]: bbs3d_relocalizer up (reloc every 5.0s)
[relocalizer_node]: relocalized: score=8123  map->odom xyz=(0.142, -0.038, 0.001)  time=271ms
```

* **`score`** — how many source points landed in occupied map voxels (higher = better).
* **`map->odom xyz`** — the drift correction being applied. It should settle to a
  roughly constant value once localized; large jumps every cycle mean a bad/ambiguous
  match (see [Lesson 2](#lesson-2-score-threshold--degeneracy)).
* **`time`** — BBS solve time for that scan (per-query cost).

Confirm the transform is actually being published:

```bash
ros2 run tf2_ros tf2_echo map odom
```

If instead you see `no odom->lidar TF yet`, FAST-LIO / the TF chain isn't up.

---

## 6. Build your own prior map

`house3d.pcd` was captured in the AWS RoboMaker small-house Gazebo world. To make your
own, drive the robot around while accumulating scans into the map frame.

`tools/gt_map_builder.py` does this **in simulation**, where a perfect
ground-truth pose is available on `/odom_gt`. Each incoming scan is transformed
`lidar_link -> base_link -> world` using that ground-truth pose, voxel-deduplicated,
and saved as a binary xyz PCD on Ctrl-C:

```bash
# needs /lidar3d/points (PointCloud2) and /odom_gt (nav_msgs/Odometry) publishing
python3 tools/gt_map_builder.py --out maps/my_map.pcd --voxel 0.1
#   ... drive/teleop the robot to cover the whole area ...
#   Ctrl-C  ->  writes maps/my_map.pcd
```

Then point the node at it: `map_pcd:=$PWD/maps/my_map.pcd`.

**On the real robot there is no `/odom_gt`.** Build the prior map **offline** from a
mapping session instead: record a bag while driving, run a SLAM / LiDAR-odometry
package (e.g. FAST-LIO itself, LIO-SAM, or `3d_bbs`'s own voxelmap tooling) to get a
consistent trajectory, export the accumulated cloud, and downsample it to a clean PCD.

> **Map format matters.** The node uses a *minimal* built-in PCD reader
> (`load_pcd_xyz`) that only understands **binary** PCDs with fields exactly
> `x y z` as `float32`. ASCII PCDs, or clouds carrying intensity/rgb/normals, will not
> load. `gt_map_builder.py` already writes the correct format; if you export from
> another tool, convert to binary xyz first (e.g. with PCL / Open3D).

---

## 7. Key parameters

All are ROS parameters read in `relocalizer_node.cpp` and exposed as launch arguments.
"C++ default" is the fallback hardcoded in the node; "launch value" is what
`bbs3d_relocalizer.launch.py` sets. **Tune** marks the knobs you will actually touch.

| Parameter | C++ default | Launch value | Meaning | Tune? |
|---|---|---|---|---|
| `map_pcd` | *(empty — required)*¹ | `<repo>/maps/house3d.pcd` | Prior-map PCD (BBS target), binary xyz float32 | path |
| `map_frame` | `map` | `map` | Parent frame of the published transform | frame |
| `odom_frame` | `odom` | `odom` | Child frame of the published transform (FAST-LIO's odom) | frame |
| `lidar_frame` | `lidar_link` | `lidar_link` | TF frame of `/lidar3d/points`; `odom -> lidar_frame` must exist | frame |
| **`min_level_res`** | `0.5` | `0.1` | **Finest BBS voxel [m].** `0.1` -> ~9 cm pose accuracy, `0.5` -> ~57 cm. Smaller = tighter (≈ same ~270 ms here). | **yes** |
| `max_level` | `6` | `6` | BBS hierarchy depth. Coarsest voxel = `min_level_res · 2^max_level` — make it cover the map's extent | yes |
| **`num_threads`** | `4` | `4` | OpenMP threads for branch-and-bound (CPU cost) | **yes** |
| `yaw_range` | `3.14159` | `3.14159` | ± yaw search [rad]. `pi` = full 360° (no heading prior). Shrink if you know the heading | yes |
| `roll_pitch_range` | `0.10` | `0.10` | ± roll & pitch search [rad]. Small because the IMU gravity-aligns the scan; widen only if unlevel | yes |
| **`score_threshold_percentage`** | `0.0` | `0.0` | Reject a match scoring below this fraction of source points. `0` accepts everything; **>0 is safer** ([Lesson 2](#lesson-2-score-threshold--degeneracy)) | **yes** |
| **`reloc_period_sec`** | `4.0` | `5.0` | Seconds between BBS solves. Keep ≥ a few s so BBS doesn't starve odometry/nav | **yes** |
| **`src_leaf_size`** | `0.2` | `0.2` | Live-scan downsample leaf [m]. Larger = fewer points = faster query (bounds per-solve cost) | **yes** |
| `min_scan_range` | `0.5` | `0.5` | Drop returns closer than this [m] (robot self-hits) | yes |
| `max_scan_range` | `40.0` | `40.0` | Drop returns farther than this [m] (sparse/noisy) | yes |
| **`tf_tolerance`** | `0.1` | `0.1` | `map -> odom` is stamped `now() + this` [s]. **Do not set 0** ([Lesson 1](#lesson-1-future-date-the-transform-tf_tolerance)) | **critical** |
| `timeout_msec` | `0` | (unset) | If >0, abort a BBS solve after this long (`0` = no timeout) | opt |

¹ `map_pcd` has **no default** — the node aborts at startup with an explicit message if it
is unset. It used to default to an absolute dev-machine path, which silently became a
dangling path on any other machine and made "you forgot to set it" look like "the map file
is corrupt". The launch file always passes the repo-relative `maps/house3d.pcd`, so in
normal use you never set it by hand.

---

## 8. Three lessons worth remembering

These are real findings from getting this to work end-to-end with Nav2. All three are the
kind of thing that silently breaks navigation and is hard to diagnose.

### Lesson 1: future-date the transform (`tf_tolerance`)

**Symptom:** every Nav2 goal aborts, controller logs *"extrapolation into the future"*
or *"Lookup would require extrapolation…"*.

**Cause:** Nav2's controller needs `map -> base_link` **at the current instant**. If
this node stamps `map -> odom` with the *scan's* (past) time — or even exactly `now()`
— then by the time the controller does its lookup, the newest transform is already
slightly in the past, and any interpolation the controller wants lands **beyond** the
last stamp. TF refuses to extrapolate past the newest sample, and the lookup throws.

**Fix (in this node):** the fast 50 Hz timer stamps each re-broadcast at
**`now() + tf_tolerance`** (default 0.1 s), so the newest `map -> odom` is always
*slightly ahead* of wall-clock. The controller's lookup then falls safely *inside* the
buffer. This mirrors how AMCL uses `transform_tolerance`.

```cpp
ts.header.stamp = now() + rclcpp::Duration::from_seconds(tf_tolerance_);  // publish_tf()
```

Keep `tf_tolerance` at ~0.1 s. Setting it to `0` reintroduces the abort.

### Lesson 2: score threshold / degeneracy

**Symptom:** in a long plain corridor, an empty room, or a sparsely-mapped area, BBS
occasionally returns a **confident-looking but wrong** pose, and `map -> odom` jumps.

**Cause:** branch-and-bound returns the *highest-scoring* pose in the search space.
Where geometry is **ambiguous** (self-similar corridors, few distinctive features, thin
prior map), several very different poses score almost identically, and the winner can
be a **wrong-but-plausible** alignment. BBS has no notion of "I'm not sure" unless you
give it one.

**Fixes:**
1. **Reject low-quality matches.** Set `score_threshold_percentage > 0` (say `0.5`).
   `localize()` then only reports success (`has_localized()`) when enough source points
   actually land in occupied voxels; below that the node **keeps the last good
   `map -> odom`** instead of jumping to a garbage pose. Better a slightly stale
   correction than a wrong one.
2. **Refine after BBS.** Treat the BBS pose as a coarse *initial guess* and run a local
   **GICP/ICP** refinement of the scan against the map. This both sharpens accuracy and
   gives a fitness score you can gate on — a second, independent "is this actually a
   good match?" check. (Not implemented here; a natural next step for the student.)

The knob to reach for first is `score_threshold_percentage`; add GICP if you need
tighter accuracy or extra robustness in degenerate spaces.

### Lesson 3: run BBS off the TF-broadcast thread (multi-threaded executor)

**Symptom:** the robot drives, then **pauses for a moment every ~5 s**, then continues —
looks like a planning stutter, but it is periodic and matches `reloc_period_sec`.

**Cause:** this node has two timers — a **slow** one that runs `bbs3d_.localize()`
(hundreds of ms, occasionally seconds) and a **fast 50 Hz** one that re-broadcasts
`map -> odom`. Under a single-threaded `rclcpp::spin`, they share **one thread**, so while
`localize()` is computing, the fast timer **cannot fire** — `map -> odom` stops being
published for the whole solve. Its future-dated stamp expires, Nav2's controller can no
longer transform the robot pose (*"Unable to transform robot pose into global plan's
frame"*), skips control cycles, and the robot **stops until BBS finishes**. The pause
length ≈ the BBS solve time (so it is worst on the slow-tail frames, and **worse on
slower CPUs like the RK3588**).

**Fix (in this node):** a **`MultiThreadedExecutor`** plus two **callback groups** — the
heavy `relocalize()` on its own group/thread, the `publish_tf()` re-broadcast and the
point-cloud callback on another — so TF keeps flowing at 50 Hz no matter how long BBS
takes.

```cpp
cb_reloc_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive); // BBS
cb_fast_  = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive); // TF + sub
// ... assign cb_reloc_ to the reloc timer, cb_fast_ to pub_timer + subscription ...
rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
```

**Measured impact** (same route, sim): the *"Unable to transform"* errors went from
**20 → 0** and the periodic pauses disappeared, while BBS kept localizing normally
(median ~180 ms/solve). **Do not "simplify" this back to a single-threaded `spin`** — that
silently reintroduces the stutter. This decoupling is also why BBS being slow on the
RK3588 is acceptable: a slow solve only makes the global correction a little staler, it
no longer stalls the robot (see §9).

---

## 9. RK3588 / edge notes

The whole point of the CPU build is that the **RK3588 has no NVIDIA GPU**, so CUDA is
not an option. `-DBUILD_CUDA=OFF` produces exactly the library this board needs — there
is **no CUDA anywhere** in this pipeline.

BBS branch-and-bound is **CPU-heavy**. On the RK3588's 8 cores (4× A76 + 4× A55):

* **`num_threads` ≈ 4–6.** Leave headroom for FAST-LIO, Nav2, and the LiDAR driver;
  don't take all 8 cores or you starve the very odometry BBS depends on.
* **`reloc_period_sec` ≥ a few seconds.** Global relocalization only needs to correct
  slow drift; running it too often just burns cores. 5 s is a fine default.
* **Bound per-query cost with `src_leaf_size`.** Downsampling the live scan (0.2 m here)
  caps how many source points each solve iterates over — the dominant runtime factor.
* **Memory** scales with the **prior map size** and the **BBS voxel hierarchy**
  (`min_level_res`, `max_level`): a finer `min_level_res` and a bigger map mean more
  voxels held in RAM. Keep the prior map trimmed to the operating area and downsampled.

* **BBS latency is decoupled from motion (§8 Lesson 3).** Because the multi-threaded
  executor keeps `map -> odom` broadcasting while BBS computes, a *slow* solve on the
  RK3588 (expect roughly **2–3× the x86 numbers**, so ~0.5–1 s typical, a few seconds on
  the tail) only makes the global correction **a little staler** — it does **not** stall
  the robot. That is what makes this board viable: the real-time-critical component is
  **FAST-LIO** (which must keep up with the LiDAR frame rate), not BBS.

Net: this runs comfortably on the RK3588 as a slow **asynchronous background corrector** —
give it a few cores for a few hundred ms every few seconds; it does **not** need a
per-scan real-time budget, and thanks to the threading fix its latency never blocks
navigation. Numbers above the x86 baseline are **estimates** — benchmark on the actual
board (log `get_elapsed_time()` for the BBS median/p90; check `/odom` really holds its Hz).

---

## 10. The BBS API call sequence (from `relocalizer_node.cpp`)

The CPU library is `class cpu::BBS3D` (`#include <cpu_bbs3d/bbs3d.hpp>`). This node uses
it in two phases.

**Setup — once, in the constructor (target = prior map):**

```cpp
cpu::BBS3D bbs3d_;
bbs3d_.set_tar_points(map_points, min_level_res, max_level); // build voxel hierarchy from prior map
bbs3d_.set_trans_search_range(map_points);                   // xyz search bounds = map extent
bbs3d_.set_angular_search_range(min_rpy, max_rpy);           // (-rp,-rp,-yaw) .. (rp,rp,yaw)
bbs3d_.set_score_threshold_percentage(score_thresh);         // accept/reject cutoff
bbs3d_.set_num_threads(num_threads);                         // OpenMP parallelism
// optional: bbs3d_.enable_timeout(); bbs3d_.set_timeout_duration_in_msec(t);
```

**Per relocalization — the slow timer (source = live scan):**

```cpp
bbs3d_.set_src_points(src);          // range-filtered + downsampled live scan
bbs3d_.localize();                    // run branch-and-bound
if (!bbs3d_.has_localized()) return;  // below score threshold or timed out -> keep last pose
Eigen::Matrix4d T_map_lidar = bbs3d_.get_global_pose();   // 4x4 pose of scan origin in map
int   score = bbs3d_.get_best_score();      // #source points in occupied voxels
double ms   = bbs3d_.get_elapsed_time();    // solve time
```

Then the node composes the transform it actually publishes:

```cpp
T_map_odom = T_map_lidar * T_odom_lidar.inverse();   // T_odom_lidar from tf2 (odom->lidar_link)
```

Other handy library calls (see `bbs3d.hpp`): `get_best_score_percentage()` (score as a
fraction of source points — the same quantity `score_threshold_percentage` gates on),
`has_timed_out()`, and the `save_voxelmaps_pcd()` / `load_voxel_params()` family for
pre-building and reloading the voxel hierarchy to skip startup cost.

---

## Credits & license

* **3D-BBS** — Koki Aoki, Kenji Koide, Shuji Oishi, Masashi Yokozuka, Atsuhiko Banno,
  Junichi Meguro. *"3D-BBS: Global Localization for 3D Point Cloud Scan Matching Using
  Branch-and-Bound Algorithm."* ICRA 2024. Upstream:
  <https://github.com/KOKIAOKI/3d_bbs>. Please star their repo.
* This relocalizer package is provided under the MIT license (see `package.xml`), as
  reference material for study and edge deployment.
