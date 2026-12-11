# tracer-mini-dora-node

AgileX Tracer Mini (differential drive) for [Dora Nav](https://github.com/dora-rs/dora-nav): a robot
package that plugs into Dora Nav from outside its source tree, built like
[hunter-se-dora-node](https://github.com/dorobot-org/hunter-se-dora-node). Dora Nav provides planning,
localization, control and the safety gate; this package provides what is specific to the Tracer Mini:

| Part | Where |
| --- | --- |
| Client: AgileX CAN protocol V2 codec, SocketCAN transport (importable without dora) | `tracer_mini_node/client/` |
| Dora Nav chassis adapter node (Dora Nav `docs/CHASSIS_CONTRACT.md` v1: `cmd_vel` / `arm` / `estop` / `tick` in, `odom` / `state` out) | `tracer_mini_node/chassis_node.py`, started by `nodes/chassis.py` or `tracer-mini-chassis` |
| Hardware double for Dora Nav's conformance L1 (vcan0 only) | `tracer_mini_node/double/`, started by `nodes/fake_base.py` |
| Robot profile, conformance kit, body model for Studio | `robots/agilex_tracer_mini/` |
| Driver description (paths relative to this package) | `robots/_drivers/agilex_tracer_v2.yaml` |
| Site: the garage on the Orin (absolute map paths, this machine's) | `sites/tracer_garage_20261121/` |
| Bench without dora (`listen` sends nothing; a failing log never holds back a stop frame) | `tools/tracer_bench.py` |
| Package manifest (format 1.0: the interface versions it requires, the Dora Nav commits it was accepted with) | `dora_nav_package.yaml` |

The Tracer's lidar (Livox Mid-360, with its IMU) driver is Dora Nav's own, reused.

## Where it comes from

The chassis node is a Python port of Dora Nav's in-tree C++ node `modules/chassis/tracer_dora_node` (driver
`tracer_agilex`, verified on the car 2026-11-21/22/25), with raw SocketCAN instead of ugv_sdk. The state machine,
every timing and every cap are the same; the C++ node's 25 TracerCore tests and its e-stop parsing tests are ported
one by one (`tests/test_tracer_core.py`), and `tests/test_replay_car.py` replays CAN recordings made on the car with the
C++ node and compares what this node sends with what the C++ node sent (arm / disarm, remote takeover, a pulled CAN
cable, a navigation goal): same frames, standby within one tick.

The profile is Dora Nav's `robots/tracer_mini` with this package's driver; the site is Dora Nav's
`sites/garage_20261121`. Names differ from Dora Nav's (`agilex_tracer_mini`, `agilex_tracer_v2`,
`tracer_garage_20261121`) because a package may not shadow Dora Nav. `robot_id`, `apps_dir` and `dataflow_name` stay
`tracer` / `tracer` / `tracer-nav`. A render from this package equals Dora Nav's in-tree Tracer render (fd24411) except
the chassis node's path (this package's `nodes/chassis.py` instead of `build/.../tracer_dora_node`), the Studio
model's path, the comments and the render id: every node config, input and output is the same.

Differences from the C++ node:
- `control_mode` 2 (ugv_sdk: UART) counts as remote control, like 3 (the Hunter SE reports its remote as 2).
- Base frames are timed by the kernel's receive time (`SO_TIMESTAMP`), not by when the node reads them, so a stalled
  event loop cannot make old feedback look fresh (the C++ node had ugv_sdk's receive thread for that). Only 0x211 and
  0x221 count as the base being heard (ugv_sdk also counts 0x241).
- An error while handling one event is logged and the node goes on ticking; whatever ends the event loop (Stop, a
  signal, the stream ending, an error), the stop sequence runs before the CAN socket closes. A CAN receive error
  (adapter unplugged) looks like a silent base. Exit 1 after an error, so dora restarts the node, disarmed.
- The system state (0x211: remote control, faults, battery) is judged on its own (review 2026-11-29): arming needs a
  0x211 within `base_silent_s`, and while armed, 0x221 still fresh but no 0x211 for `base_silent_s` stops the base
  (`base_state_silent`). The C++ node takes any frame as the base being heard, so 0x221 alone kept it armed and blind
  to the remote and to faults. On the car 0x211 comes every 0.200 s (every M5 recording); a pulled cable (both
  silent) is still `base_silent` at the C++ node's time.
- The double keeps `control_mode` 3 when the node sends a standby during remote control, as the car does (the
  in-tree double drops to 0).

## Install

```bash
git clone https://github.com/dorobot-org/tracer-mini-dora-node.git
pip install -e "tracer-mini-dora-node[dev]"      # optional: nodes/*.py run from the clone without installing
```

dora itself (`dora-rs` 1.1.0, the version Dora Nav pins) comes with Dora Nav's environment; `.[runtime]` pins it too.

## Use with Dora Nav

Dora Nav is only read (its build is needed for the other nodes); everything generated goes into a workspace outside
both trees. From the Dora Nav checkout:

```bash
P=<path to this package>; W=<workspace>
python3 tools/profile/render.py --robot agilex_tracer_mini --site tracer_garage_20261121 --package $P --workspace $W
python3 tools/conformance/run.py check --robot agilex_tracer_mini --site tracer_garage_20261121 --level 2 --package $P --workspace $W
cd $W/apps/tracer && dora start tracer-nav.gen.yml --name tracer-nav --detach     # on the car: disarmed until an explicit arm
python3 tools/conformance/run.py live preflight --robot agilex_tracer_mini --package $P --workspace $W
```

L1 needs `vcan0`; L2 needs the Studio nav-bridge build (`STUDIO_BRIDGE_DIR`) and, for the N2 checks, eclipse-zenoh
1.10.2 importable (`PYTHONPATH`); `live` steps on the real car each need the operator's go (Dora Nav
`docs/INTEGRATION.md`). Dora Nav's boot autostart (`apps/common/autostart.sh`) renders only robots inside Dora Nav
for now, so from this package the dataflow is started by hand.

## Execution /2 (simulation only)

> **Experimental / 实验性：** the execution /2 interface in this package (`nav-exec/2`, `execution_v2.schema.json`) is a working draft used by an early ARP (Agentic Robot Protocol) prototype. It may change without notice and is not a published ARP specification.
>
> 此处的 execution /2 接口（`nav-exec/2`、`execution_v2.schema.json`）是 ARP（智能体机器人协议）早期原型所用的工作草案，可能随时变更，不是已发布的 ARP 规范。

`tracer_mini_node/execution/` is the Tracer's driver side of Dora Nav's execution /2 (nav-exec/2): the drive authority
(bind, fences, health, arm on a 0x211 that shows CAN mode), per-role feedback (system and linear_motion from the base,
yaw_motion from the Mid-360's IMU) and the source binding. Its values are `robots/agilex_tracer_mini/execution_v2.yaml`.
The /2 render admits simulation profiles only, never the car: from a Dora Nav with dora-rs/dora-nav (5b4d81db) (5b4d81db),

```bash
python3 tools/profile/render.py --robot agilex_tracer_mini --site tracer_garage_20261121 --package $P --workspace $W \
    --execution tests/execution_v2/profiles/agilex_tracer_mini.yaml
```

writes `$W/apps/tracer-execution/` (no `bringup.env`; the /1 app is not touched). Dora Nav's offline integration graph
(`tests/runtime_v2/graph.py`, `prepare_graph(..., robot=TRACER_MINI)`) runs this package's `tests/runtime_v2/node.py`:
the /2 runtime on a differential plant. The driver description's `execution` block (1.2) and the /2 port types
(chassis contract 1.3) need a newer core than the Tracer's verified one ("Dora Nav versions").

## The base (Tracer Mini, AgileX CAN protocol V2, 500 kbit/s, USB-CAN `can_usb`)

- The base sends 0x221 (motion: v mm/s, w 0.001 rad/s) at 50 Hz, 0x211 (system: vehicle state, control mode,
  battery 0.1 V, error code) at 5 Hz, 0x241 (remote) at 20 Hz, 0x251 / 0x252 (motors), 0x262, 0x311 (odometry).
  The node reads 0x211 and 0x221 only.
- The node sends 0x421#01 (CAN command mode) once on arm, 0x111 (v, w) every 20 ms while armed, 0x421#00 (standby)
  after every stop.
- `control_mode` 3 while the remote has taken over (`211#0003...`); the base stays in 3 until the remote hands back,
  standby requests notwithstanding. The firmware stops by itself ~0.65 s after the last 0x111.
- When the CAN cable is out the USB-CAN adapter queues frames and sends them on reconnect (2026-11-22: 21 queued
  0x111 within 5.5 ms): hence zeros as soon as the base feedback is older than `link_fresh_s` 0.15 s.

## Odometry (`odom.wheel/v2`)

`odom` is the v1 JSON plus `header.stamp_mono`: host `CLOCK_MONOTONIC` seconds (`time.monotonic()`) of the 0x221
frame whose v / w the odometry integrates. The node's tick time `t` is `time.monotonic() - t0` (process-relative);
the frame's receive time on that clock (`TracerCore.motion_t`, receive time minus the drain age) plus `t0` gives
`stamp_mono`. `header.timestamp` stays that process-relative `t`; nothing else changes. Before the first 0x221 there
is nothing to integrate and `stamp_mono` is the tick's own time. Two ticks between 0x221 frames carry the same
`stamp_mono`.

`odom_yaw_scale` (config, optional, default 1.0, a factor in [0.5, 1.5]) multiplies the base's reported w in the
odometry: in the integrated yaw and in `twist.angular.z`. v and the commands sent to the base are not touched. The
Tracer Mini's tracks slip when turning, so the base over-reports w: on this car (garage floor, 2026-11-30) the
reported turning was 1.12-1.15 times the turning seen by Cartographer on an RPLIDAR A2M8 (yaw scale 0.87-0.89 over 1 s
windows, steady across spins in place, tight and wide turns, in two drives of 4 and 13 min; distance scale 1.00-1.02).
A per-metre yaw bias on top did not carry from one drive to the other, so it is not modelled. The driver's default
config has `odom_yaw_scale: 1.0` (Dora Nav's render accepts only `chassis.params` keys the default has);
agilex_tracer_mini_2d sets 0.88 (on the car 2026-12-02 through Dora Nav 3f09e30: 3 garage loops + the start mark,
22/22 goals SUCCEEDED, error median 2.0 cm, max 4.9 cm; at 1.0 the 20-loop run had 2.2 / 4.5 cm). agilex_tracer_mini
keeps 1.0: nothing in its flow reads the wheel odometry (localization from the Mid-360).

## Behaviour

Boots disarmed and sends nothing (odometry from 0x221 is integrated meanwhile); arm refused when stopping,
e-stopped, no 0x211 within `base_silent_s` 1.0 s, remote control (`control_mode` 2 or 3), e-stop or fault on the
base, or battery below `min_battery_v` 22 V. Armed: every 20 ms the latest `cmd_vel` capped to v in [0, `max_v`]
(no reverse) and |w| <= `max_w`, or zeros when the command is older than `cmd_timeout_s` 0.5 s or the base feedback
older than `link_fresh_s` 0.15 s. It disarms itself on `base_silent`, `rc_override`, `base_fault`,
`base_state_silent`, `base_not_in_can_mode` (1.0 s after arming), `upstream_lost`, `estop`, `disarm` and `shutdown`: zeros for
`stop_hold_s` 0.5 s, then 0x421#00. After a `base_silent` stop, one more 0x421#00 when the base is back still in CAN
mode. A malformed `estop` message is an e-stop. The `state` (every 0.2 s and on change) carries the optional `rc` of
chassis contract 1.1 (2026-11-30, as Dora Nav's in-tree node since its `deb42d4`): true while `control_mode` is 2 or 3,
the same test as the arm refusal and `rc_override`; left out before the base's first 0x211. The in-tree C++ node
counts only 3 (the Tracer Mini reports its remote as 3), so the two differ only for a serial controller (2).

## Dora Nav versions

`dora_nav_package.yaml` (manifest format 1.0, Dora Nav `docs/INTEGRATION.md` section 9) declares what this package
needs: robot profile `>=1.4,<2` (1.3: the simulator's scan `dropout` in `agilex_tracer_mini_2d`; 1.4: the sites'
`replay:` datasets), driver description `>=1.2,<2` (`odom_type`, 1.1; the optional /2 `execution`, 1.2),
chassis contract `>=1.3,<2` (the state's optional `rc`, 1.1; the opt-in /2 port types, 1.3), sensor formats MID360 and
IMU_JSON. Earlier verified cores without the execution overlay (e.g. `3f09e30`) predate driver description 1.2 and
refuse this package: /1 L0-L4 run again on a core with the execution overlay first. A Dora Nav with interface versions
(`contracts/versions.yaml`, R1, 2026-11-30 or
later) checks them before it reads any file here and names both versions when they do not match; one from before R1
(`fd24411`, which this package was accepted with, see `verified`) does not check.

## 2D lidar

The RPLIDAR A2M8 driver that was here (PR #1) moved, with its history, to the 2D lidar package
[dora-nav-lidar2d](https://github.com/dorobot-org/dora-nav-lidar2d) (driver `rplidar_a2m8` and the obstacle
module `scan_to_base`): a lidar is not part of the base. Profiles that use it list that package next to this one.

## The simulated garage (`sim_garage_carto`)

`sites/sim_garage_carto` is the garage in the simulator: the `garage_20261121` grid is the simulated world (the
start pose and goals are `tracer_garage_carto`'s), with a Cartographer map that carto2d built **in the simulator** from
that grid's scans (nav modules P3: then the real A2M8 map did not match the scans sim2d made from `garage_20261121`,
and carto2d stayed at trust 2 in L2 on `tracer_garage_carto`; since P4 that site simulates its own map's grid, see
below). The map and the L1-loc dataset are generated, not committed:

```bash
export NAV_DATASETS=/home/nvidia/nvme/tracer_slam/datasets      # where the dataset is written (the site's replay: names it)
tools/sim_garage_carto.sh --core <Dora Nav, nav modules P3 or later>   # a dora coordinator up; NAV_LIDAR2D / NAV_CARTO
                                                                       # default to the checkouts next to this one
```

It runs the core's `make_sim_map.py` (carto2d's mapping flow, one lap from the start pose back to it, ending on its
4.4 deg heading; a new version under `/home/nvidia/nvme/tracer_slam/maps/sim_garage_carto`) and then `make_dataset.py`
(the same lap recorded: `$NAV_DATASETS/tracer_mini_2d_sim_garage.navrec`). The profile's `modules.sim2d` makes the
simulated scan A2M8-like: 1 cm range noise, 2 % of the returns missing, a little odometry noise. The tour stands
still until carto2d is mapping, so the map's first and last nodes are both at the start pose (its frame T).

Then L0-L2 (L1-loc replays the dataset the site's `replay:` names; L2 runs carto2d in the loop on the new map):

```bash
python3 <Dora Nav>/tools/conformance/run.py check \
  --robot agilex_tracer_mini_2d --site sim_garage_carto --level 2 \
  --package <this> --package <dora-nav-lidar2d> --package <dora-nav-cartographer> --workspace <W>
```

## The real garage (`tracer_garage_carto`)

The site the car runs (Dora Nav nav modules P4, robot profile 1.4). It has no `map.grid_yaml`: the planner, the Studio
bridge and, in the conformance suite, sim2d's world are the grid of carto2d's map bundle (the A2M8 map made on the car,
`garage_20261201_carto_core`), at the version carto2d is pinned to. So carto2d localizes in L2 on the map it uses on the
car, and the formal real-car L4 report can stand on this site's own L0-L2. Its L1-loc dataset is recorded on this
site, generated, not committed:

```bash
export NAV_DATASETS=/home/nvidia/nvme/tracer_slam/datasets
tools/garage_carto_dataset.sh --core <Dora Nav, nav modules P4 or later>   # a dora coordinator up
```

It runs only the core's `make_dataset.py` (no map is built) on a lap that keeps at least 0.67 m from occupied or unknown
cells of the real grid and ends on the start pose and heading: `$NAV_DATASETS/tracer_mini_2d_garage_carto.navrec`, the
file `sites/tracer_garage_carto/site.yaml` names in `replay:`. Then the same `run.py check` with
`--site tracer_garage_carto`.

**After the map is rebuilt** (a new version under `garage_20261201_carto_core`, or another bundle in `carto2d_map`),
re-record the dataset before the next `run.py check`: it was recorded in the simulated world of the grid at the
version pinned then, and L1-loc cannot tell (the dataset's meta names the robot and the site, not the map version).
Check first that the lap in `tools/garage_carto_dataset.sh` still keeps clear of the new grid's walls.

## Status

- **2026-12-03, Orin, real car, L4 on Dora Nav `b7e7d21` (nav modules P4, merged into `feature/hunter-se`):**
  `agilex_tracer_mini_2d` at `tracer_garage_carto`, from the Orin's deployment (read-only core, this package `5b3ab95`,
  `dora-nav-lidar2d` `f895064`, `dora-nav-cartographer` `a09c6d7`, workspace `ws/tracer2d_b7e7d21`): check report
  L0-L2 **81 PASS** (L1-loc on the site's own dataset, p95 0.012 m; L2 with carto2d in the loop on the A2M8 map's
  grid, p95 0.011 m / 0.22 deg), then the eight L4 checks on the real car, every step with the operator's go: a 0.88 m
  goal SUCCEEDED in 7.0 s, 2.5 cm / 5.4 deg off; estop and release on the navigation gate. Report level **L4, 89 PASS,
  0 FAIL, 0 SKIP**, no warnings. `kit.yaml` claims 4 (was 2). The same day the Orin rebooted and the `dora-nav` unit
  came back on this deployment by itself.
- **2026-12-02, Orin, Dora Nav `9ad6eaf` (nav modules P3, branch `feature/nav-modules-p3`):** `agilex_tracer_mini_2d`
  on `sim_garage_carto` (map and dataset generated by `tools/sim_garage_carto.sh`), with `dora-nav-lidar2d` `f895064`
  and `dora-nav-cartographer` `2be2c46`: L0-L2 **80 PASS, 0 FAIL, 0 SKIP**, level L2. L1-loc: poses 10.00 Hz, p95
  0.010 m / 0.40 deg, back after the near and the far initial pose in 0.47 s / 2.32 s; L2 with carto2d in the loop:
  goals P and P5 SUCCEEDED, p95 0.009 m / 0.36 deg. `kit.yaml` claims 2 (was 1). On `tracer_garage_carto` L1 now gives
  44 PASS and the nine `loc.*` SKIP (the dataset belongs to `sim_garage_carto`), so that site reports level L0.
- **2026-12-01, Orin, Dora Nav `3f09e30` (nav-modules merged):**
  - the Orin's deployment moved to a read-only clone of `3f09e30`; `agilex_tracer_mini` from it: L0-L2 69 PASS and
    real-car L4, 77 PASS, 0 FAIL, 0 SKIP (a 0.39 m goal in 3.4 s, 2.8 cm off);
  - new robot **`agilex_tracer_mini_2d`** (A2M8 -> Cartographer 2D + `scan_to_base`, the Mid-360 unused; render with
    `--package` this, `dora-nav-lidar2d`, `dora-nav-cartographer`; site `tracer_garage_carto`): L0-L1 44 PASS and all
    eight L4 checks on the real car (report level L1 until the simulation has 2D scans), then a long run of 20 garage
    loops, 140/140 goals in about 26 min, error median 2.2 cm, max 4.5 cm;
  - `agilex_tracer_v2` declares `odom_type: odom.wheel/v2`; `requires` robot_profile / driver_description >=1.1, so
    this package needs a Dora Nav with nav modules (3f09e30 or later).
- **2026-12-01, Orin, real car, L4 (72 PASS, 0 FAIL, 0 SKIP) on Dora Nav `90c80de` (R4):** a read-only clean
  checkout of the core + this package (`901c79c`) from a workspace; the Orin's `dora-nav` unit now boots the workspace
  (`install_autostart.sh tracer --workspace W --package P`, `ROBOT` / `SITE` in `~/.config/dora-nav/env` set to
  `agilex_tracer_mini` / `tracer_garage_20261121`). L0-L2 64 PASS from the same core and workspace; on the car:
  preflight, arm, a 0.51 m goal (SUCCEEDED in 4.0 s, 1.5 cm and 6.85 deg off), disarm, e-stop, release. Nothing in the core
  written (`find -newer`). `kit.yaml` claims 4 as before. Report: Dora Nav
  `docs/superpowers/reports/2026-12-01-tracer-r4-report_l4.json` (dora-nav 1388ca7).
- 2026-11-30, Xavier (container), Dora Nav `f032f23` (R3): level with Dora Nav's in-tree `tracer_mini` (the optional `rc`, the `super_lio` values); from workspaces L0-L2 64 PASS (`C2.rc_flag` included), boot and stop from a workspace with a vcan0 copy, rollback to `apps/tracer/autostart.sh` and back. Not on the car; the Orin's deployment is still in-tree (switch: Dora Nav R4).
- 2026-11-29, Orin, Dora Nav `fd24411`, after the review fixes (package `de983c3`): conformance L2 again 63 PASS,
  0 FAIL, 0 SKIP, nothing written in Dora Nav, provenance clean on both. 87 tests here.
- 2026-11-28, Orin, Dora Nav `fd24411` (a clean checkout, nothing in it written during the run): conformance L2,
  63 PASS, 0 FAIL, 0 SKIP (the double on vcan0 + simulation in the garage map, goals P and P5, navigation interface
  N1 / N2). The same set as Dora Nav's in-tree `tracer_mini` (64: plus `static.golden`, which only the in-tree Tracer
  has). Report `meta.package_provenance` = this package's commit, clean. 80 tests here, the vcan0 ones included.
- **2026-11-29, real car, L4 (71 PASS, 0 FAIL)** with this package's node (package `718f3fb`, Dora Nav `fd24411`, Orin,
  the garage), every step with the operator's go; `kit.yaml` claims 4:
  - listen-only bench first (`tracer_bench.py listen`): 10 s, 0 frames sent; 0x211 5.0 Hz, 0x221 50.0 Hz;
  - started disarmed: 10 s of candump, no 0x111 / 0x421;
  - arm: one `421#01`, then `111` at 50.0 Hz, zeros; the base to CAN mode (1);
  - remote takeover while armed: `rc_override`, zeros, `421#00` 0.514 s after the base's first remote 0x211, then
    nothing for the rest of the 60 s capture (the remote handed back included);
  - a 0.55 m goal (turn and drive): SUCCEEDED in 5.5 s, 1.5 cm off; 0x111 at 50 Hz (largest gap 23 ms), v 0..0.145
    m/s, w -0.552..0.361 rad/s (caps 0.2 / 0.6);
  - disarm (zeros, `421#00`, silence), e-stop and release;
  - USB-CAN pulled for ~4.5 s and plugged back: the node kept running (no restart), logged `No such device` then
    `CAN socket on can_usb reopened`; preflight, arm and disarm passed again after it.
  The same day Dora Nav's in-tree `tracer_mini` (C++ node) passed L4 on fd24411 too (72 PASS).

## Tests

```bash
python3 -m pytest -q          # client, adapter logic, the double, replays of the car; no dora needed
```

`test_sim_garage_carto_renders_with_the_three_packages` renders `agilex_tracer_mini_2d` on `sim_garage_carto` through
a Dora Nav core: set `DORA_NAV_CORE` (and `NAV_LIDAR2D` / `NAV_CARTO` when those packages are not next to this one);
it skips until `tools/sim_garage_carto.sh` has made the map. `test_tracer_garage_carto_plans_on_the_bundle_s_grid`
renders `tracer_garage_carto` the same way and checks that the planner, sim2d and the Studio bridge take the map
bundle's grid.

`tests/test_main_vcan.py` runs the node's `main()` against a stand-in base on `vcan0`. It is opt-in because it puts
frames on the shared `vcan0`: `TRACER_VCAN_TESTS=1 python3 -m pytest -q tests/test_main_vcan.py`, when nothing else
uses `vcan0` (not during a conformance L1 run).

With `DORA_NAV_ROOT=<Dora Nav checkout>` the cross-repo tests run too (`tests/test_execution_render_v2.py`, skipped
without it): the /2 render of this package, Dora Nav's integration graph running `tests/runtime_v2/node.py` (routes
straight, curve, final_heading; driver faults drop_fence, drop_ack; in process, no dora) and the /1 render against
master's. They need dora-rs/dora-nav (5b4d81db) (5b4d81db) or later.


## License

Apache-2.0. The body model `robots/agilex_tracer_mini/model/tracer_mini.stl`: see its `NOTICE.md`.
