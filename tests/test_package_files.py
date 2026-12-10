"""The package is self-consistent the way Dora Nav's tools read it (docs/INTEGRATION.md section 9): the manifest
names what is here, the driver description's paths exist relative to the package root, the profile uses the driver
and the double, the site's map paths are absolute. Dora Nav's own L0 (static.*) checks the rest."""
import json
import os

import pytest

yaml = pytest.importorskip("yaml")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(*rel):
    with open(os.path.join(ROOT, *rel)) as f:
        return yaml.safe_load(f)


def test_manifest_names_what_is_here():
    m = load("dora_nav_package.yaml")
    assert m["manifest_version"] == 1 and m["package"] == "tracer-mini-dora-node"     # manifest format 1.0 (R1)
    assert m["requires"]["chassis_contract"] == ">=1.3,<2" and m["requires"]["robot_profile"] == ">=1.4,<2"
    assert m["requires"]["driver_description"] == ">=1.2,<2"   # odom_type (agilex_tracer_v2), 2D variant, /2 `execution` block
    assert all(len(v["core"]["commit"]) == 40 and len(v["package_commit"]) == 40 for v in m["verified"])
    assert sorted(m["provides"]["robots"]) == sorted(d for d in os.listdir(os.path.join(ROOT, "robots"))
                                                    if not d.startswith("_"))
    assert sorted(m["provides"]["drivers"]) == sorted(f[:-5] for f in os.listdir(os.path.join(ROOT, "robots", "_drivers")))
    assert sorted(m["provides"]["sites"]) == sorted(os.listdir(os.path.join(ROOT, "sites")))


def test_driver_paths_are_the_package_s():
    d = load("robots", "_drivers", "agilex_tracer_v2.yaml")
    assert d["name"] == "agilex_tracer_v2" and d["kind"] == "chassis" and d["implemented"] is True
    for rel in (d["config"]["default"], d["node"]["path"], d["double"]["program"]):
        p = os.path.join(ROOT, rel)
        assert os.path.isfile(p), rel
    for rel in (d["node"]["path"], d["double"]["program"]):
        assert os.access(os.path.join(ROOT, rel), os.X_OK), rel
    with open(os.path.join(ROOT, d["config"]["default"])) as f:
        default = json.load(f)
    assert set(d["config"]["required_params"]) <= set(default)
    assert d["node"]["outputs"] == ["odom", "state"]
    assert set(d["node"]["inputs"]) == {"cmd_vel", "arm", "estop", "tick"}
    assert d["double"]["args"] == ["--iface", "vcan0"]
    assert d["double"]["bind"] == {"params": {"port": "vcan0", "odom_yaw_scale": 1.0}}


def test_profile_uses_the_driver_and_keeps_the_tracer_names():
    r = load("robots", "agilex_tracer_mini", "robot.yaml")
    assert r["robot"] == "agilex_tracer_mini" and r["chassis"]["driver"] == "agilex_tracer_v2"
    assert (r["robot_id"], r["apps_dir"], r["dataflow_name"]) == ("tracer", "tracer", "tracer-nav")
    assert r["kinematics"]["type"] == "differential"
    assert os.path.isfile(os.path.join(ROOT, "robots", "agilex_tracer_mini", r["studio"]["model"]["file"]))
    k = load("robots", "agilex_tracer_mini", "kit.yaml")
    assert k["robot"] == "agilex_tracer_mini" and k["exceptions"] == []


def test_site_map_paths_are_absolute():
    s = load("sites", "tracer_garage_20261121", "site.yaml")
    assert s["site"] == "tracer_garage_20261121"
    assert all(os.path.isabs(p) for p in s["map"].values())
    assert {g["id"] for g in s["test_goals"]} == {"P", "P5"}


def test_profiles_set_only_chassis_params_the_driver_s_default_has():
    # Dora Nav's render refuses a chassis.params key that is not in the driver's default config ("unknown key").
    with open(os.path.join(ROOT, load("robots", "_drivers", "agilex_tracer_v2.yaml")["config"]["default"])) as f:
        default = json.load(f)
    for robot in ("agilex_tracer_mini", "agilex_tracer_mini_2d"):
        params = load("robots", robot, "robot.yaml")["chassis"]["params"]
        assert set(params) <= set(default), (robot, set(params) - set(default))
    assert default["odom_yaw_scale"] == 1.0          # the base's w as reported unless a profile says otherwise


def test_2d_profile_scales_the_odometry_s_turning():
    # Cartographer on the A2M8 turned 0.87-0.89 of the base's reported w (2026-11-30); 0.88 on the car 2026-12-02:
    # 22/22 goals, error median 2.0 cm. Nothing in the 3D flow reads the wheel odometry: left at 1.0.
    assert load("robots", "agilex_tracer_mini_2d", "robot.yaml")["chassis"]["params"]["odom_yaw_scale"] == 0.88
    assert "odom_yaw_scale" not in load("robots", "agilex_tracer_mini", "robot.yaml")["chassis"]["params"]


def test_carto_site_uses_the_map_built_through_the_core():
    s = load("sites", "tracer_garage_carto", "site.yaml")
    assert s["site"] == "tracer_garage_carto" and all(os.path.isabs(p) for p in s["map"].values())
    assert s["map"]["carto2d_map"] == "/home/nvidia/nvme/tracer_slam/maps/garage_20261201_carto_core/current"
    assert "grid_yaml" not in s["map"] and s["map"]["pcd"] == GARAGE + "/map.pcd"    # P4: the bundle's own grid plans
    assert s["replay"] == {"carto2d": DATASETS + "/tracer_mini_2d_garage_carto.navrec"}  # recorded at this site
    assert s["start_pose"] == {"x": -0.06, "y": 0.015, "yaw_deg": 4.4}


def test_the_double_binds_every_chassis_param_of_every_profile():
    # Dora Nav's L1 treats every chassis.params key as the robot's real link: the double's bind.params must override
    # each one with another value (docs/ROBOT_PROFILE.md, `double`), or the chassis checks refuse to run.
    bound = load("robots", "_drivers", "agilex_tracer_v2.yaml")["double"]["bind"]["params"]
    for robot in ("agilex_tracer_mini", "agilex_tracer_mini_2d"):
        for k, v in load("robots", robot, "robot.yaml")["chassis"]["params"].items():
            assert k in bound and bound[k] != v, (robot, k, v, bound)


# --- Dora Nav nav modules P3: the simulated garage (a map built in the simulator) and A2M8-like sim noise ---

SIM_MAP = "/home/nvidia/nvme/tracer_slam/maps/sim_garage_carto"
GARAGE = "/home/nvidia/nvme/tracer_slam/maps/garage_20261121"
DATASETS = "/home/nvidia/nvme/tracer_slam/datasets"
CARTO_MAP = "/home/nvidia/nvme/tracer_slam/maps/garage_20261201_carto_core"


def test_sim_garage_carto_is_the_garage_with_a_simulated_map():
    s, real = load("sites", "sim_garage_carto", "site.yaml"), load("sites", "tracer_garage_carto", "site.yaml")
    assert s["site"] == "sim_garage_carto" and all(os.path.isabs(p) for p in s["map"].values())
    assert s["map"]["carto2d_map"] == SIM_MAP + "/current"
    assert s["map"]["grid_yaml"] == GARAGE + "/map.yaml"                     # the world sim2d ray-casts
    assert s["replay"] == {"carto2d": DATASETS + "/tracer_mini_2d_sim_garage.navrec"}   # P4: named by the site
    assert s["start_pose"] == real["start_pose"] and s["test_goals"] == real["test_goals"]


def test_2d_profile_has_a2m8_like_sim_noise():
    assert load("robots", "agilex_tracer_mini_2d", "robot.yaml")["modules"]["sim2d"] == {
        "scan_sensor": {"noise_sigma": 0.01, "dropout": 0.02}, "odom": {"sigma_v": 0.01, "sigma_w": 0.01}}


def test_the_manifest_requires_robot_profile_1_4():
    assert load("dora_nav_package.yaml")["requires"]["robot_profile"] == ">=1.4,<2"   # 1.3 dropout; 1.4 site replay


def test_the_generator_script_needs_a_core_and_a_datasets_dir(tmp_path):
    import subprocess
    script = os.path.join(ROOT, "tools", "sim_garage_carto.sh")
    assert os.access(script, os.X_OK)
    env = {k: v for k, v in os.environ.items() if k not in ("DORA_NAV_CORE", "NAV_DATASETS")}
    r = subprocess.run([script], capture_output=True, text=True, env=env)
    assert r.returncode == 2 and "--core" in r.stderr, r.stderr
    (tmp_path / "tools" / "conformance").mkdir(parents=True)
    (tmp_path / "tools" / "conformance" / "make_sim_map.py").write_text("")       # a stand-in core
    r = subprocess.run([script, "--core", str(tmp_path)], capture_output=True, text=True, env=env)
    assert r.returncode == 2 and "NAV_DATASETS" in r.stderr, r.stderr


def test_sim_garage_carto_renders_with_the_three_packages(tmp_path):
    import subprocess
    core = os.environ.get("DORA_NAV_CORE")
    l2d = os.environ.get("NAV_LIDAR2D") or os.path.join(os.path.dirname(ROOT), "dora-nav-lidar2d")
    carto = os.environ.get("NAV_CARTO") or os.path.join(os.path.dirname(ROOT), "dora-nav-cartographer")
    if not core or not os.path.isfile(os.path.join(core, "tools", "profile", "render.py")):
        pytest.skip("DORA_NAV_CORE does not name a Dora Nav core (P3 or later)")
    for p in (l2d, carto):
        if not os.path.isfile(os.path.join(p, "dora_nav_package.yaml")):
            pytest.skip("no package at %s (NAV_LIDAR2D / NAV_CARTO)" % p)
    if not os.path.islink(os.path.join(SIM_MAP, "current")):
        pytest.skip("%s/current is not there yet: make it with tools/sim_garage_carto.sh" % SIM_MAP)
    r = subprocess.run(["python3", os.path.join(core, "tools", "profile", "render.py"), "--robot", "agilex_tracer_mini_2d",
                        "--site", "sim_garage_carto", "--package", ROOT, "--package", l2d, "--package", carto,
                        "--workspace", str(tmp_path)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    app = tmp_path / "apps" / "tracer2d"
    sim = json.loads((app / "gen" / "sim2d.json").read_text())
    assert sim["scan_sensor"]["dropout"] == 0.02 and sim["scan_sensor"]["noise_sigma"] == 0.01
    flow = yaml.safe_load((app / "tracer2d-nav.gen.yml").read_text())
    carto_map = next(n["env"]["CARTO_MAP"] for n in flow["nodes"] if "CARTO_MAP" in (n.get("env") or {}))
    assert carto_map.startswith(SIM_MAP + "/versions/"), carto_map


def test_the_dataset_script_tours_the_real_site_clear_of_its_walls(tmp_path):
    # P4: tracer_garage_carto's L1-loc dataset, a lap on the real map's grid (>= 0.67 m from occupied or unknown cells;
    # the farthest footprint corner is 0.37 m out), ending on the start pose and heading
    import subprocess
    script = os.path.join(ROOT, "tools", "garage_carto_dataset.sh")
    assert os.access(script, os.X_OK)
    text = open(script).read()
    assert 'WPS="1.0,0.0;3.0,0.0;3.1,1.45;0.5,1.45;0.0,0.5;-0.06,0.015"' in text
    assert "--final-yaw-deg 4.4" in text and "--site tracer_garage_carto" in text
    assert "make_sim_map" not in text and "tracer_mini_2d_garage_carto.navrec" in text   # records only, builds no map
    env = {k: v for k, v in os.environ.items() if k not in ("DORA_NAV_CORE", "NAV_DATASETS")}
    r = subprocess.run([script], capture_output=True, text=True, env=env)
    assert r.returncode == 2 and "--core" in r.stderr, r.stderr
    (tmp_path / "tools" / "conformance").mkdir(parents=True)
    (tmp_path / "tools" / "conformance" / "make_dataset.py").write_text("")       # a stand-in core
    r = subprocess.run([script, "--core", str(tmp_path)], capture_output=True, text=True, env=env)
    assert r.returncode == 2 and "NAV_DATASETS" in r.stderr, r.stderr


def test_tracer_garage_carto_plans_on_the_bundle_s_grid(tmp_path):
    # P4: without map.grid_yaml the planner, the Studio bridge and sim2d take the grid of carto2d's bundle, at the
    # version the localizer is pinned to
    import subprocess
    core = os.environ.get("DORA_NAV_CORE")
    l2d = os.environ.get("NAV_LIDAR2D") or os.path.join(os.path.dirname(ROOT), "dora-nav-lidar2d")
    carto = os.environ.get("NAV_CARTO") or os.path.join(os.path.dirname(ROOT), "dora-nav-cartographer")
    if not core or not os.path.isfile(os.path.join(core, "tools", "profile", "render.py")):
        pytest.skip("DORA_NAV_CORE does not name a Dora Nav core (P4 or later)")
    for p in (l2d, carto):
        if not os.path.isfile(os.path.join(p, "dora_nav_package.yaml")):
            pytest.skip("no package at %s (NAV_LIDAR2D / NAV_CARTO)" % p)
    if not os.path.islink(os.path.join(CARTO_MAP, "current")):
        pytest.skip("%s/current is not on this machine" % CARTO_MAP)
    r = subprocess.run(["python3", os.path.join(core, "tools", "profile", "render.py"), "--robot", "agilex_tracer_mini_2d",
                        "--site", "tracer_garage_carto", "--package", ROOT, "--package", l2d, "--package", carto,
                        "--workspace", str(tmp_path)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    gen = tmp_path / "apps" / "tracer2d" / "gen"
    version = os.path.join(CARTO_MAP, "versions", os.path.basename(os.readlink(os.path.join(CARTO_MAP, "current"))))
    assert json.loads((gen / "astar_planner.json").read_text())["map_yaml"] == version + "/map.yaml"
    assert json.loads((gen / "sim2d.json").read_text())["map_yaml"] == version + "/map.yaml"
    assert version + "/map.yaml" in (gen / "bridge.json").read_text()
