"""Check both deployment profiles without starting a controller or chassis."""

import json
from pathlib import Path
import runpy

import pytest
import yaml

from outdoor_nav.configuration import validate


ROOT = Path(__file__).resolve().parents[1]
RANGER = "outdoor_dwb_critics::DelayAwareDWBController"
GRID = {"rolling": True, "width": 200, "height": 200, "origin": [-100., -100.], "resolution": .1}


def test_ranger_uses_smoother_history_and_external_feedback():
    path = ROOT / "config/nav2_params.ranger.yml"
    runtime = validate({"params_file": str(path)})
    assert runtime["ranger_segments"] and runtime["global_grid"] == GRID
    assert not runtime["policy"]["motion_enabled"]
    for option in ("ranger_mid360", "low_latency_inputs"):
        assert runtime["policy"][option] is False
        with pytest.raises(ValueError, match=option):
            validate({"params_file": str(path), "policy": {option: "false"}})
    params = yaml.safe_load(path.read_text())
    controller = params["controller_server"]["ros__parameters"]
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert controller["odom_topic"] == smoother["odom_topic"] == "/outdoor/odom"
    assert smoother["smoothing_frequency"] == 20
    follow = controller["FollowPath"]
    assert follow["plugin"] == RANGER
    assert follow["steering_delay_s"] == .14
    assert follow["trajectory_generator_name"] == "outdoor_dwb_critics::DelayTrajectoryGenerator"
    assert follow["steering_command_history_topic"] == "/navigation/controller_command"
    assert follow["StraightPreview.class"] == "outdoor_dwb_critics::StraightPreviewCritic"
    assert {"BaseObstacle", "StraightPreview"} <= set(follow["critics"])
    assert (follow["vx_samples"], follow["vtheta_samples"], follow["sim_time"]) == (12, 120, 3.0)


@pytest.mark.parametrize("profile", ["example", "ranger"])
def test_launch_preserves_controller_and_deployment_policy(tmp_path, profile):
    launch = pytest.importorskip("launch")
    pytest.importorskip("launch_ros")
    config = {"params_file": str(ROOT / f"config/nav2_params.{profile}.yml"),
              "run_dir": str(tmp_path), "policy": {"max_speed_mps": .27}}
    if profile == "ranger":
        config["global_grid"] = GRID
        config["policy"].update(ranger_mid360=True, low_latency_inputs=True, transform_tolerance_s=.2)
    runtime = tmp_path / "runtime.json"
    validated = validate(config)
    assert validated["ranger_segments"] == (profile == "ranger")
    runtime.write_text(json.dumps(validated))
    context = launch.LaunchContext()
    context.launch_configurations["runtime"] = str(runtime)
    runpy.run_path(str(ROOT / "outdoor_nav/service.launch.py"))["nodes"](context)
    params = yaml.safe_load((tmp_path / "effective_nav2.yaml").read_text())
    controller = params["controller_server"]["ros__parameters"]
    assert controller["controller_plugins"] == ["FollowPath", "StairsFollowPath"]
    expected = RANGER if profile == "ranger" else "dwb_core::DWBLocalPlanner"
    assert controller["FollowPath"]["plugin"] == expected
    assert controller["FollowPath"]["max_vel_x"] == .27
    if profile == "ranger":
        assert controller["FollowPath"]["transform_tolerance"] == .2
        assert controller["FollowPath"]["steering_delay_s"] == .14
    assert params["velocity_smoother"]["ros__parameters"]["max_velocity"][0] == .27
    grid = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert grid["rolling_window"] == (profile == "ranger")
    assert grid["width"] == grid["height"] == 200
    assert grid["resolution"] == .1
    assert grid["update_frequency"] == grid["publish_frequency"] == 2.
    assert grid["always_send_full_costmap"]
