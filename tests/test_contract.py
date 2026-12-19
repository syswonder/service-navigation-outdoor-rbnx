import ast
from pathlib import Path
import threading
from types import SimpleNamespace
import pytest
import yaml
from outdoor_nav.configuration import validate
from outdoor_nav.core.tasks import TaskStore
from outdoor_nav.requests import submit

ROOT = Path(__file__).resolve().parents[1]


def cfg(**kw):
    return {"params_file": str(ROOT / "config/nav2_params.example.yml"),
            "ground_height_file": str(ROOT / "tests/fixtures/ground.synthetic.json"), **kw}


def test_safe_configuration_and_no_manufacturer_odom():
    c = validate(cfg())
    assert c["velocity_output_topic"] == "/robonix/nomotion/outdoor_cmd_vel"
    assert not c["policy"]["motion_enabled"]
    for value in ("", "cmd_vel", "/bad//topic", "/bad/", None):
        with pytest.raises(ValueError):
            validate(cfg(velocity_output_topic=value))
    with pytest.raises(ValueError):
        validate(cfg(topic_remap={"odom": "/ODOM"}))
    with pytest.raises(ValueError):
        validate(cfg(policy={"max_speed_mps": float("nan")}))
    with pytest.raises(ValueError):
        validate(cfg(policy={"max_speed_mps": 0.5}))


@pytest.mark.parametrize("profile", ["nav2_params.example.yml", "nav2_params.ranger.yml"])
def test_default_profiles_use_a_rolling_global_costmap(profile):
    config = cfg(params_file=str(ROOT / "config" / profile))
    source = yaml.safe_load(Path(config["params_file"]).read_text())
    global_map = source["global_costmap"]["global_costmap"]["ros__parameters"]
    assert global_map["rolling_window"] is True
    assert validate(config)["global_grid"] == {
        "origin": [-10.0, -10.0], "width": 20, "height": 20, "resolution": 0.1, "rolling": True,
    }


@pytest.mark.parametrize("static_map", [False, True])
def test_legacy_deployment_global_costmap(tmp_path, static_map):
    config = cfg()
    source = yaml.safe_load(Path(config["params_file"]).read_text())
    global_map = source["global_costmap"]["global_costmap"]["ros__parameters"]
    global_map.update(rolling_window=False, width=200, height=200, origin_x=-100.0, origin_y=-100.0)
    if static_map:
        global_map["plugins"].insert(0, "static_layer")
        global_map["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/map"}
    deployment = tmp_path / "outdoor_nav2.yaml"
    deployment.write_text(yaml.safe_dump(source))
    config["params_file"] = str(deployment)

    if static_map:
        runtime = validate(config)
        assert runtime["global_grid"]["rolling"] is False
        assert runtime["global_grid"]["width"] == 200
        assert runtime["nav2_params"]["global_costmap"]["global_costmap"]["ros__parameters"]["static_layer"] == (
            global_map["static_layer"]
        )
    else:
        with pytest.warns(FutureWarning, match="200 m fixed global costmap"):
            runtime = validate(config)
        effective = runtime["nav2_params"]["global_costmap"]["global_costmap"]["ros__parameters"]
        assert effective["rolling_window"] is True
        assert (effective["width"], effective["height"]) == (20, 20)
        assert (effective["origin_x"], effective["origin_y"]) == (-10.0, -10.0)
        assert effective["inflation_layer"] == global_map["inflation_layer"]
        local = runtime["nav2_params"]["local_costmap"]["local_costmap"]["ros__parameters"]
        assert (local["width"], local["height"]) == (8, 8)


def node():
    return SimpleNamespace(
        tasks=TaskStore(),
        state_lock=threading.RLock(),
        config={"fixed_arrival_m": 3.0, "float_arrival_m": 3.0},
        status=lambda *_: {"ready": True, "localization_grade": "fixed"},
    )


def payload():
    return {
        "frame_id": "map",
        "goal": {"x": 10.0, "y": 0.0},
        "reference_path": [
            {"x": 0.0, "y": 0.0},
            {"x": 0.0, "y": 10.0},
            {"x": 10.0, "y": 10.0},
            {"x": 10.0, "y": 0.0},
        ],
        "request_id": "a" * 32,
    }


def test_exact_reference_and_idempotence_and_replacement():
    n = node()
    p = payload()
    a = submit(n, p)
    assert (
        a["reference_path"] == p["reference_path"] and a["arrival_tolerance_m"] == 3.0
    )
    assert submit(n, p)["task_id"] == a["task_id"] and len(n.tasks.tasks) == 1
    with pytest.raises(ValueError):
        submit(n, {**p, "arrival_tolerance_m": 0.5})
    b = submit(n, {**p, "request_id": "b" * 32})
    assert (
        b["state"] == "accepted"
        and n.tasks.snapshot(a["task_id"])["state"] == "canceling"
    )


@pytest.mark.parametrize(
    "change",
    [
        {"frame_id": "odom"},
        {"goal": {"x": 9.0, "y": 0.0}},
        {"reference_path": []},
        {"reference_path": [{"x": float("inf"), "y": 0}]},
        {"request_id": "bad"},
        {"arrival_tolerance_m": 0},
        {"arrival_tolerance_m": True},
        {"localization_grade": "differential"},
    ],
)
def test_invalid_reference(change):
    with pytest.raises(ValueError):
        submit(node(), {**payload(), **change})


def test_unready_cannot_replace_running_execution():
    n = node()
    a = submit(n, payload())
    n.status = lambda *_: {"ready": False, "localization_grade": None}
    assert submit(n, payload())["task_id"] == a["task_id"]
    with pytest.raises(ValueError):
        submit(n, {**payload(), "request_id": "b" * 32})
    assert n.tasks.snapshot(a["task_id"])["state"] == "accepted"
