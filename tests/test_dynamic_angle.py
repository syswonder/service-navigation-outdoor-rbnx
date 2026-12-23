import math

import pytest

from outdoor_nav.core.dynamic_angle import steering_reference
from outdoor_nav.core.guidance import RouteGuidance


def route(end=8.):
    return RouteGuidance([], dict(x=0., y=0.), dict(x=end, y=0.),
                         segmented=True, spacing=2., horizon=8.)


def test_map_tangent_and_station_handoff():
    g = route()
    assert len(g.points) == 5
    p = dict(x=1., y=.12, yaw=0.)
    assert steering_reference(g, p, .4, .02) == pytest.approx(-math.atan2(.08, 1.) / 1.8)
    p.update(x=1.6, y=-.12)
    g.window(p)
    assert g.index == 2
    assert steering_reference(g, p, .4, .02) == pytest.approx(math.atan2(.08, 1.92) / 1.8)
    assert steering_reference(g, p, .1, .02) > steering_reference(g, p, .4, .02)


def test_noise_budget_and_shortest_heading():
    g = route()
    p = dict(x=1., y=.06, yaw=0.)
    assert steering_reference(g, p, .4, .04) == 0
    assert steering_reference(g, p, .4, None) < 0
    p.update(y=.12)
    assert steering_reference(g, p, .4, .5) < 0
    p.update(x=-1., y=0., yaw=-math.pi + .02)
    assert steering_reference(route(-8.), p, .4, .02) == pytest.approx(-.02 / 1.8)


def test_no_bias_on_detour_or_turn():
    g = route()
    p = dict(x=.5, y=.1, yaw=0.)
    assert steering_reference(g, p, -.1, .02) is None
    assert steering_reference(g, dict(p, yaw=1.), .4, .02) is None
    assert steering_reference(g, dict(p, y=.6), .4, .02) is None
    g.adjusted[1] = dict(x=2., y=.5)
    assert steering_reference(g, p, .4, .02) is None
    g.adjusted.clear()
    g.checkpoints.add(1)
    assert steering_reference(g, p, .4, .02) is None


def test_stamped_preference_requires_fresh_external_speed():
    pytest.importorskip("rclpy")
    import time
    from types import SimpleNamespace as S
    from builtin_interfaces.msg import Time
    from outdoor_nav.runtime import OutdoorExecutor

    messages = []
    node = S(route_guidance=route(), stopping=False, heading_survey=S(active=False),
             velocity_at=time.monotonic(), odom_twist=(.4, 0.), base_frame="base_link",
             geo={"rtk": {"horizontal_accuracy_m": .03}},
             pose=lambda: dict(x=1., y=.12, yaw=0., age_s=.01),
             get_clock=lambda: S(now=lambda: S(to_msg=lambda: Time(sec=42))),
             steering_pub=S(publish=messages.append))
    OutdoorExecutor.steering_tick(node)
    node.velocity_at -= 1.
    OutdoorExecutor.steering_tick(node)
    assert len(messages) == 1
    assert messages[0].header.stamp.sec == 42
    assert messages[0].twist.angular.z == pytest.approx(-math.atan2(.06, 1.) / 1.8)
