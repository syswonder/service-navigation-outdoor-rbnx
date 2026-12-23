from outdoor_nav.core.ranger_turn import TurnWatch, cruise_turn
from outdoor_nav.core.guidance import RouteGuidance


def test_progress():
    for case in ("stuck", "moving", "turning", "blocked", "idle", "stale"):
        watch = TurnWatch()
        hits = []
        for i in range(81):
            pose = dict(x=i*.01 if case=="moving" else 0, y=0,
                        yaw=i*.02 if case=="turning" else .06*(-1)**i)
            out = dict(v=0., w=0 if case=="idle" else .07*(-1)**i)
            if watch.update(i/10, pose, out, case!="blocked" and not (case=="stale" and i==30)):
                hits.append(i)
        assert hits == ([50] if case=="stuck" else []), case


def test_window_and_cruise():
    p = dict(x=0., y=0.)
    g = RouteGuidance([], p, dict(x=24., y=0.), segmented=True, horizon=8., spacing=2.)
    assert [g.points[i]["x"] for i in g.window(p, sparse=True)] == [2.,4.,6.,8.]
    for sign in (-1, 1):
        w = sign*.05
        assert cruise_turn(.4,w,.4,.06,True) == 0
        assert cruise_turn(.4,w,.4,.06,False) == w
        assert cruise_turn(0,w,.4,.06,True) == w
        assert cruise_turn(.4,sign*.06,.4,.06,True) == sign*.06
