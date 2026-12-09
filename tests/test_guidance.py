from outdoor_nav.core.guidance import RouteGuidance
from outdoor_nav.core.tasks import ProgressBudget
from outdoor_nav.core.scan_health import healthy_scan
from types import SimpleNamespace as S
import math


def test_occupied_via_moves_only_to_known_free_space_within_one_meter():
    from outdoor_nav.core.guidance import free_via_point
    grid = S(info=S(width=40, height=40, resolution=.1,
                    origin=S(position=S(x=0., y=0.))), data=[100]*1600)
    point = {"x": 2.05, "y": 2.05}
    grid.data[20*40+27] = 0
    adjusted = free_via_point(point, grid)
    assert math.isclose(adjusted["x"], 2.75)
    assert math.isclose(adjusted["y"], 2.05)
    grid.data[20*40+27] = -1
    grid.data[20*40+35] = 0
    assert free_via_point(point, grid) == point


def test_ordered_u_route_and_bounded_horizon():
    a = {"x": 0.0, "y": 0.0}
    b = {"x": 0.0, "y": 0.1}
    g = RouteGuidance([a, {"x": 10.0, "y": 0.0}, {"x": 10.0, "y": 0.1}, b], a, b)
    assert (
        sum(
            math.dist(tuple(x.values()), tuple(y.values()))
            for x, y in zip(g.points, g.points[1:])
        )
        > 20
    )
    window = g.window(a)
    assert window[-1] < len(g.points) - 1
    assert math.dist(tuple(a.values()), tuple(g.points[window[-1]].values())) <= 6.0


def test_long_approach_keeps_short_horizon_and_entry_turn_without_expanding_route():
    import tracemalloc

    start, entry, goal = {"x": -10000000.0, "y": 0.0}, {"x": 0.0, "y": 0.0}, {"x": 0.0, "y": 20.0}
    tracemalloc.start()
    try:
        guidance = RouteGuidance([start, entry, goal], start, goal)
        assert guidance.remaining_length(start) == 10000020.0
        window = guidance.window(start)
        assert all(distance_from_start <= 6.0 for distance_from_start in (
            math.dist(tuple(start.values()), tuple(guidance.points[i].values())) for i in window))
        peak = tracemalloc.get_traced_memory()[1]
    finally:
        tracemalloc.stop()
    assert peak < 1024 * 1024
    entry_index = guidance.points.indices[1]
    guidance.index = entry_index - 1
    position = {"x": -2.0, "y": 0.0}
    assert guidance.remaining_length(position) == 22.0
    assert guidance.window(position)[0] == entry_index - 1
    assert guidance.points[entry_index] == entry
    assert entry_index in guidance.bends
    guidance.index = len(guidance.points) - 1
    assert guidance.final_leg and guidance.remaining_length(goal) == 0.0


def test_scan_inf_semantics_and_staleness():
    s = S(
        header=S(stamp=S(sec=1, nanosec=0), frame_id="base_link"),
        ranges=[math.inf],
        range_min=0.5,
        range_max=8.0,
        angle_increment=0.01,
    )
    assert healthy_scan(s, 1.1, 1.0)
    assert not healthy_scan(s, 2.1, 1.0)
    for ranges in ([], [math.nan], [-math.inf], [0.0]):
        s.ranges = ranges
        assert not healthy_scan(s, 1.1, 1.0)


def test_same_failure_and_progress_budgets():
    b = ProgressBudget(planner_patience_s=60.0, controller_patience_s=60.0)
    assert b.planned(False, 10.0) and b.planned(False, 69.0)
    assert not b.planned(False, 70.0)
    b.moved(0.0, 0.0, 100.0)
    for _ in range(20):
        assert b.controller_ended(120.0)
    assert not b.controller_ended(161.0)


def test_skip_evidence_requires_recent_known_occupied_nearby_cell():
    from outdoor_nav.core.guidance import observed_obstacle
    grid = S(header=S(frame_id='map', stamp=S(sec=10, nanosec=0)),
             info=S(width=10, height=10, resolution=1.,
                    origin=S(position=S(x=0., y=0.),
                             orientation=S(x=0., y=0., z=0., w=1.))), data=[0]*100)
    point, robot = {'x':2., 'y':2.}, {'x':0., 'y':0.}
    for value, expected in [(-1, False), (0, False), (70, False), (99, True), (100, True)]:
        grid.data[22] = value
        assert observed_obstacle(point, grid, robot, 10.1) is expected
    assert not observed_obstacle(point, grid, robot, 13.1)
    assert not observed_obstacle(point, grid, {'x':9., 'y':9.}, 10.1)


def planner_harness():
    # Execute the production async methods without importing ROS on this host.
    import ast
    from pathlib import Path
    from outdoor_nav.core.guidance import validate_point, free_via_point, observed_obstacle, distance
    tree = ast.parse((Path(__file__).parents[1]/'outdoor_nav/executor.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Executor')
    methods = [n for n in cls.body if isinstance(n, ast.AsyncFunctionDef)
               and n.name in ('guided_path', 'plan_guided_window')]
    def pose(x=0., y=0.):
        return S(pose=S(position=S(x=x, y=y), orientation=S(z=0., w=1.)))
    def goal():
        return S(goal=pose(), start=pose())
    scope = dict(Path=lambda:S(header=S(), poses=[]), validate_point=validate_point,
                 free_via_point=free_via_point, observed_obstacle=observed_obstacle, distance=distance,
                 ComputePathToPose=S(Goal=goal), GoalStatus=S(STATUS_SUCCEEDED=4),
                 healthy_scan=healthy_scan, math=math)
    exec(compile(ast.Module(body=methods, type_ignores=[]), '<production>', 'exec'), scope)
    return scope, pose


def test_failed_occupied_bend_skips_only_after_next_path_succeeds():
    import asyncio
    from functools import partial

    scope, pose = planner_harness()
    a, b, c = {'x':0., 'y':0.}, {'x':2., 'y':0.}, {'x':2., 'y':2.}
    def run(final=False, blocked_next=False, stale=False, no_hit=False):
        g = RouteGuidance([a,b] if final else [a,b,c], a, b if final else c)
        grid = S(header=S(frame_id='map', stamp=S(sec=1 if stale else 10, nanosec=0)),
                 info=S(width=10, height=10, resolution=1.,
                        origin=S(position=S(x=0.,y=0.), orientation=S(x=0.,y=0.,z=0.,w=1.))),
                 data=[100]*100)  # No nearby free cell: shifted target also fails.
        called=[]
        def send(req):
            p=req.goal.pose.position;called.append((p.x,p.y))
            failed = len(called)==1 or blocked_next
            result=S(status=6 if failed else 4,
                     result=S(path=S(poses=[] if failed else [pose(0,0),pose(p.x,p.y)])))
            return S(accepted=True,get_result_async=lambda:result,cancel_goal_async=lambda:None)
        async def result(value, task):return value
        n=S(hardware=True,global_map=grid,scan=S(header=S(frame_id='base_link',stamp=S(sec=10,nanosec=0)),
            ranges=[math.inf if no_hit else 2.],range_min=.1,range_max=8.,angle_min=0.,angle_increment=.1),
            config={'sensor_timeout_s':1.,'group_straight_legs':False}, path_client=S(send_goal_async=send),result=result,
            get_clock=lambda:S(now=lambda:S(nanoseconds=10_100_000_000,to_msg=lambda:None)))
        n.plan_guided_window = partial(scope['plan_guided_window'], n)
        bend_index=g.points.indices[1]
        path=asyncio.run(scope['guided_path'](n,g,(bend_index,),{**a,'yaw':0.},'task'))
        return path,g,called
    path,g,called=run()
    assert path is not None and called==[(2.,0.),(2.,.5)] and g.skipped=={4}
    for kwargs in ({'final':True},{'blocked_next':True},{'stale':True},{'no_hit':True}):
        path,g,called=run(**kwargs)
        assert path is None and not g.skipped


def test_guided_path_plans_through_each_half_metre_station():
    import asyncio
    from functools import partial

    scope, pose = planner_harness()
    start, end = {'x': 0., 'y': 0.}, {'x': 6., 'y': 0.}
    guidance = RouteGuidance([], start, end)
    calls = []

    def run(failed_calls):
        calls.clear()

        def send(request):
            point = request.goal.pose.position
            calls.append(point.x)
            success = len(calls) not in failed_calls
            result = S(status=4 if success else 6, result=S(path=S(
                poses=[request.start, pose(point.x, point.y)] if success else []
            )))
            return S(accepted=True, get_result_async=lambda: result)

        async def result(value, task):
            return value

        node = S(
            hardware=False, global_map=None, scan=None, result=result, config={'group_straight_legs':False},
            path_client=S(send_goal_async=send),
            get_clock=lambda: S(now=lambda: S(to_msg=lambda: None, nanoseconds=0)),
        )
        node.plan_guided_window = partial(scope['plan_guided_window'], node)
        return asyncio.run(scope['guided_path'](node, guidance, (1, 2, 3), start, 'task'))

    assert run(set()).poses[-1].pose.position.x == 1.5
    assert calls == [.5, 1., 1.5]
    assert guidance.points[-1] == end
    assert not guidance.skipped


def test_progress_advances_at_the_adjusted_station():
    start, goal = {'x': 0., 'y': 0.}, {'x': 6., 'y': 0.}
    guidance = RouteGuidance([], start, goal)
    position = {'x': .25, 'y': 0.8}
    assert guidance.window(position)[0] == 1

    guidance.adjusted[1] = {'x': .5, 'y': 0.8}
    assert guidance.window(position)[0] == 2
    assert guidance.points[1] == {'x': .5, 'y': 0.}
    assert guidance.points[-1] == goal


def test_boundary_leg_extends_past_the_checkpoint():
    # Field replay: the campus route enters the stairs on a 0.34 m stub that
    # ends exactly on the gait boundary; pure pursuit orbited it instead of
    # crossing. The controller path must keep going through the boundary.
    from outdoor_nav.core.guidance import through_checkpoints
    points = [{"x": 9.17, "y": 10.33}, {"x": 8.99, "y": 10.22},
              {"x": 7.99, "y": 10.22}, {"x": 6.99, "y": 10.22},
              {"x": 3.65, "y": 10.27}]
    position = {"x": 9.31, "y": 10.35}
    indices = through_checkpoints(points, {1}, (1,), position)
    assert indices[:2] == [1, 2]
    assert len(indices) >= 3
    last = points[indices[-1]]
    assert math.hypot(last["x"] - position["x"], last["y"] - position["y"]) >= 3.0


def test_ordinary_window_is_not_extended():
    from outdoor_nav.core.guidance import through_checkpoints
    points = [{"x": 0., "y": 0.}, {"x": 1., "y": 0.}, {"x": 2., "y": 0.}]
    assert through_checkpoints(points, {2}, (0, 1), {"x": 0., "y": 0.}) == [0, 1]
    # A checkpoint at the end of the route has nothing to extend into.
    assert through_checkpoints(points, {2}, (2,), {"x": 2., "y": 0.}) == [2]


def test_station_passes_a_gait_boundary_after_a_wide_stair_exit():
    # Field case: the stairs gait cannot rotate, so the robot left the last
    # step 0.76 m off the line and could never get back; a 0.5 m band pinned
    # the station below the boundary and the schedule stayed in stairs forever.
    from outdoor_nav.core.gait import RouteStation
    reference = [{"x": 4.93, "y": 0.24}, {"x": 9.43, "y": 0.20}, {"x": 9.36, "y": 9.64}]
    station = RouteStation(reference, checkpoints=[{"x": 9.43, "y": 0.20}])
    boundary = station.offsets[1]
    assert station.update({"x": 9.0, "y": 0.25}) < boundary
    assert station.update({"x": 11.17, "y": 0.94}) > boundary


def test_station_uses_next_leg_without_hitting_the_boundary():
    from outdoor_nav.core.gait import RouteStation
    reference = [{"x": 4.93, "y": 0.24}, {"x": 9.43, "y": 0.20}, {"x": 9.36, "y": 9.64}]
    station = RouteStation(reference, checkpoints=[{"x": 9.43, "y": 0.20}])
    assert station.update({"x": 11.17, "y": 2.4}) > station.offsets[1]
