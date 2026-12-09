import math
from types import SimpleNamespace as S

import pytest

from outdoor_nav.core.gait import GaitSchedule, FLAT, STAIRS
from outdoor_nav.core.guidance import RouteGuidance
from outdoor_nav.core.straighten import straighten


def p(x,y): return dict(x=x,y=y)


def test_relocation_needs_separate_fresh_fixes_and_rearms_corner():
    path = [p(0,0),p(10,0),p(10,10)]
    intervals = [dict(start_m=0,end_m=10,gait_code=FLAT,gait='flat'),
                 dict(start_m=10,end_m=20,gait_code=STAIRS,gait='stairs')]
    g = RouteGuidance(path,path[0],path[-1],turn_degrees=55)
    schedule = GaitSchedule(path,intervals,max_speed=.4)
    def tick(x,y,t,actual=STAIRS,stamp=None):
        return schedule.tick(dict(x=x,y=y,stamp_s=t if stamp is None else stamp), t,
                             actual,0,True,stopped=True)
    assert tick(10,6,1)[1]['motion_allowed']
    g.sync_route(schedule.route)
    assert g.pending_turn() is None
    # A single bad fix never commands a gait; its repeat is not a confirmation.
    assert tick(3,0,2)[0] is None and not schedule.route.ready
    assert tick(3,0,4,stamp=2)[0] is None and not schedule.route.ready
    assert tick(10,6,5)[1]['motion_allowed'] and schedule.route.revision == 0
    assert tick(3,0,6)[0] is None
    assert tick(3,0,7.1)[0] == FLAT and schedule.route.revision == 1
    assert not tick(3,0,7.2)[1]['motion_allowed']
    g.sync_route(schedule.route)
    assert g.pending_turn() is not None and g.index < g.pending_turn()
    assert tick(3,0,7.3,FLAT)[1]['motion_allowed']


def test_flat_path_straightening_keeps_endpoints_and_checks_swept_body():
    def path():
        return [S(pose=S(position=S(x=x,y=y),orientation=S(x=0.,y=0.,z=0.,w=1.)))
                for x,y in [(1.,1.),(1.3,1.03),(1.6,.98),(1.9,1.)]]
    m = S(width=40,height=40,resolution=.1,origin=S(position=S(x=0.,y=0.),
          orientation=S(x=0.,y=0.,z=0.,w=1.)))
    grid = S(info=m,header=S(frame_id='map',stamp=S(sec=10,nanosec=0)),data=[0]*1600)
    poses=path(); straighten(poses,grid,.3,10.1,1.)
    assert [a.pose.position.y for a in poses] == [1.]*4
    assert poses[0].pose.position.x==1. and poses[-1].pose.position.x==1.9
    for cost in [-1,80,100]:
        grid.data[12*40+14]=cost  # off the centreline, under the footprint
        poses=path(); straighten(poses,grid,.3,10.1,1.)
        assert poses[1].pose.position.y==1.03
    grid.data[12*40+14]=0
    poses=path(); straighten(poses,grid,.3,15.,1.)
    assert poses[1].pose.position.y==1.03


def test_straightening_keeps_right_angle():
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid
    grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=40
    grid.info.resolution=.1;grid.info.origin.orientation.w=1.;grid.data=[0]*1600
    points=[(1.,1.),(1.5,1.),(1.5,1.5)];poses=[]
    for x,y in points:
        pt=PoseStamped();pt.pose.position.x=x;pt.pose.position.y=y;poses.append(pt)
    straighten(poses,grid,.3,0.,1.)
    assert [(pt.pose.position.x,pt.pose.position.y) for pt in poses] == points


def test_relocation_to_crossing_does_not_commit_ambiguous_branch():
    path = [p(0,0),p(8,0),p(8,8),p(4,8),p(4,-2)]
    from outdoor_nav.core.gait import RouteStation
    route=RouteStation(path,max_speed=.4)
    route.update(p(8,6),0.)
    for t in (.2,.8,1.5,2.):
        route.update(p(4,0),t)
        assert not route.ready and route.revision==0
    route.update(p(8,6),2.1)
    assert route.ready and route.index==1


def test_stair_exit_passes_even_with_no_sample_on_boundary():
    path=[p(4.93,.24),p(9.43,.20),p(9.36,9.64)]
    from outdoor_nav.core.gait import RouteStation
    route=RouteStation(path); boundary=route.offsets[1]
    route.update(p(8.5,.55))
    assert route.update(p(9.04,.62)) < boundary
    assert route.update(p(9.46,.71)) >= boundary


def test_relocation_releases_controller_before_accepting_new_position():
    import asyncio
    from unittest.mock import AsyncMock, Mock, patch
    from outdoor_nav.runtime import OutdoorExecutor
    from outdoor_nav.executor import Executor
    n=object.__new__(OutdoorExecutor)
    n.synchronize_localization=AsyncMock(return_value=False); n.stopping=False
    n.gait_tick=Mock(); n.gait_schedule=S(route=S(revision=2)); n.handled_route_revision=1
    n.active_controller='FollowPath'; n.command_pub=Mock(); n.active_follow_requests=['old']; n.active_follow_results={}
    n.release_controller=AsyncMock(return_value=True); n.confirm_stop=AsyncMock(return_value=True)
    n.tasks=S(snapshot=Mock(return_value={'intervals':[{}],'gait_status':{'motion_allowed':True}}))
    with patch.object(Executor,'wait_for_ready_pose',new=AsyncMock(return_value=p(1,0))):
        assert asyncio.run(n.wait_for_ready_pose('task'))==p(1,0)
    n.release_controller.assert_awaited_once_with(['old'],{}); n.confirm_stop.assert_awaited_once()
    assert n.handled_route_revision==2 and n.active_controller is None


def test_straight_run_uses_one_planner_query():
    import asyncio, ast
    from pathlib import Path as File
    from outdoor_nav.core.guidance import RouteGuidance, validate_point, free_via_point, observed_obstacle
    from outdoor_nav.core.scan_health import healthy_scan
    from outdoor_nav.core.guidance import distance
    source = File(__file__).parents[1]/'outdoor_nav/executor.py'
    cls = next(n for n in ast.parse(source.read_text()).body if isinstance(n, ast.ClassDef) and n.name=='Executor')
    methods = [n for n in cls.body if isinstance(n, ast.AsyncFunctionDef) and n.name in ('guided_path','plan_guided_window')]
    def pose(x=0., y=0.): return S(pose=S(position=S(x=x,y=y), orientation=S(z=0.,w=1.)))
    def goal(): return S(goal=pose(), start=pose())
    scope = dict(Path=lambda: S(header=S(), poses=[]), validate_point=validate_point, distance=distance,
                 free_via_point=free_via_point, observed_obstacle=observed_obstacle,
                 ComputePathToPose=S(Goal=goal), GoalStatus=S(STATUS_SUCCEEDED=4),
                 healthy_scan=healthy_scan, math=math)
    exec(compile(ast.Module(body=methods, type_ignores=[]), '<production>', 'exec'), scope)
    start, end = {'x':0.,'y':0.}, {'x':20.,'y':0.}
    guidance = RouteGuidance([], start, end)
    def run(group):
        goals=[]
        def send(req):
            p=req.goal.pose.position; goals.append(p.x)
            return S(accepted=True, get_result_async=lambda: S(
                status=4, result=S(path=S(poses=[req.start, pose(p.x,p.y)]))))
        async def result(value, task): return value
        node=S(hardware=False, global_map=None, scan=None, result=result, config=dict(
            group_straight_legs=group, straight_leg_span_m=8., controller_goal_tolerance_m=.5,
            planner_tolerance_m=.2), path_client=S(send_goal_async=send),
            get_clock=lambda: S(now=lambda: S(to_msg=lambda: None, nanoseconds=0)))
        node.plan_guided_window = lambda g,w,p,t,group=None: scope['plan_guided_window'](node,g,w,p,t,group)
        asyncio.run(scope['guided_path'](node, guidance, guidance.window(start), start, 'task'))
        return goals
    grouped = run(True)
    # Window starts 1 m ahead; one query reaches the configured span (plus a sample).
    assert len(grouped)==1 and 8. <= grouped[0] <= 9.
    station = run(False)
    assert len(station)>5 and station[0]==pytest.approx(1.)
