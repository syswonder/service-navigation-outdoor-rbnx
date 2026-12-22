"""Corner ordering and rotation command checks without ROS or robot movement."""
import ast
import asyncio
import math
from pathlib import Path
from types import SimpleNamespace as S

import pytest

from outdoor_nav.core.guidance import RouteGuidance
from outdoor_nav.core.gait import GaitSchedule, FLAT, STAIRS


def p(x,y):return {'x':float(x),'y':float(y)}


def guidance(points):
    return RouteGuidance(points,points[0],points[-1],turn_degrees=55.,turn_support_m=.8)


def test_right_angle_blocks_lookahead_until_explicitly_aligned():
    route=[p(0,0),p(4,0),p(4,4)]
    g=guidance(route)
    turn=g.pending_turn()
    assert g.points[turn]==p(4,0) and g.turns[turn]==pytest.approx(math.pi/2)
    assert max(g.window(p(0,0)))==turn
    g.window(p(3.9,0))
    assert g.index==turn and max(g.window(p(4,.1)))==turn
    g.complete_turn(turn)
    assert g.pending_turn() is None and g.window(p(4,0))[0]>turn


def test_small_turn_and_gradual_quarter_circle_do_not_stop():
    assert not guidance([p(0,0),p(4,0),p(8,1)]).turns
    circle=[p(3*math.cos(i*math.pi/40),3*math.sin(i*math.pi/40)) for i in range(21)]
    assert not guidance(circle).turns
    reverse=list(reversed([p(0,0),p(4,0),p(4,4)]))
    g=guidance(reverse)
    assert abs(g.turns[g.pending_turn()])==pytest.approx(math.pi)


def test_display_bearing_tracks_ordered_waypoint_and_outgoing_turn_without_advancing():
    g=guidance([p(0,0),p(4,0),p(4,4)])
    assert g.next_waypoint(p(0,0))['yaw_rad']==pytest.approx(0.)
    g.window(p(3.9,0))
    turn=g.pending_turn()
    index=g.index
    waypoint=g.next_waypoint(p(4,0))
    assert waypoint['y']>0 and waypoint['yaw_rad']==pytest.approx(math.pi/2)
    assert g.index==index and turn not in g.completed_turns
    g.complete_turn(turn)
    assert g.next_waypoint(p(4,0))==waypoint
    assert g.next_waypoint(waypoint)['yaw_rad'] is None


def test_reference_deviation_does_not_jump_to_nearby_return_segment():
    g=guidance([p(0,0),p(4,0),p(4,.3),p(0,.3)])
    g.index=1
    assert g.reference_deviation(p(1,.25))==pytest.approx(.25)


def test_stairs_entry_waits_for_flat_corner_alignment_then_switches():
    reference=[p(0,0),p(4,0),p(4,4)]
    intervals=[{'start_m':0.,'end_m':4.,'gait':'flat'},
               {'start_m':4.,'end_m':8.,'gait':'stairs'}]
    schedule=GaitSchedule(reference,intervals)
    for position in [p(3.1,0),p(3.9,0),p(4,0)]:
        command,status=schedule.tick(position,0.,FLAT,0.,True,stopped=True,flat_turn_station=4.)
        assert command is None and status['target_gait']==FLAT and status['motion_allowed']
    command,status=schedule.tick(p(4,0),1.,FLAT,0.,True,stopped=True)
    assert command==STAIRS and not status['motion_allowed']
    assert schedule.tick(p(4,0),1.1,STAIRS,0.,True,stopped=True)[1]['motion_allowed']


def method(name,scope):
    path=Path(__file__).parents[1]/'outdoor_nav/executor.py'
    cls=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.ClassDef) and n.name=='Executor')
    node=next(n for n in cls.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and n.name==name)
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),scope)
    return scope[name]


class Twist:
    def __init__(self):self.linear=S(x=0.,y=0.,z=0.);self.angular=S(x=0.,y=0.,z=0.)


def test_alignment_can_exceed_old_timeout_and_stops_inside_ten_degrees():
    clock=[0.]; poses=iter([0.]*220+[math.radians(81)])
    commands=[]
    async def pose(task):return {'yaw':next(poses)}
    async def pause(seconds):
        assert node.align_override.linear.x==0.
        commands.append(node.align_override.angular.z)
        clock[0]+=seconds
    scope={'math':math,'Twist':Twist,'time':S(monotonic=lambda:clock[0])}
    node=S(config={},interrupted=lambda task:False,wait_for_ready_pose=pose,pause=pause,
           tasks=S(update=lambda *a,**k:None),controller_id=lambda:'FollowPath',command_pub=S(publish=lambda x:None))
    asyncio.run(method('align_to_heading',scope)(node,math.pi/2,'task'))
    assert clock[0]>10. and commands and all(w>0 for w in commands)
    assert node.stopping and node.align_override is None


def test_alignment_cancellation_clears_command():
    scope={'math':math,'Twist':Twist,'time':S(monotonic=lambda:0.)}
    output=[]
    node=S(config={},interrupted=lambda task:True,command_pub=S(publish=output.append))
    with pytest.raises(InterruptedError):asyncio.run(method('align_to_heading',scope)(node,1.,'task'))
    assert node.stopping and node.align_override is None and output[-1].angular.z==0.


@pytest.mark.parametrize('ready,canceled,fresh,allowed',[(True,False,True,True),(False,False,True,False),(True,True,True,False),(True,False,False,False)])
def test_rotation_obeys_normal_motion_gate(ready,canceled,fresh,allowed):
    command=Twist();command.angular.z=.3
    task={'cancel_requested':canceled,'state':'navigating'}
    sent=[]
    node=S(align_override=command,align_received=10. if fresh else 0.,owner='task',stopping=False,
           tasks=S(snapshot=lambda *a,**k:task),status=lambda *a:{'ready':ready},motion_allowed=lambda task:True,
           hardware=True,config={'command_timeout_s':.5},raw_command=Twist(),command_pub=S(publish=sent.append))
    scope={'time':S(monotonic=lambda:10.1),'Twist':Twist}
    method('safety_tick',scope)(node)
    assert (sent[-1].angular.z!=0.)==allowed


def test_nav2_small_angular_commands_are_dropped_not_lifted():
    command=Twist();command.linear.x=.2;command.angular.z=.1
    sent=[]
    node=S(align_override=None,stopping=False,owner='task',
           tasks=S(snapshot=lambda *a,**k:{'cancel_requested':False,'state':'navigating'}),
           status=lambda *a:{'ready':True},motion_allowed=lambda t:True,hardware=True,
           config={'command_timeout_s':.5,'nav2_angular_deadband_rps':.15},
           raw_command=command,raw_received=10.,command_pub=S(publish=sent.append))
    scope={'time':S(monotonic=lambda:10.1),'Twist':Twist}
    method('safety_tick',scope)(node)
    assert sent[-1].angular.z==0. and sent[-1].linear.x==.2


def test_in_place_rotation_is_not_filtered_by_translation_deadband():
    command=Twist();command.linear.x=0.;command.angular.z=.12
    sent=[]
    node=S(align_override=None,stopping=False,owner="task",
           tasks=S(snapshot=lambda *a,**k:{"cancel_requested":False,"state":"navigating"}),
           status=lambda *a:{"ready":True},motion_allowed=lambda t:True,hardware=True,
           config={"command_timeout_s":.5,"nav2_angular_deadband_rps":.15},
           raw_command=command,raw_received=10.,command_pub=S(publish=sent.append))
    scope={"time":S(monotonic=lambda:10.1),"Twist":Twist}
    method("safety_tick",scope)(node)
    assert sent[-1].angular.z==.12 and sent[-1].linear.x==0.


def test_corner_alignment_override_is_not_nav2_deadband_filtered():
    command=Twist();command.angular.z=.05
    sent=[]
    node=S(align_override=command,align_received=10.,stopping=False,owner='task',
           tasks=S(snapshot=lambda *a,**k:{'cancel_requested':False,'state':'navigating'}),
           status=lambda *a:{'ready':True},motion_allowed=lambda t:True,hardware=True,
           config={'command_timeout_s':.5,'nav2_angular_deadband_rps':.15},
           raw_command=Twist(),raw_received=0.,command_pub=S(publish=sent.append))
    scope={'time':S(monotonic=lambda:10.1),'Twist':Twist}
    method('safety_tick',scope)(node)
    assert sent[-1].angular.z==.05
