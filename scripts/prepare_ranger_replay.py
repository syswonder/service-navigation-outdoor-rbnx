"""Adapt the archived sim_b759c79 harness in /experiment to an isolated /work."""
from pathlib import Path

src = Path('/experiment')
def adapt(name, changes):
    text = (src/name).read_text()
    for before, after in changes:
        if before not in text:
            raise ValueError(before)
        text = text.replace(before, after)
    Path(name).write_text(text)


adapt('probe.cpp', [
    ('"robot_radius",.6', '"robot_radius",.8'),
    ('"virtual_local",80', '"virtual_local",180'),
    ('rad+.75', 'rad+1.1'), ('d<=.7', 'd<=1.05'),
    ('d<=.6', 'd<=.8'), ('-5*(d-.6)', '-3*(d-.8)')])
adapt('prepare.py', [
    ('/sim/robot','/work/robot'),
    (",('field',Path('/field/outdoor_nav2.yaml'))",""),
    ("print('FollowPath identical')",'''for speed in (30,35,40):
    latest['max_vel_x'] = latest['max_speed_xy'] = speed/100
    Path(f"v{speed}.yaml").write_text(yaml.safe_dump({'controller_server':{'ros__parameters':d}}))''')])
adapt('run.py', [
    ('bin/probe','native/probe'),
    ("case in ['obstacle','appearing']", "case in ['obstacle','appearing','covered']"),
    ("active=case=='obstacle'", "active=case in ('obstacle','covered')"),
    ("        if it%5==0:", """        if case=='covered':
            obs=(4.,0.,.45)
            dx,dy=obs[0]-pos['x'],obs[1]-pos['y']
            n.scan=S(header=S(frame_id='base_link',stamp=simclock.now().to_msg()),
                     angle_min=atan2(dy,dx)-yaw,angle_increment=.01,range_min=.5,range_max=9.,
                     ranges=[hypot(dx,dy)-obs[2]])
        if it%5==0:"""),
    ("'min_angular_speed_rps':minimum","'min_angular_speed_rps':.01,'nav2_angular_deadband_rps':minimum,'max_speed_mps':int(mode[1:])/100"),
    ('dict(segmented=True)',"dict(segmented=True,horizon=float(os.getenv('HORIZON','8')),spacing=float(os.getenv('SPACING','2')))"),
    ('d<=.7','d<=1.05'),('d<=.6','d<=.8'),('-5*(d-.6)','-3*(d-.8)'),
    ('-14,','-17,'),('+15):','+18):'),
    ('            Watchdog.tick(n)', '''            n.clear_ahead = not active or obs[0]<x or hypot(obs[0]-x,obs[1]-y)>6.+obs[2]
            Watchdog.tick(n)''')])
