#!/usr/bin/env python3
"""Write worlds/three_courts.sdf: three tennis courts side by side, with nets, benches,
balls, the player and other people.

    python3 tools/make_courts.py                      # the BALLS list below
    python3 tools/make_courts.py --random 5           # 5 balls anywhere on our half
    python3 tools/make_courts.py --random 5 --seed 42 # the same 5 again

Rebuild (colcon build --packages-select tennisbot_sim) and restart Gazebo afterwards.

World frame: the centre court's net runs along y at x = 0; x runs along the court
(toward either baseline), y across it, z up. The centre court is at y = 0 and its
neighbours at y = +/- COURT_PITCH. Dimensions are ITF regulation sizes.
"""
import argparse
import math
import os
import random

# Court (ITF)
LENGTH = 23.77          # baseline to baseline
DOUBLES = 10.97         # doubles sideline to sideline
SINGLES = 8.23
SERVICE = 6.40          # net to service line
LINE = .05              # line width (baselines may be up to 0.10)
POST_OUT = .914         # net post outside the doubles sideline
NET_POST_H = 1.07
NET_CENTRE_H = .914
RUNBACK = 6.40          # behind each baseline
SIDE_GAP = 3.66         # between neighbouring courts' doubles sidelines
COURT_PITCH = DOUBLES + SIDE_GAP

# Colours (r g b)
OUTER = '0.20 0.45 0.33'        # green surround
INNER = '0.16 0.33 0.55'        # blue playing area
WHITE = '0.95 0.95 0.95'
BALL = '0.80 1.00 0.10'         # optic yellow

BALLS = [   # (x, y) on the centre court; edit to set up a test
    (2.0, -3.0),
    (4.5, 1.0),
    (0.2, -2.0),        # against the net
    # (8.0, -4.5),      # past the service line: left out for now (2026-12-25)
]

# The player who gave the start cue: just behind the centre court's near baseline
# (x = +11.885), on the robot's side of the net, facing the net. With the default
# spawn (0.4, -6.0, facing +x) this is odom (12.0, 5.0): `fetch --player 12.0 5.0`.
PLAYER = (12.4, -1.0)
SPAWN = (0.4, -6.0)     # the robot's start spot (launch default), beside the net post


def random_balls(n, seed=None):
    """n balls anywhere on the robot's half of the centre court (inside the lines), kept
    clear of the player (balls near them are theirs), the robot's start spot and each
    other. The same seed gives the same layout."""
    rng = random.Random(seed)
    half_w = DOUBLES / 2 - .1
    balls = []
    while len(balls) < n:
        p = (rng.uniform(.15, LENGTH / 2 - .1), rng.uniform(-half_w, half_w))
        if (math.dist(p, PLAYER) > 3.5 and math.dist(p, SPAWN) > 1.
                and all(math.dist(p, b) > .5 for b in balls)):
            balls.append(p)
    return balls


PI = math.pi
PEOPLE = [  # (name, x, y, facing yaw, 'stand' or 'sit'): everyone else, to test against
    ('opponent', -12.4, 1.5, 0., 'stand'),          # centre court, far side of the net
    ('coach', 6.0, -6.9, PI / 2, 'stand'),          # beside the centre court, robot's side
    ('court0_near', 12.4, -15.5, PI, 'stand'),      # right-hand court, same end as our player
    ('court0_far', -12.4, -13.8, 0., 'stand'),
    ('court2_near', 12.0, 13.5, PI, 'stand'),       # left-hand court
    ('court2_net', -5.0, 16.0, 0., 'stand'),
    ('walker', 12.6, 7.3, PI, 'stand'),             # in the gap behind the baselines
    ('bench0a_1', 1.1, -COURT_PITCH / 2, PI / 2, 'sit'),    # facing the centre court
    ('bench0a_2', 2.1, -COURT_PITCH / 2, PI / 2, 'sit'),
    ('bench0b_1', -1.6, -COURT_PITCH / 2, -PI / 2, 'sit'),  # facing the right-hand court
    ('bench1a_1', 1.6, COURT_PITCH / 2, -PI / 2, 'sit'),    # facing the centre court
]
SKIN = '0.80 0.60 0.45'
SHIRTS = ['0.85 0.15 0.15', '0.95 0.95 0.95', '0.15 0.25 0.70', '0.10 0.55 0.30',
          '0.90 0.60 0.10', '0.35 0.35 0.35', '0.55 0.20 0.60']
TROUSERS = '0.12 0.12 0.18'


def box(name, x, y, z, sx, sy, sz, rgb, collide=False, alpha=1.):
    geometry = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.4f}</size></box></geometry>'
    collision = f'<collision name="c">{geometry}</collision>' if collide else ''
    return f'''
    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.4f} 0 0 0</pose>
      <link name="l">{collision}
        <visual name="v">{geometry}
          <material><ambient>{rgb} {alpha}</ambient><diffuse>{rgb} {alpha}</diffuse></material>
          {'<transparency>%.2f</transparency>' % (1 - alpha) if alpha < 1 else ''}
        </visual></link></model>'''


def court(i, cy):
    half_l, half_d, half_s = LENGTH / 2, DOUBLES / 2, SINGLES / 2
    z_court, z_line = .002, .003        # thin raised layers; the floor itself is z = 0
    parts = [box(f'court{i}_surface', 0, cy, z_court / 2, LENGTH, DOUBLES, z_court, INNER)]
    lines = [   # (name, x, y, size x, size y)
        ('baseline_a', -half_l, 0, LINE, DOUBLES),
        ('baseline_b', half_l, 0, LINE, DOUBLES),
        ('doubles_l', 0, half_d, LENGTH, LINE),
        ('doubles_r', 0, -half_d, LENGTH, LINE),
        ('singles_l', 0, half_s, LENGTH, LINE),
        ('singles_r', 0, -half_s, LENGTH, LINE),
        ('service_a', -SERVICE, 0, LINE, SINGLES),
        ('service_b', SERVICE, 0, LINE, SINGLES),
        ('centre_service', 0, 0, 2 * SERVICE, LINE),
        ('centre_mark_a', -half_l + .05, 0, .10, LINE),
        ('centre_mark_b', half_l - .05, 0, .10, LINE),
    ]
    for name, x, y, sx, sy in lines:
        parts.append(box(f'court{i}_{name}', x, cy + y, z_line - .0005, sx, sy, .001, WHITE))

    # Net: posts, a solid (collidable) net that reaches the floor, and the white tape.
    post_y = half_d + POST_OUT
    for side, y in (('l', post_y), ('r', -post_y)):
        parts.append(f'''
    <model name="court{i}_post_{side}"><static>true</static>
      <pose>0 {cy + y:.3f} {NET_POST_H / 2:.3f} 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><cylinder><radius>0.04</radius>
          <length>{NET_POST_H}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.04</radius>
          <length>{NET_POST_H}</length></cylinder></geometry>
          <material><ambient>0.1 0.3 0.15 1</ambient><diffuse>0.1 0.3 0.15 1</diffuse></material>
        </visual></link></model>''')
    net_h = (NET_POST_H + NET_CENTRE_H) / 2     # the sag, averaged
    parts.append(box(f'court{i}_net', 0, cy, net_h / 2, .01, 2 * post_y, net_h,
                     '0.05 0.05 0.05', collide=True, alpha=.45))
    parts.append(box(f'court{i}_net_tape', 0, cy, net_h - .03, .015, 2 * post_y, .06, WHITE))
    return parts


def bench(name, x, y):
    return f'''
    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} 0 0 0 0</pose>
      <link name="l">
        <collision name="seat_c"><pose>0 0 0.43 0 0 0</pose>
          <geometry><box><size>1.8 0.4 0.05</size></box></geometry></collision>
        <visual name="seat_v"><pose>0 0 0.43 0 0 0</pose>
          <geometry><box><size>1.8 0.4 0.05</size></box></geometry>
          <material><ambient>0.45 0.3 0.15 1</ambient><diffuse>0.45 0.3 0.15 1</diffuse></material>
        </visual>
        <collision name="legs_c"><pose>0 0 0.2 0 0 0</pose>
          <geometry><box><size>1.6 0.3 0.4</size></box></geometry></collision>
        <visual name="legs_v"><pose>0 0 0.2 0 0 0</pose>
          <geometry><box><size>1.6 0.3 0.4</size></box></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual></link></model>'''


def ball(i, x, y):
    r, m = .0335, .057
    inertia = 2 / 3 * m * r * r         # thin hollow sphere
    return f'''
    <model name="ball{i}"><pose>{x:.3f} {y:.3f} {r:.4f} 0 0 0</pose>
      <link name="l">
        <inertial><mass>{m}</mass><inertia><ixx>{inertia:.3e}</ixx><iyy>{inertia:.3e}</iyy>
          <izz>{inertia:.3e}</izz></inertia></inertial>
        <collision name="c"><geometry><sphere><radius>{r}</radius></sphere></geometry>
          <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction>
            <bounce><restitution_coefficient>0.7</restitution_coefficient></bounce></surface>
        </collision>
        <visual name="v"><geometry><sphere><radius>{r}</radius></sphere></geometry>
          <material><ambient>{BALL} 1</ambient><diffuse>{BALL} 1</diffuse></material>
        </visual></link></model>'''


def person(name, x, y, yaw, posture, shirt):
    """A person from simple shapes, about 1.7 m tall, facing +x before `yaw` turns them.

    A seated person's origin is their hip, so place it on a bench's centre line.
    """
    def part(n, shape, px, py, pz, rgb):
        geometry = f'<geometry>{shape}</geometry>'
        return (f'<visual name="{n}"><pose>{px:.3f} {py:.3f} {pz:.3f} 0 0 0</pose>{geometry}'
                f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>'
                f'</visual>')

    def cube(sx, sy, sz):
        return f'<box><size>{sx} {sy} {sz}</size></box>'

    def cylinder(r, h):
        return f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>'

    if posture == 'stand':
        parts = [part(f'leg{s}', cylinder(.07, .85), 0, s * .1, .425, TROUSERS) for s in (-1, 1)]
        parts += [part('torso', cube(.24, .42, .62), 0, 0, 1.16, shirt)]
        parts += [part(f'arm{s}', cylinder(.045, .62), 0, s * .26, 1.14, SKIN) for s in (-1, 1)]
        parts += [part('head', '<sphere><radius>0.11</radius></sphere>', 0, 0, 1.6, SKIN)]
        body = (.30, .55, 1.70, 0., .85)       # collision box: size x, y, z, centre x, z
    else:
        parts = [part(f'thigh{s}', cube(.45, .14, .14), .2, s * .1, .52, TROUSERS)
                 for s in (-1, 1)]
        parts += [part(f'shin{s}', cube(.12, .12, .5), .42, s * .1, .25, TROUSERS)
                  for s in (-1, 1)]
        parts += [part('torso', cube(.24, .42, .6), -.02, 0, .8, shirt)]
        parts += [part(f'arm{s}', cube(.1, .09, .55), 0, s * .26, .8, SKIN) for s in (-1, 1)]
        parts += [part('head', '<sphere><radius>0.11</radius></sphere>', -.02, 0, 1.24, SKIN)]
        body = (.15, .35, .5, .42, .25)        # just the shins: the bench covers the rest
    sx, sy, sz, cx, cz = body
    return f'''
    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>
      <link name="l">
        <collision name="c"><pose>{cx} 0 {cz} 0 0 0</pose>
          <geometry>{cube(sx, sy, sz)}</geometry></collision>
        {''.join(parts)}
      </link></model>'''


def world(balls=BALLS):
    extent_x = LENGTH / 2 + RUNBACK
    extent_y = COURT_PITCH + DOUBLES / 2 + SIDE_GAP
    parts = [box('surround', 0, 0, .0005, 2 * extent_x, 2 * extent_y, .001, OUTER)]
    for i, cy in enumerate((-COURT_PITCH, 0., COURT_PITCH)):
        parts += court(i, cy)
    # Benches between the courts, beside the net posts: people sit here.
    for k, y in enumerate((-COURT_PITCH / 2, COURT_PITCH / 2)):
        parts.append(bench(f'bench{k}a', 1.6, y))
        parts.append(bench(f'bench{k}b', -1.6, y))
    parts += [ball(i, x, y) for i, (x, y) in enumerate(balls)]
    # Red: a yellow shirt is the ball detector's colour, and the robot chased it.
    # (A real player in yellow is a case the detector still has to handle.)
    parts.append(person('player', *PLAYER, PI, 'stand', '0.80 0.12 0.12'))
    parts += [person(f'person_{name}', x, y, yaw, posture, SHIRTS[i % len(SHIRTS)])
              for i, (name, x, y, yaw, posture) in enumerate(PEOPLE)]
    return f'''<?xml version="1.0"?>
<!-- Generated by tools/make_courts.py; edit that script, not this file. -->
<sdf version="1.9">
  <world name="three_courts">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.6 0.75 0.9 1</background>
      <shadows>true</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows>
      <pose>0 0 30 0 0 0</pose><diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.85</direction></light>
    <model name="ground"><static>true</static>
      <link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal>
        <size>200 200</size></plane></geometry>
        <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
      </collision></link></model>
{''.join(parts)}
  </world>
</sdf>
'''


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--random', type=int, metavar='N',
                    help='place N balls at random on our half instead of the BALLS list')
    ap.add_argument('--seed', type=int, help='repeat a random layout')
    args = ap.parse_args()
    balls = BALLS
    if args.random:
        seed = args.seed if args.seed is not None else random.randrange(10000)
        balls = random_balls(args.random, seed)
        print(f'seed {seed}:', ', '.join(f'({x:.2f}, {y:.2f})' for x, y in balls))
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, '..', 'worlds', 'three_courts.sdf')
    with open(path, 'w') as f:
        f.write(world(balls))
    print('wrote', os.path.normpath(path))
