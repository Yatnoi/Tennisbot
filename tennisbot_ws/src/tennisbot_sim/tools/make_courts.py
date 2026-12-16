#!/usr/bin/env python3
"""Write worlds/three_courts.sdf: three tennis courts side by side, with nets and benches.

    python3 tools/make_courts.py

World frame: the centre court's net runs along y at x = 0; x runs along the court
(toward either baseline), y across it, z up. The centre court is at y = 0 and its
neighbours at y = +/- COURT_PITCH. Dimensions are ITF regulation sizes.
"""
import os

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
    (8.0, -4.5),
]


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


def world():
    extent_x = LENGTH / 2 + RUNBACK
    extent_y = COURT_PITCH + DOUBLES / 2 + SIDE_GAP
    parts = [box('surround', 0, 0, .0005, 2 * extent_x, 2 * extent_y, .001, OUTER)]
    for i, cy in enumerate((-COURT_PITCH, 0., COURT_PITCH)):
        parts += court(i, cy)
    # Benches between the courts, beside the net posts: people sit here.
    for k, y in enumerate((-COURT_PITCH / 2, COURT_PITCH / 2)):
        parts.append(bench(f'bench{k}a', 1.6, y))
        parts.append(bench(f'bench{k}b', -1.6, y))
    parts += [ball(i, x, y) for i, (x, y) in enumerate(BALLS)]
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
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, '..', 'worlds', 'three_courts.sdf')
    with open(path, 'w') as f:
        f.write(world())
    print('wrote', os.path.normpath(path))
