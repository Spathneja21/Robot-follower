#!/usr/bin/env python3
"""Generate worlds/*.world from the layouts below. Re-run after editing a layout,
then re-run export_ground_truth.py.

Conventions:
- The robot spawns at the world origin facing +x, so SLAM's map frame == world frame.
- The person starts at PERSON_START, in front of the robot.
- Every wall/obstacle is its own unrotated model: the SFM plugin avoids per-model
  axis-aligned bounding boxes.
"""
from pathlib import Path

WALL_T, WALL_H, CLUTTER_H = 0.15, 2.5, 0.9
PERSON_START = (1.5, 0.0)

# walls:     axis-aligned centrelines (x0, y0, x1, y1)
# boxes:     clutter footprints       (x0, y0, x1, y1)
# cylinders:                          (x, y, radius)
# waypoints: the person's goals, visited in order
LAYOUTS = {
    # 2.4 m wide ring. Irregular wall features keep scan matching from sliding along it.
    'corridor': dict(
        walls=[(-1.5, -1.2, 14.5, -1.2), (14.5, -1.2, 14.5, 9.2),
               (14.5, 9.2, -1.5, 9.2), (-1.5, 9.2, -1.5, -1.2)],
        blocks=[(0.9, 1.2, 12.1, 6.8)],
        boxes=[(3.0, -1.1, 3.6, -0.85), (7.5, -1.1, 7.9, -0.85), (10.2, 0.9, 10.9, 1.2),
               (14.15, 2.6, 14.4, 3.4), (12.1, 5.0, 12.35, 5.4), (9.0, 8.85, 9.9, 9.1),
               (5.2, 6.8, 5.6, 7.1), (2.2, 8.85, 2.6, 9.1), (-1.4, 4.2, -1.15, 5.1)],
        waypoints=[(13.3, 0), (13.3, 8), (-0.3, 8), (-0.3, 0)], cyclic=True),

    # Dead end, so not cyclic: turning back would walk the person into the robot.
    'l_junction': dict(
        walls=[(-1.5, -1.2, 10.0, -1.2), (10.0, -1.2, 10.0, 10.0), (10.0, 10.0, 7.6, 10.0),
               (7.6, 10.0, 7.6, 1.2), (7.6, 1.2, -1.5, 1.2), (-1.5, 1.2, -1.5, -1.2)],
        boxes=[(2.4, 0.85, 3.0, 1.1), (5.0, -1.1, 5.4, -0.85), (9.65, 3.5, 9.9, 4.2),
               (7.7, 6.4, 7.95, 6.8)],
        waypoints=[(8.8, 0), (8.8, 8.4)], cyclic=False),

    # Hallway plus three rooms joined by 1.4 m doors into one loop.
    'office': dict(
        walls=[(-1.5, -1.5, 12.5, -1.5), (12.5, -1.5, 12.5, 8.5),
               (12.5, 8.5, -1.5, 8.5), (-1.5, 8.5, -1.5, -1.5),
               (-1.5, 1.5, -0.7, 1.5), (0.7, 1.5, 9.55, 1.5), (10.95, 1.5, 12.5, 1.5),
               (3.0, 1.5, 3.0, 3.3), (3.0, 4.7, 3.0, 8.5),
               (8.0, 1.5, 8.0, 5.3), (8.0, 6.7, 8.0, 8.5)],
        boxes=[(4.0, 1.1, 5.0, 1.4), (11.4, 3.0, 12.3, 4.6), (8.3, 2.2, 9.1, 3.6),
               (3.6, 1.8, 5.0, 2.6), (6.3, 1.9, 7.4, 3.2), (4.0, 7.4, 6.0, 8.2),
               (-1.2, 6.0, 0.2, 7.2), (1.2, 5.8, 2.6, 6.6), (1.3, 1.8, 2.6, 2.6)],
        waypoints=[(10.25, 0), (10.25, 6), (5.5, 6), (5.5, 4), (0, 4), (0, 0)], cyclic=True),

    'cluttered': dict(
        walls=[(-1.5, -2.0, 8.5, -2.0), (8.5, -2.0, 8.5, 8.0),
               (8.5, 8.0, -1.5, 8.0), (-1.5, 8.0, -1.5, -2.0)],
        boxes=[(4.2, 2.6, 5.0, 3.4), (1.6, 2.0, 2.4, 2.8), (7.6, -1.7, 8.3, -0.5),
               (5.0, 7.1, 6.2, 7.8), (-1.3, 7.0, -0.3, 7.8)],
        cylinders=[(3.2, 3.2, 0.3), (2.0, 4.2, 0.25), (4.7, 4.3, 0.25),
                   (3.5, -1.3, 0.3), (7.9, 3.2, 0.25)],
        waypoints=[(3.5, 0), (6.4, 1.5), (6.4, 5), (3.5, 5.8), (0, 5), (0, 0)], cyclic=True),
}


def static_model(name, x, y, height, geometry, colour):
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {height / 2:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geometry}</geometry></collision>
        <visual name="visual">
          <geometry>{geometry}</geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
        </visual>
      </link>
    </model>'''


def box(name, rect, height, colour, grow=0.0):
    x0, x1 = sorted(rect[0::2])
    y0, y1 = sorted(rect[1::2])
    size = f'{x1 - x0 + grow:.4f} {y1 - y0 + grow:.4f} {height}'
    return static_model(name, (x0 + x1) / 2, (y0 + y1) / 2, height,
                        f'<box><size>{size}</size></box>', colour)


def person(waypoints, cyclic):
    x, y = PERSON_START
    goals = '\n'.join(f'          <waypoint>{gx} {gy} 0</waypoint>' for gx, gy in waypoints)
    return f'''
    <!-- Physics stand-in for the actor, moved by its plugin. Collision only: the LiDAR
         hits this cylinder, while the camera sees the animated actor. -->
    <model name="person_proxy">
      <static>true</static>
      <pose>{x} {y} 0.9 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><cylinder><radius>0.2</radius><length>1.8</length></cylinder></geometry>
        </collision>
      </link>
      <!-- Pose only: the proxy is teleported, so its reported twist is always zero -->
      <plugin name="person_ground_truth" filename="libgazebo_ros_p3d.so">
        <ros><remapping>odom:=/ground_truth/person</remapping></ros>
        <body_name>link</body_name>
        <frame_name>world</frame_name>
        <update_rate>50</update_rate>
      </plugin>
    </model>

    <actor name="person">
      <pose>{x} {y} 1.2138 1.5707 0 1.5707</pose>
      <skin><filename>walk.dae</filename><scale>1.0</scale></skin>
      <animation name="walking">
        <filename>walk.dae</filename><scale>1.0</scale>
        <interpolate_x>true</interpolate_x>
      </animation>
      <plugin name="person_sfm" filename="libPedestrianSFMPlugin.so">
        <collision_proxy>person_proxy</collision_proxy>
        <start_delay>15.0</start_delay>
        <velocity>0.8</velocity>
        <animation_factor>5.1</animation_factor>
        <!-- The robot is ignored on purpose: the person's path must not depend on how
             the robot drives, or A/B runs aren't comparable. -->
        <ignore_obstacles>
          <model>ground_plane</model>
          <model>followmap_robot</model>
        </ignore_obstacles>
        <trajectory>
          <cyclic>{str(cyclic).lower()}</cyclic>
{goals}
        </trajectory>
      </plugin>
    </actor>'''


def world(name, layout):
    wall_c, clutter_c = '0.75 0.75 0.72 1', '0.55 0.38 0.22 1'
    models = [box(f'wall_{i}', w, WALL_H, wall_c, grow=WALL_T)
              for i, w in enumerate(layout['walls'])]
    models += [box(f'block_{i}', b, WALL_H, wall_c)
               for i, b in enumerate(layout.get('blocks', []))]
    models += [box(f'box_{i}', b, CLUTTER_H, clutter_c)
               for i, b in enumerate(layout.get('boxes', []))]
    models += [static_model(f'pillar_{i}', x, y, WALL_H,
                            f'<cylinder><radius>{r}</radius><length>{WALL_H}</length></cylinder>',
                            clutter_c)
               for i, (x, y, r) in enumerate(layout.get('cylinders', []))]
    return f'''<?xml version="1.0"?>
<!-- Generated by scripts/make_worlds.py: edit the layout there, not this file -->
<sdf version="1.6">
  <world name="{name}">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene><ambient>0.6 0.6 0.6 1</ambient><shadows>false</shadows></scene>{''.join(models)}
{person(layout['waypoints'], layout['cyclic'])}
  </world>
</sdf>
'''


if __name__ == '__main__':
    out = Path(__file__).resolve().parent.parent / 'worlds'
    for world_name, world_layout in LAYOUTS.items():
        (out / f'{world_name}.world').write_text(world(world_name, world_layout))
        print('wrote', out / f'{world_name}.world')
