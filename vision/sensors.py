"""Sensor definitions for the low AMR (SI units, radians).

Single source for sensor positions: scripts/prepare.py uses it to add the sensors to the Gazebo
model, and vision/sensors.launch.py uses it to publish the matching TF frames.

Poses are relative to base_link: robot centre on the floor, +X forward, +Y left, +Z up.
The body is 2.12 m long and 0.14 m high and must fit under a car, so every sensor sits on the
front or rear face, below the top of the body.
"""
from dataclasses import dataclass
from math import pi
import xml.etree.ElementTree as ET


@dataclass(frozen=True)
class Mount:
    name: str      # Gazebo sensor name and prefix of its TF frame
    x: float
    y: float
    z: float
    pitch: float   # negative looks up
    yaw: float

    @property
    def frame(self):
        return self.name + '_link'


# At z = 0.075 m the scan plane passes below the car body, so cars appear as four tires.
LIDARS = (
    Mount('front_lidar', 1.08, 0, .075, 0, 0),
    Mount('rear_lidar', -1.08, 0, .075, 0, pi),
)
# Tilted 0.15 rad up: from this height a level camera would mostly see floor.
CAMERA = Mount('camera', 1.075, 0, .118, -.15, 0)
CAMERA_OPTICAL_FRAME = 'camera_optical_frame'   # +Z forward, +X right, +Y down (ROS image convention)

# Adding any plugin to a world turns off Gazebo's default systems, so they are listed here too.
WORLD_SYSTEMS = (
    ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
    ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
    ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
    ('gz-sim-sensors-system', 'gz::sim::systems::Sensors'),
    ('gz-sim-forcetorque-system', 'gz::sim::systems::ForceTorque'),
)

LIDAR_SDF = """
<sensor name="{name}" type="gpu_lidar">
  <pose>{pose}</pose>
  <topic>/amr/{name}/scan</topic>
  <gz_frame_id>{frame}</gz_frame_id>
  <update_rate>10</update_rate>
  <always_on>true</always_on>
  <lidar>
    <scan>
      <horizontal><samples>361</samples><min_angle>-1.570796</min_angle><max_angle>1.570796</max_angle></horizontal>
      <vertical><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
    </scan>
    <range><min>0.05</min><max>20</max></range>
    <noise><type>gaussian</type><mean>0</mean><stddev>0.005</stddev></noise>
  </lidar>
</sensor>
"""

# One RGB-D sensor, so colour and depth share the same pixels. It publishes
# <topic>/image, <topic>/depth_image and <topic>/camera_info.
CAMERA_SDF = """
<sensor name="{name}" type="rgbd_camera">
  <pose>{pose}</pose>
  <topic>/amr/{name}</topic>
  <gz_frame_id>{frame}</gz_frame_id>
  <update_rate>10</update_rate>
  <always_on>true</always_on>
  <camera>
    <horizontal_fov>1.5</horizontal_fov>
    <image><width>640</width><height>360</height><format>R8G8B8</format></image>
    <clip><near>0.05</near><far>60</far></clip>
    <depth_camera><clip><near>0.1</near><far>10</far></clip></depth_camera>
    <noise><type>gaussian</type><mean>0</mean><stddev>0.005</stddev></noise>
  </camera>
</sensor>
"""


# Below the pads, between the last lift stage and the pad frame: carries everything on the pads.
LOAD_SDF = """
<sensor name="lift_load" type="force_torque">
  <topic>/amr/lift_load</topic>
  <update_rate>50</update_rate>
  <always_on>true</always_on>
  <force_torque><frame>sensor</frame><measure_direction>child_to_parent</measure_direction></force_torque>
</sensor>
"""
# Wheel distance for turning, in metres. The wheels are 0.92 m apart, but they slip a little on every
# turn: with 0.92 a true 90 degree turn is counted as about 85.5. Driving straight is not affected.
WHEEL_SEPARATION = .92 / 1.053
LIFT_JOINTS = ('lift_axis1', 'lift_axis2', 'lift_axis3')     # the lift height is their sum


def pose_text(m, back=0.):
    return f'{m.x - back} {m.y} {m.z} 0 {m.pitch} {m.yaw}'


def _housing(chassis, name, pose, geometry):
    """Visible sensor body. No collision shape and no mass, so the lift physics is unchanged."""
    chassis.append(ET.fromstring(
        f'<visual name="{name}_housing"><pose>{pose}</pose><geometry>{geometry}</geometry>'
        '<material><ambient>.1 .35 .8 1</ambient><diffuse>.1 .35 .8 1</diffuse></material></visual>'))


def add_sensors(world, robot):
    """Add sensors and the systems they need to parsed SDF <world> and <model> elements."""
    for filename, name in WORLD_SYSTEMS:
        plugin = ET.SubElement(world, 'plugin', filename=filename, name=name)
        if 'Sensors' in name:
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'

    chassis = robot.find("link[@name='chassis']")
    for m in LIDARS:
        chassis.append(ET.fromstring(LIDAR_SDF.format(name=m.name, pose=pose_text(m), frame=m.frame)))
        _housing(chassis, m.name, pose_text(m),
                 '<cylinder><radius>.02</radius><length>.05</length></cylinder>')
    chassis.append(ET.fromstring(CAMERA_SDF.format(
        name=CAMERA.name, pose=pose_text(CAMERA), frame=CAMERA_OPTICAL_FRAME)))
    # The housing sits behind the lens so that it never enters the picture.
    _housing(chassis, CAMERA.name, pose_text(CAMERA, back=.012), '<box><size>.02 .09 .025</size></box>')

    robot.find(f"joint[@name='{LIFT_JOINTS[-1]}']").append(ET.fromstring(LOAD_SDF))
    joints = ET.SubElement(robot, 'plugin', filename='gz-sim-joint-state-publisher-system',
                           name='gz::sim::systems::JointStatePublisher')
    ET.SubElement(joints, 'topic').text = '/amr/lift_joints'
    for name in LIFT_JOINTS:
        ET.SubElement(joints, 'joint_name').text = name

    # Give wheel odometry the standard ROS frame names.
    drive = robot.find("plugin[@name='gz::sim::systems::DiffDrive']")
    drive.find('wheel_separation').text = f'{WHEEL_SEPARATION:.4f}'
    for key, value in (('frame_id', 'odom'), ('child_frame_id', 'base_link'), ('tf_topic', '/amr/tf')):
        ET.SubElement(drive, key).text = value
