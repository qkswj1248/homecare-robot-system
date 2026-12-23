"""Waffle Pi tray, relative to base_link. Gazebo Classic starts rays beyond the posts."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

POSTS = [(x, y) for x in (-.064, .064) for y in (-.073, .073)]
POST_RADIUS = .004


def blocked_indices(count, start, step):
    return [i for i in range(count) if any(
        math.cos(start + i * step - math.atan2(y, x)) >= math.sqrt(1 - POST_RADIUS**2 / (x*x+y*y))
        for x, y in POSTS)]


def mount(sdf, directory, mass=.18):
    root = ET.fromstring(sdf)
    base = root.find(".//link[@name='base_link']")
    base.find('visual/geometry/mesh/uri').text = 'model://turtlebot3_common/meshes/bases/waffle_pi_base.stl'
    for part, color in [('support', '0.94 0.95 0.94 1'), ('funnel', '1 0.66 0.05 1')]:
        uri = (Path(directory) / (part + '.stl')).resolve(strict=True).as_uri()
        visual = ET.SubElement(base, 'visual', name='tray_' + part)
        ET.SubElement(visual, 'pose').text = '-0.064 0 0.0915 0 0 0'
        mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
        ET.SubElement(mesh, 'uri').text = uri
        ET.SubElement(mesh, 'scale').text = '0.001 0.001 0.001'
        mat = ET.SubElement(visual, 'material')
        for tag in ('ambient', 'diffuse'):
            ET.SubElement(mat, tag).text = color
    # Conservative envelope above scan plane. Posts intersect the scan below range_min.
    base.append(ET.fromstring("""<collision name="tray_top"><pose>-.064 0 .1994 0 0 0</pose>
      <geometry><box><size>.168 .168 .0858</size></box></geometry></collision>"""))
    for i, (x,y) in enumerate(POSTS):
        base.append(ET.fromstring(f"""<collision name="post{i}"><pose>{x-.064} {y} .124 0 0 0</pose>
          <geometry><cylinder><radius>{POST_RADIUS}</radius><length>.065</length></cylinder></geometry></collision>"""))
    # Approximate loaded base inertia with a uniform tray envelope and parallel-axis shift.
    inertial = base.find('inertial')
    m = float(inertial.findtext('mass'))
    dz = .174 - .048
    inertial.find('mass').text = str(m + mass)
    inertial.find('pose').text = f'-.064 0 {.048 + dz*mass/(m+mass)} 0 0 0'
    for axis in ('ixx','iyy','izz'):
        v = inertial.find('inertia/' + axis)
        delta = mass*.168**2/6 if axis == 'izz' else mass*(.168**2+.086**2)/12 + m*mass*dz**2/(m+mass)
        v.text = str(float(v.text) + delta)
    laser = root.find(".//sensor[@type='ray']")
    laser.find('ray/range/min').text = '.16'
    laser.find('ray/range/max').text = '8.0'
    laser.find('plugin/ros/remapping').text = '~/out:=scan_raw'
    return ET.tostring(root, encoding='unicode')


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('tray_scan')
    pub = node.create_publisher(LaserScan, '/scan', 10)
    cache = {}

    def apply(msg):
        key = len(msg.ranges), msg.angle_min, msg.angle_increment
        if key not in cache:
            cache[key] = blocked_indices(*key)
            node.get_logger().info(f'LDS-02 masked {len(cache[key])}/{key[0]} rays: {cache[key]}')
        for i in cache[key]:
            msg.ranges[i] = math.nan
            if i < len(msg.intensities):
                msg.intensities[i] = 0.
        pub.publish(msg)

    node.create_subscription(LaserScan, '/scan_raw', apply, qos_profile_sensor_data)
    rclpy.spin(node)

