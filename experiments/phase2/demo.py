"""Generate a Gazebo world and a matching ROS 2 occupancy-grid example."""
from xml.etree import ElementTree as ET
from pathlib import Path
import numpy as np

GRID = np.zeros((12,20),dtype=int)
GRID[:9,9] = 1
START, GOAL = (3,2), (3,17)


def world():
    sdf = ET.Element('sdf', version='1.8')
    scene = ET.SubElement(sdf,'world',name='navigation')
    light = ET.SubElement(scene,'light',name='sun',type='directional')
    ET.SubElement(light,'direction').text = '-0.3 0.3 -1'
    ET.SubElement(light,'diffuse').text = '1 1 1 1'
    for name,pose,size in [('floor','10 6 -0.05','20 12 0.1'),('wall','9.5 4.5 0.5','1 9 1')]:
        model = ET.SubElement(scene,'model',name=name)
        ET.SubElement(model,'static').text = 'true'
        ET.SubElement(model,'pose').text = pose+' 0 0 0'
        link = ET.SubElement(model,'link',name='body')
        for kind in ('visual','collision'):
            part = ET.SubElement(link,kind,name=kind)
            box = ET.SubElement(ET.SubElement(part,'geometry'),'box')
            ET.SubElement(box,'size').text = size
    ET.indent(sdf)
    return ET.tostring(sdf,encoding='unicode')


def publish():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid
    rclpy.init()
    node = rclpy.create_node('navigation_example')
    qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OccupancyGrid,'map',qos)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height = GRID.shape[::-1]
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = (100*GRID).ravel().tolist()
    pub.publish(grid)
    poses = []
    for topic,(row,col) in [('start',START),('goal',GOAL)]:
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = col+.5,row+.5
        p.pose.orientation.w = 1.0
        poses.append((node.create_publisher(PoseStamped,topic,10),p))

    def tick():
        for publisher, pose in poses:
            pose.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(pose)

    node.create_timer(1.0,tick)
    rclpy.spin(node)


if __name__ == '__main__':
    import sys
    if '--publish' in sys.argv:
        publish()
    else:
        Path(__file__).with_name('lane.sdf').write_text(world()+'\n')
