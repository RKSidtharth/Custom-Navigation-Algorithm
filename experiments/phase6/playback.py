"""Offline visualization of logged measurements, never motor commands."""
import argparse
from math import cos, sin, pi
import subprocess
import time
from xml.etree import ElementTree as ET
import numpy as np
from experiments.phase5.bench import scene
from experiments.phase6.prepare import OUT


def load(seed,method):
    return np.loadtxt(OUT/'logs'/f'{seed}_{method}.csv',delimiter=',',ndmin=2)


def positions(paths,t):
    k = int(t)
    for path in paths:
        x,y = path[k+10]
        yield x,y+(path[k+11][1]-y)*(t-k)


def poses(paths,row):
    yield 'rover',row[1],row[2],row[3]
    for i,(x,y) in enumerate(positions(paths,row[0])):
        yield f'obstacle_{i}',x,y,0.


def world(grid,paths,first):
    sdf = ET.Element('sdf',version='1.8')
    w = ET.SubElement(sdf,'world',name='phase6_replay')

    def model(name,x,y,angle,color,kind='box'):
        obj = ET.SubElement(w,'model',name=name)
        ET.SubElement(obj,'static').text = 'true'
        ET.SubElement(obj,'pose').text = f'{x} {y} 0.25 0 0 {angle}'
        visual = ET.SubElement(ET.SubElement(obj,'link',name='base'),'visual',name='body')
        shape = ET.SubElement(ET.SubElement(visual,'geometry'),kind)
        if kind=='box':
            ET.SubElement(shape,'size').text = '1 1 0.5'
        else:
            ET.SubElement(shape,'radius').text = '.38' if name=='rover' else '.35'
            ET.SubElement(shape,'length').text = '.5'
        ET.SubElement(ET.SubElement(visual,'material'),'emissive').text = color
    for r,c in np.argwhere(grid._occupancy):
        model(f'wall_{r}_{c}',c,r,0,'.07 .12 .19 1')
    for name,x,y,angle in poses(paths,first):
        model(name,x,y,angle,'0 .8 .6 1' if name=='rover' else '1 .3 0 1','cylinder')
    ET.indent(sdf)
    return ET.tostring(sdf,encoding='unicode')


def ignition(paths,rows):
    for row in rows:
        for name,x,y,yaw in poses(paths,row):
            req = (f'name: "{name}", position: {{x: {x} y: {y} z: 0.25}}, '
                   f'orientation: {{z: {sin(yaw/2)} w: {cos(yaw/2)}}}')
            res = subprocess.run(['ign','service','-s','/world/phase6_replay/set_pose',
                '--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean',
                '--timeout','2000','--req',req],capture_output=True,text=True,check=True)
            if 'data: true' not in res.stdout:
                raise RuntimeError(f'Pose service failed for {name}: {res.stdout} {res.stderr}')
        time.sleep(.25)


def ros(rows):
    import rclpy
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from tf2_ros import TransformBroadcaster
    rclpy.init()
    node = rclpy.create_node('phase6_log_player')
    pub = node.create_publisher(LaserScan,'/phase6/scan',10)
    pose = node.create_publisher(PoseStamped,'/phase6/truth',10)
    tf = TransformBroadcaster(node)
    try:
        time.sleep(1)
        for row in rows:
            scan = LaserScan()
            scan.header.stamp = node.get_clock().now().to_msg()
            scan.header.frame_id = 'phase6_laser'
            scan.angle_increment = 2*pi/72
            scan.angle_max = 71*scan.angle_increment
            scan.range_min,scan.range_max,scan.scan_time = .01,7.,.25
            scan.ranges = [float(v) if v>=0 else float('nan') for v in row[11:]]
            p = PoseStamped()
            p.header.stamp,p.header.frame_id = scan.header.stamp,'phase6_map'
            p.pose.position.x,p.pose.position.y = float(row[1]),float(row[2])
            p.pose.orientation.z,p.pose.orientation.w = sin(row[3]/2),cos(row[3]/2)
            tr = TransformStamped()
            tr.header,tr.child_frame_id = p.header,scan.header.frame_id
            tr.transform.translation.x,tr.transform.translation.y = p.pose.position.x,p.pose.position.y
            tr.transform.rotation = p.pose.orientation
            tf.sendTransform(tr)
            pose.publish(p)
            pub.publish(scan)
            time.sleep(.25)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('mode',choices=['world','ros','ign'])
    parser.add_argument('--seed',type=int,default=50012)
    parser.add_argument('--method',type=int,default=2,choices=[0,1,2])
    args = parser.parse_args()
    grid,_,_,paths,_ = scene(args.seed)
    rows = load(args.seed,args.method)
    if args.mode=='world':
        (OUT/'warehouse.sdf').write_text(world(grid,paths,rows[0])+'\n')
    elif args.mode=='ros':
        ros(rows)
    else:
        ignition(paths,rows)
