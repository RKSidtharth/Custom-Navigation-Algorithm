"""Deterministic visualization only. No robot commands or velocity topics."""
import argparse
from pathlib import Path
import subprocess
import time
from xml.etree import ElementTree as ET
from experiments.phase4.bench import METHODS,scene,simulate


def frames(seed,method):
    data = scene(seed)
    row,trace = simulate(seed,method,data)
    for t,x,v,w,mode,gap in trace:
        poses = [('robot',x,0.,.38)]
        poses.extend((f'crossing_{i}',*p[t+10],.35) for i,p in enumerate(data[2]))
        yield poses
    yield [('robot',x+(v+w)/2,0.,.38)]+[
        (f'crossing_{i}',*p[t+11],.35) for i,p in enumerate(data[2])]


def world(first):
    sdf = ET.Element('sdf',version='1.8')
    w = ET.SubElement(sdf,'world',name='phase4_replay')
    for name,x,y,r in first:
        model = ET.SubElement(w,'model',name=name)
        ET.SubElement(model,'static').text = 'true'
        ET.SubElement(model,'pose').text = f'{x} {y} {r} 0 0 0'
        link = ET.SubElement(model,'link',name='body')
        vis = ET.SubElement(link,'visual',name='disc')
        shape = ET.SubElement(ET.SubElement(vis,'geometry'),'cylinder')
        ET.SubElement(shape,'radius').text = str(r)
        ET.SubElement(shape,'length').text = '0.25'
        color = '0.1 0.4 0.9 1' if name=='robot' else '0.95 0.35 0.1 1'
        ET.SubElement(ET.SubElement(vis,'material'),'emissive').text = color
    ET.indent(sdf)
    return ET.tostring(sdf,encoding='unicode')


def ignition(sequence):
    for frame in sequence:
        for name,x,y,r in frame:
            req = f'name: "{name}", position: {{x: {x} y: {y} z: {r}}}, orientation: {{w: 1}}'
            result = subprocess.run(['ign','service','-s','/world/phase4_replay/set_pose',
                '--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean',
                '--timeout','2000','--req',req],capture_output=True,text=True,check=True)
            if 'data: true' not in result.stdout:
                raise RuntimeError(f'Pose update failed for {name}: {result.stdout} {result.stderr}')
        time.sleep(.35)


def ros(sequence):
    import rclpy
    from visualization_msgs.msg import Marker,MarkerArray
    rclpy.init()
    node = rclpy.create_node('phase4_replay')
    pub = node.create_publisher(MarkerArray,'/phase4_replay/markers',10)
    try:
        for frame in sequence:
            markers = MarkerArray()
            for i,(name,x,y,r) in enumerate(frame):
                m = Marker()
                m.header.frame_id = 'map'
                m.header.stamp = node.get_clock().now().to_msg()
                m.ns,m.id,m.type = 'phase4',i,Marker.CYLINDER
                m.pose.position.x,m.pose.position.y,m.pose.position.z = float(x),float(y),r
                m.pose.orientation.w = 1.
                m.scale.x,m.scale.y,m.scale.z = 2*r,2*r,.25
                m.color.r,m.color.g,m.color.b = (.1,.4,.9) if i==0 else (.95,.35,.1)
                m.color.a = 1.
                markers.markers.append(m)
            pub.publish(markers)
            rclpy.spin_once(node,timeout_sec=.35)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('mode',choices=['world','ign','ros'])
    parser.add_argument('--seed',type=int,default=40008)
    parser.add_argument('--method',choices=list(METHODS),default='two_sigma')
    args = parser.parse_args()
    sequence = frames(args.seed,args.method)
    if args.mode=='world':
        Path(__file__).with_name('crossings.sdf').write_text(world(next(sequence))+'\n')
    elif args.mode=='ign':
        ignition(sequence)
    else:
        ros(sequence)
