"""ROS 2 Node for visualization. Only displays the result (movement, targets, obstacles). No algorithm logic here."""

import json
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray
from gp_manipulator_synth.scenes import get_scene, box_center_size

def create_marker(ns, marker_id, marker_type, position, scale, rgba, stamp):
    """Creates a visualization_msgs/Marker with given properties."""
    marker = Marker()
    marker.header.frame_id = "base_link"
    marker.header.stamp = stamp
    marker.ns = ns
    marker.id = marker_id
    marker.type = marker_type
    marker.action = Marker.ADD

    marker.pose.position.x = float(position[0])
    marker.pose.position.y = float(position[1])
    marker.pose.position.z = float(position[2])
    marker.pose.orientation.w = 1.0

    marker.scale.x = float(scale[0])
    marker.scale.y = float(scale[1])
    marker.scale.z = float(scale[2])

    marker.color.r = float(rgba[0])
    marker.color.g = float(rgba[1])
    marker.color.b = float(rgba[2])
    marker.color.a = float(rgba[3])

    return marker

class ViewerNode(Node):
    """ROS 2 Node to visualize the synthesized manipulator, targets, and obstacles."""
    
    def __init__(self):
        super().__init__("viewer")
        
        result_file = self.declare_parameter("result_file", "").value
        with open(result_file, 'r') as f:
            data = json.load(f)
            
        self.scene = get_scene(data["scenario"])
        self.angles = data["angles"]
        self.num_links = len(data["genes"])
        
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/target_markers", 10)
        
        # Animation parameters
        self.tick = 0
        self.move_duration = 60
        self.pause_duration = 25
        
        self.create_timer(0.05, self.timer_callback)
        self.get_logger().info(f"Loaded scenario '{data['scenario']}' with {self.num_links} links.")

    def timer_callback(self):
        """Timer callback for animation step."""
        segment_duration = self.move_duration + self.pause_duration
        current_tick = self.tick % (segment_duration * len(self.angles))
        
        start_idx = current_tick // segment_duration
        local_tick = current_tick % segment_duration
        end_idx = (start_idx + 1) % len(self.angles)
        
        # Interpolation step (cosine interpolation during move_duration, then hold)
        if local_tick < self.move_duration:
            s = 0.5 * (1 - np.cos(np.pi * local_tick / self.move_duration))
        else:
            s = 1.0
            
        current_angles = (1 - s) * np.array(self.angles[start_idx]) + s * np.array(self.angles[end_idx])

        stamp = self.get_clock().now().to_msg()
        
        # Publish joint states
        js = JointState()
        js.header.stamp = stamp
        js.name = [f"joint_{i + 1}" for i in range(self.num_links)]
        js.position = current_angles.tolist()
        self.joint_pub.publish(js)

        markers = []
        
        # Target markers
        for i, (x, y, z) in enumerate(self.scene["targets"]):
            is_active = (i == end_idx)
            scale = (0.085,) * 3 if is_active else (0.065,) * 3
            rgba = (0.1, 1, 0.2, 0.95) if is_active else (1, 0.55, 0, 0.8)
            
            markers.append(create_marker("targets", i, Marker.SPHERE, (x, y, z), scale, rgba, stamp))
            
            label_marker = create_marker("labels", i, Marker.TEXT_VIEW_FACING, (x, y, z + 0.08), (0.05,) * 3, (1, 1, 1, 1), stamp)
            label_marker.text = f"#{i + 1}"
            markers.append(label_marker)
            
        # Obstacle markers
        for j, box in enumerate(self.scene["obstacles"]):
            center, size = box_center_size(box)
            markers.append(create_marker("obstacles", j, Marker.CUBE, center, size, (1, 0.2, 0.2, 0.5), stamp))
            
        self.marker_pub.publish(MarkerArray(markers=markers))
        self.tick += 1

def main(args=None):
    rclpy.init(args=args)
    node = ViewerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()