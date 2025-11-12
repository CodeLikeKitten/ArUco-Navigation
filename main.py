
#!/usr/bin/env python3
import rospy
from aruco_pose.msg import MarkerArray
from math import sqrt

# Dictionary to store latest marker data by ID
marker_dict = {}

# Current robot position (replace with your real robot localization)
robot_position = {'x': 0.0, 'y': 0.0, 'z': 0.0}

def markers_callback(msg):
    global marker_dict
    for marker in msg.markers:
        try:
            pos = marker.pose.position
        except AttributeError:
            pos = marker.pose.pose.position

        marker_dict[marker.id] = {
            'position': {'x': pos.x, 'y': pos.y, 'z': pos.z},
            'stamp': msg.header.stamp.to_sec()
        }

    if marker_dict:
        centroid = compute_centroid(marker_dict)
        offset = {
            'x': centroid['x'] - robot_position['x'],
            'y': centroid['y'] - robot_position['y'],
            'z': centroid['z'] - robot_position['z']
        }
        distance = sqrt(offset['x']**2 + offset['y']**2 + offset['z']**2)

        # Pretty print
        print("\n--- Marker Report ---")
        for mid, data in marker_dict.items():
            pos = data['position']
            print(f"Marker ID {mid}: x={pos['x']:.2f}, y={pos['y']:.2f}, z={pos['z']:.2f}")
        print(f"Centroid: x={centroid['x']:.2f}, y={centroid['y']:.2f}, z={centroid['z']:.2f}")
        print(f"Move vector: x={offset['x']:.2f}, y={offset['y']:.2f}, z={offset['z']:.2f}, distance={distance:.2f}")
        print("--------------------\n")

def compute_centroid(markers):
    total_x = total_y = total_z = 0.0
    count = len(markers)
    for data in markers.values():
        pos = data['position']
        total_x += pos['x']
        total_y += pos['y']
        total_z += pos['z']
    return {'x': total_x / count, 'y': total_y / count, 'z': total_z / count}

def main():
    rospy.init_node('marker_center_node')
    rospy.Subscriber('aruco_detect/markers', MarkerArray, markers_callback)
    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
