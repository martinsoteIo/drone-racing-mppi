"""Lines for RViz. The configuration of lab 3 (config_file.rviz) shows the topics gate_markers and trajectory_markers."""
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

GREEN, GREY, BLUE = (0.0, 1.0, 0.0), (0.6, 0.6, 0.6), (0.1, 0.4, 1.0)


def line(name, number, points, color, width):
    """A line through the points."""
    marker = Marker()
    marker.header.frame_id = 'earth'
    marker.ns = name
    marker.id = number
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.scale.x = width
    marker.pose.orientation.w = 1.0
    marker.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
    for x, y, z in points:
        marker.points.append(Point(x=float(x), y=float(y), z=float(z)))
    return marker


def gates(track):
    """The frame of every gate."""
    markers = []
    for i in range(track.N):
        side = track.half * track.side[i]
        up = [0.0, 0.0, track.half]
        centre = track.p_gate[i]
        corners = [centre + side + up, centre - side + up, centre - side - up, centre + side - up, centre + side + up]
        markers.append(line('mppi_gates', i, corners, GREEN, 0.05))
    return MarkerArray(markers=markers)


def path(name, points, color):
    """A path: the reference trajectory, or what the MPPI wants to do."""
    return MarkerArray(markers=[line(name, 0, points, color, 0.04)])
