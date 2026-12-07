import numpy as np
from krazy8_control.world_view_node import wall_triangles


def area(tri):
    (ax, ay), (bx, by), (cx, cy) = tri
    return abs((bx - ax) * (cy - ay) - (cx - ax) * (by - ay)) / 2


def test_wall_triangles_cover_the_rectangle_minus_the_circle():
    segments, r = 24, 0.3
    tris = wall_triangles(-2.0, 2.0, -1.0, 1.0, r, segments)
    circle_polygon = segments / 2 * r * r * np.sin(2 * np.pi / segments)  # the n-gon the fans leave empty
    assert abs(sum(area(t) for t in tris) - (4.0 * 2.0 - circle_polygon)) < 1e-9


def test_wall_triangles_leave_the_hole_empty():
    tris = wall_triangles(-2.0, 2.0, -1.0, 1.0, 0.3, 24)
    assert all(np.mean(t, axis=0) @ np.mean(t, axis=0) >= 0.3 ** 2 * 0.99 ** 2 for t in tris)
