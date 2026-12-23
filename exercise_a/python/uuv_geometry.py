"""Illustrative FRD geometry in dimensionless display units, never for allocation."""

import numpy as np


def build_vehicle():
    """Return polygon faces and colors for an open-frame eight-thruster ROV."""
    faces, colors = [], []

    def add(face, color):
        faces.append(np.asarray(face))
        colors.append(color)

    def box(center, size, color):
        signs = np.array([[-1,-1], [1,-1], [1,1], [-1,1]])
        xy = signs * np.array(size[:2]) / 2
        ends = [center + np.column_stack((xy, np.full(4, z)))
                for z in (-size[2]/2, size[2]/2)]
        add(ends[0], color)
        add(ends[1], color)
        for i in range(4):
            add([ends[0][i-1], ends[0][i], ends[1][i], ends[1][i-1]], color)

    def cylinder(center, axis, radius, length, color, cap):
        axis = np.array(axis) / np.linalg.norm(axis)
        u = np.array([-axis[1], axis[0], 0]) if axis[2] == 0 else np.array([1, 0, 0])
        v = np.cross(axis, u)
        t = np.linspace(0, 2*np.pi, 16, endpoint=False)[:, None]
        ring = radius * (np.cos(t)*u + np.sin(t)*v)
        a = center + ring - axis*length/2
        b = center + ring + axis*length/2
        for i in range(len(ring)):
            add([a[i-1], a[i], b[i], b[i-1]], color)
        add(a, cap)
        add(b, cap)

    frame, dark, yellow = "#324961", "#101d2f", "#ffbe32"
    forward = (1, 0, 0)
    cylinder((0, 0, 0), forward, .115, .82, "#7b98ac", frame)
    cylinder((.44, 0, 0), forward, .082, .07, dark, "#38c9ec")
    for side in (-1, 1):
        box((0, side*.155, -.19), (.81, .14, .095), yellow)
        box((0, side*.175, .21), (.94, .055, .045), frame)
        box((side*.31, 0, .15), (.055, .65, .04), frame)
        for end in (-1, 1):
            box((end*.31, side*.175, 0), (.05, .04, .42), frame)
            cylinder((end*.16, side*.31, -.09), (0, 0, 1), .098, .15, frame, dark)
            cylinder((end*.39, side*.29, .046), (1, -side*end, 0), .088, .15, frame, dark)
    return faces, colors


def rotate_faces(faces, R_b_n):
    """Each vertex is a row, so (R @ point).T becomes point.T @ R.T."""
    return [face @ R_b_n.T for face in faces]
