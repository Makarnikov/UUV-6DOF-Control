"""Explore BODY orientation in the fixed North-East-Down frame."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.widgets import Slider
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from rotation_matrix import rotation_body_to_ned
from uuv_geometry import build_vehicle, rotate_faces


def draw_ned():
    fig = plt.figure(figsize=(8, 8))
    ax = fig.add_subplot(projection="3d")
    fig.subplots_adjust(left=0, right=1, bottom=0.23, top=0.95)
    ax.set_proj_type("ortho")
    ax.set_box_aspect((1, 1, 1), zoom=1.28)

    # Reverse both Y and Z to keep the view right-handed with positive Z down.
    ax.set_xlim(-1.1, 1.1)
    ax.set_ylim(1.1, -1.1)
    ax.set_zlim(1.1, -1.1)
    ax.view_init(elev=35, azim=-45)
    ax.set_axis_off()

    for direction, label, color in [
        ((1, 0, 0), "X · North", "#bd402e"),
        ((0, 1, 0), "Y · East", "#087957"),
        ((0, 0, 1), "Z · Down", "#235dc1"),
    ]:
        x, y, z = direction
        ax.quiver(0, 0, 0, x, y, z, color=color, linewidth=3, arrow_length_ratio=0.13)
        ax.text(1.31 * x, 1.31 * y, 1.31 * z, label, color=color, ha="center",
                va="center", fontsize=12, weight="bold")

    ax.scatter(0, 0, 0, color="#172334", s=40)
    return fig, ax


def draw_body(ax, R_b_n):

    body_x = R_b_n[:, 0]
    body_y = R_b_n[:, 1]
    body_z = R_b_n[:, 2]

    arrow_x = ax.quiver(
        0, 0, 0,
        body_x[0], body_x[1], body_x[2],
        color="#ed8500", label="BODY Forward",
        length=0.87, linewidth=3,
        arrow_length_ratio=0.13
    )

    arrow_y = ax.quiver(
        0, 0, 0,
        body_y[0], body_y[1], body_y[2],
        color="#8732be", label="BODY Right",
        length=0.87, linewidth=3,
        arrow_length_ratio=0.13
    )

    arrow_z = ax.quiver(
        0, 0, 0,
        body_z[0], body_z[1], body_z[2],
        color="#009aba", label="BODY Down",
        length=0.87, linewidth=3,
        arrow_length_ratio=0.13
    )
    return arrow_x, arrow_y, arrow_z


def create_visualization():
    fig, ax = draw_ned()
    fig.suptitle("BODY orientation in North–East–Down", fontsize=15)

    def angle_slider(y, label, limit, initial):
        track = fig.add_axes([0.17, y, 0.68, 0.035])
        return Slider(track, label, -limit, limit, valinit=initial,
                      valstep=1, valfmt="%d°", color="#285d85")

    roll = angle_slider(0.16, "Roll", 180, -10)
    pitch = angle_slider(0.10, "Pitch", 90, 10)
    yaw = angle_slider(0.04, "Yaw", 180, 95)
    sliders = (roll, pitch, yaw)
    arrows = []
    faces, colors = build_vehicle()
    vehicle = Poly3DCollection(faces, facecolors=colors, edgecolors="#192d42", linewidths=0.25)
    ax.add_collection3d(vehicle)

    def update(_value):
        phi, theta, psi = np.deg2rad([roll.val, pitch.val, yaw.val])
        R_b_n = rotation_body_to_ned(phi, theta, psi)
        vehicle.set_verts(rotate_faces(faces, R_b_n))

        # Replace only the moving arrows so the camera and NED frame stay fixed.
        for arrow in arrows:
            arrow.remove()
        arrows[:] = draw_body(ax, R_b_n)
        fig.canvas.draw_idle()

    update(None)
    fig.legend(handles=arrows, loc="upper center", bbox_to_anchor=(0.5, 0.94),
               ncol=3, frameon=False)
    for slider in sliders:
        slider.on_changed(update)

    return fig, sliders


if __name__ == "__main__":
    fig, sliders = create_visualization()
    if plt.get_backend().lower() == "agg":
        fig.savefig("ned_frame.png", dpi=150, bbox_inches="tight")
        print("Saved ned_frame.png. Use an interactive backend to move the sliders.")
    else:
        plt.show()
