"""
center_of_gravity.py

Figure of the kinematic bicycle model at the center of gravity: the center of
gravity l_r ahead of the rear axle, its velocity v_c perpendicular to the line
from the center of rotation, the sideslip angle beta between v_c and the
heading, and the component of v_c along the body, which is the rear axle's
speed v

Author: Shisato Yano
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Polygon

import figure_style as style

L = 4.0          # wheelbase [m]
L_R = 1.8        # distance from the rear axle to the center of gravity [m]
DELTA = 0.6      # steering angle [rad]
V = 1.6          # length of the rear axle's velocity arrow (speed v) in the figure
REAR = np.array([0.0, 0.0])

forward = np.array([1.0, 0.0])
left = np.array([0.0, 1.0])
front = REAR + L * forward
cog = REAR + L_R * forward
radius = L / np.tan(DELTA)
icr = REAR + radius * left
beta = np.arctan(L_R * np.tan(DELTA) / L)
cog_dir = np.array([np.cos(beta), np.sin(beta)])
v_c = V / np.cos(beta)


def wheel(center: np.ndarray, angle: float) -> np.ndarray:
    d = np.array([np.cos(angle), np.sin(angle)])
    n = np.array([-np.sin(angle), np.cos(angle)])
    return np.array([center - 0.5 * d - 0.13 * n, center + 0.5 * d - 0.13 * n,
                     center + 0.5 * d + 0.13 * n, center - 0.5 * d + 0.13 * n])


def arrow(ax, start: np.ndarray, end: np.ndarray, color: str) -> None:
    ax.annotate("", end, start, arrowprops=dict(arrowstyle="->", color=color, lw=1.8))


fig = plt.figure()
ax = fig.add_subplot()
ax.set_aspect("equal")
ax.axis("off")

# Body line and wheels
ax.plot(*np.column_stack([REAR, front]), color=style.VEHICLE)
ax.add_patch(Polygon(wheel(REAR, 0.0), closed=True, color=style.VEHICLE))
ax.add_patch(Polygon(wheel(front, DELTA), closed=True, color=style.CONTROL))
ax.text(*(front + [0.45, 0.35]), r"$\delta$", color=style.CONTROL)

# Lines toward the center of rotation, cut off: it is R above the rear axle
for point in (REAR, cog):
    end = point + 0.35 * (icr - point)
    ax.plot(*np.column_stack([point, end]), "--", color=style.COURSE)
ax.text(*(REAR + 0.35 * (icr - REAR) + [-0.6, 0.15]), "to the center of rotation", color=style.COURSE)

# Distance l_r along the body
ax.annotate("", cog - 0.8 * left, REAR - 0.8 * left, arrowprops=dict(arrowstyle="<->", color=style.VEHICLE, lw=1.0))
ax.text(*((REAR + cog) / 2 - 1.15 * left + [-0.08, 0.0]), r"$l_r$", color=style.VEHICLE)

# Rear axle: velocity along the body
ax.plot(*REAR, "o", color=style.VEHICLE)
ax.text(*(REAR + [-1.1, -0.5]), r"rear axle $(x, y)$", color=style.VEHICLE)

# Center of gravity: velocity v_c at the angle beta, and its component v along the body
ax.plot(*cog, "o", color=style.VEHICLE)
ax.text(*(cog + [-0.2, -0.5]), r"$(x_c, y_c)$", color=style.VEHICLE)
tip = cog + v_c * cog_dir
arrow(ax, cog, tip, style.VEHICLE)
ax.text(*(tip + [0.05, 0.05]), r"$v_c$", color=style.VEHICLE)
arrow(ax, cog, cog + V * forward, style.COURSE)
ax.plot(*np.column_stack([tip, cog + V * forward]), ":", color=style.COURSE)
ax.text(*(cog + V * forward + [-0.4, -0.5]), r"$v = v_c\cos\beta$", color=style.COURSE)
ax.add_patch(Arc(cog, 2.0, 2.0, theta1=0.0, theta2=np.degrees(beta), color=style.ERROR))
ax.text(*(cog + 1.1 * np.array([np.cos(beta / 2), np.sin(beta / 2)]) + [0.0, -0.08]), r"$\beta$", color=style.ERROR)

ax.set_xlim(-1.4, 4.9)
ax.set_ylim(-1.4, 2.5)
