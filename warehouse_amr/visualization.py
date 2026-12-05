"""Shared Matplotlib warehouse view used by the ROS GUI and standalone preview."""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle
from matplotlib.widgets import Button
from .core import STATIONS, RESOLUTION, RADIUS, cell_center, warehouse_grid


class WarehouseView:
    def __init__(self, on_goal, title='Warehouse AMR | ROS 2 + A*'):
        self.fig, self.ax = plt.subplots(figsize=(10, 7))
        self.fig.subplots_adjust(left=.08, right=.97, bottom=.20, top=.90)
        self.ax.set_title(title, fontsize=16, fontweight='bold', pad=12)
        self.ax.set_xlabel('Warehouse x (m)')
        self.ax.set_ylabel('Warehouse y (m)')
        self.ax.set_aspect('equal')
        self.map_image = self.ax.imshow(warehouse_grid(), origin='lower', interpolation='nearest',
            cmap=ListedColormap(['#f4f6f8', '#526377']), vmin=0, vmax=100,
            extent=(0,20,0,14), zorder=0)
        self.ax.set_xticks(np.arange(21), minor=True)
        self.ax.set_yticks(np.arange(15), minor=True)
        self.ax.grid(which='minor', color='#d5dce4', linewidth=.45)
        self.ax.set_xlim(0,20); self.ax.set_ylim(0,14)
        for station, cell in STATIONS.items():
            x,y=cell_center(cell)
            self.ax.scatter(x,y,marker='s',s=230,color='#edb85a',edgecolor='#9a681e',zorder=2)
            self.ax.text(x,y+.48,station,ha='center',fontsize=9,fontweight='bold',zorder=3)
        self.path, = self.ax.plot([], [], '--', lw=2, color='#16865b',label='Planned A* route',zorder=3)
        self.trail, = self.ax.plot([], [], '-', lw=1.6, color='#4285c5',label='Driven trajectory',zorder=3)
        self.robot = Circle(cell_center(STATIONS['HOME']), RADIUS, color='#165cad', zorder=5)
        self.ax.add_patch(self.robot)
        self.heading, = self.ax.plot([], [], color='#0b2d50',lw=2.5,zorder=6)
        self.ax.legend(loc='upper center', ncol=2,frameon=True,fontsize=9)
        self.status = self.fig.text(.08,.115,'Select a destination',fontsize=11)
        self.detail = self.fig.text(.08,.085,'',fontsize=9,color='#465568')
        self.buttons=[]
        for i,station in enumerate(STATIONS):
            ax=self.fig.add_axes([.08+i*.225,.022,.19,.044])
            b=Button(ax,'Go to '+station,color='#e7edf4',hovercolor='#c9dbef')
            b.on_clicked(lambda _event, s=station:on_goal(s))
            self.buttons.append(b)
        self.trace=[]

    def set_grid(self, grid):
        self.map_image.set_data(grid)

    def set_path(self, points):
        self.path.set_data(*zip(*points) if points else ([],[]))
        self.trace=[]
        self.trail.set_data([],[])

    def update(self, pose, status, detail):
        import math
        self.status.set_text(status)
        self.detail.set_text(detail)
        if pose is not None:
            x,y=pose.x,pose.y
            self.robot.center=(x,y)
            self.heading.set_data([x,x+.35*math.cos(pose.yaw)],[y,y+.35*math.sin(pose.yaw)])
            if not self.trace or math.hypot(x-self.trace[-1][0],y-self.trace[-1][1])>.035:
                self.trace.append((x,y))
                self.trace=self.trace[-10000:]
                self.trail.set_data(*zip(*self.trace))
        self.fig.canvas.draw_idle()
