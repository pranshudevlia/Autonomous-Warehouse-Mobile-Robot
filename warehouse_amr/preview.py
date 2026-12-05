"""Optional ROS-free interactive preview using the same planning/motion core."""
import argparse
import matplotlib.pyplot as plt
from .core import warehouse_grid, home_pose, astar, world_cell, STATIONS, cell_center, WaypointFollower, integrate
from .visualization import WarehouseView


class Preview:
    def __init__(self):
        self.grid=warehouse_grid()
        self.pose=home_pose()
        self.follower=WaypointFollower()
        self.view=WarehouseView(self.goal,'Warehouse AMR | A* standalone preview (no ROS)')
        self.station='HOME'
        self.length=0

    def goal(self,station):
        self.station=station
        cells=astar(self.grid,world_cell(self.pose.x,self.pose.y),STATIONS[station])
        points=[cell_center(c) for c in cells]
        self.length=max(0,len(cells)-1)
        self.follower.set_path(points)
        self.view.set_path(points)

    def step(self,dt=.05,draw=True):
        v,w,arrived=self.follower.command(self.pose)
        self.pose,blocked=integrate(self.grid,self.pose,v,w,dt)
        state='BLOCKED' if blocked else 'ARRIVED' if arrived else 'NAVIGATING' if self.follower.points else 'IDLE'
        if draw:
            self.view.update(self.pose,f'{state} | {self.station}: {self.length} m grid route',f'Position: ({self.pose.x:.2f}, {self.pose.y:.2f}) m | v={v:.2f} m/s | w={w:.2f} rad/s')
        return arrived,blocked


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot',help='Save an actual completed HOME-to-B preview as PNG, then exit')
    args=parser.parse_args()
    demo=Preview()
    if args.snapshot:
        demo.goal('B')
        for _ in range(5000):
            arrived,blocked=demo.step(draw=False)
            demo.view.trace.append((demo.pose.x,demo.pose.y))
            if blocked:
                raise RuntimeError('Unexpected collision')
            if arrived:
                break
        else:
            raise RuntimeError('Did not arrive')
        demo.view.trail.set_data(*zip(*demo.view.trace))
        demo.view.update(demo.pose,'ARRIVED | B: '+str(demo.length)+' m grid route','Standalone model output; no ROS runtime used for this screenshot')
        demo.view.fig.savefig(args.snapshot,dpi=145,bbox_inches='tight')
        return
    demo.step()
    timer=demo.view.fig.canvas.new_timer(interval=50)
    def tick():
        demo.step()
        return True
    timer.add_callback(tick)
    timer.start()
    plt.show()


if __name__=='__main__':
    main()
