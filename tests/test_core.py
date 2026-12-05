import math
import unittest
from collections import deque
import numpy as np
from warehouse_amr.core import (warehouse_grid, STATIONS, astar, neighbors, free,
    home_pose, cell_center, world_cell, Pose, WaypointFollower, integrate, collision)


def bfs_distance(grid,start,goal):
    queue=deque([(start,0)])
    seen={start}
    while queue:
        cell,d=queue.popleft()
        if cell==goal:
            return d
        for nxt in neighbors(grid,cell):
            if nxt not in seen:
                seen.add(nxt); queue.append((nxt,d+1))
    return None


def navigate(grid,pose,station):
    path=astar(grid,world_cell(pose.x,pose.y),STATIONS[station])
    follower=WaypointFollower()
    follower.set_path([cell_center(c) for c in path])
    for i in range(5000):
        v,w,arrived=follower.command(pose)
        if arrived:
            return pose,i
        pose,blocked=integrate(grid,pose,v,w,.05)
        if blocked:
            raise AssertionError('Collision during planned route')
    raise AssertionError('Navigation timeout')


class TestCore(unittest.TestCase):
    def setUp(self):
        self.grid=warehouse_grid()

    def test_all_station_routes_optimal(self):
        for a in STATIONS.values():
            for b in STATIONS.values():
                path=astar(self.grid,a,b)
                self.assertEqual(len(path)-1,bfs_distance(self.grid,a,b))
                self.assertEqual(path[0],a); self.assertEqual(path[-1],b)
                self.assertTrue(all(free(self.grid,c) for c in path))
                self.assertTrue(all(abs(p[0]-q[0])+abs(p[1]-q[1])==1 for p,q in zip(path,path[1:])))

    def test_blocked_or_invalid_goal(self):
        self.assertEqual(astar(self.grid,(1,1),(4,3)),[])
        self.assertEqual(astar(self.grid,(1,1),(-1,0)),[])
        grid=np.zeros((5,5),dtype=int); grid[2,:]=100
        self.assertEqual(astar(grid,(1,1),(1,3)),[])

    def test_detour_around_shelf(self):
        path=astar(self.grid,(3,4),(6,4))
        self.assertGreater(len(path)-1,3)
        self.assertEqual(len(path)-1,bfs_distance(self.grid,(3,4),(6,4)))

    def test_navigation_all_station_pairs(self):
        for a in STATIONS.values():
            for b in STATIONS:
                pose,_=navigate(self.grid,Pose(*cell_center(a)),b)
                self.assertLessEqual(math.dist((pose.x,pose.y),cell_center(STATIONS[b])),.04501)

    def test_sequential_delivery(self):
        pose=home_pose()
        for station in ('B','A','C','HOME'):
            pose,_=navigate(self.grid,pose,station)
            self.assertLessEqual(math.dist((pose.x,pose.y),cell_center(STATIONS[station])),.04501)

    def test_change_destination_mid_motion(self):
        pose=home_pose(); follower=WaypointFollower()
        follower.set_path([cell_center(c) for c in astar(self.grid,STATIONS['HOME'],STATIONS['B'])])
        for _ in range(80):
            v,w,_=follower.command(pose); pose,blocked=integrate(self.grid,pose,v,w,.05)
            self.assertFalse(blocked)
        pose,_=navigate(self.grid,pose,'C')
        self.assertLessEqual(math.dist((pose.x,pose.y),cell_center(STATIONS['C'])),.04501)

    def test_collision_guard(self):
        pose=Pose(3.5,4.5,0.0)
        stopped,blocked=integrate(self.grid,pose,1.4,0,1.0)
        self.assertTrue(blocked)
        self.assertFalse(collision(self.grid,stopped.x,stopped.y))
        self.assertLess(stopped.x,4)

    def test_empty_path_stops(self):
        self.assertEqual(WaypointFollower().command(home_pose()),(0.,0.,False))


if __name__=='__main__':
    unittest.main()
