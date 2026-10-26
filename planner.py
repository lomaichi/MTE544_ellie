# Type of planner

import numpy as np

POINT_PLANNER=0; TRAJECTORY_PLANNER=1

SIGMOID=2; PARABOLA=3

TRAJECTORY_TYPE=PARABOLA

class planner:
    def __init__(self, type_):

        self.type=type_

    
    def plan(self, goalPoint=[-1.0, -1.0]):
        
        if self.type==POINT_PLANNER:
            return self.point_planner(goalPoint)
        
        elif self.type==TRAJECTORY_PLANNER:
            return self.trajectory_planner()


    def point_planner(self, goalPoint):
        x = goalPoint[0]
        y = goalPoint[1]
        return x, y

    # TODO Part 6: Implement the trajectories here
    def trajectory_planner(self):
        pass
        if TRAJECTORY_TYPE==SIGMOID:
            x = np.linspace(0.0, 2.5 , 20)
            y = 2 / (1 + np.exp(-2*x))-1
            return list(zip(x, y))
        elif TRAJECTORY_TYPE==PARABOLA:
            x = np.linspace(0.0, 1.5 , 20)
            y = x**2
            return list(zip(x, y))
        # the return should be a list of trajectory points: [ [x1,y1], ..., [xn,yn]]
        

