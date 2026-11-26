

import numpy as np



# TODO Part 3: Comment the code explaining each part
class kalman_filter:
    
    # TODO Part 3: Initialize the covariances and the states    
    def __init__(self, P,Q,R, x, dt):
        
        self.P= np.array(P)
        self.Q= np.array(Q)
        self.R= np.array(R)
        self.x= np.array(x)
        self.dt = dt
        
    # TODO Part 3: Replace the matrices with Jacobians where needed        
    def predict(self):

        self.A = self.jacobian_A()

        # this is the predicted state (gaussian mean); \bar{bel}
        self.motion_model()

        #this is the predicted state (gaussian covariance) \bar{bel}
        self.P= np.dot( np.dot(self.A, self.P), self.A.T) + self.Q

    # TODO Part 3: Calculate the Kalman gain and correct your estimates
    def update(self, z):

        self.C = self.jacobian_H()
        
        kalman_gain= np.dot(np.dot(self.P, self.C.T), np.linalg.inv(np.dot(np.dot(self.C, self.P), self.C.T) + self.R))

        # this is the updated belief (gaussian mean); bel
        self.x= self.x + np.dot(kalman_gain, z - self.measurement_model())

        # this is the updated belief (gaussian covariance); bel
        self.P= self.P - np.dot(np.dot(kalman_gain, self.C), self.P)
        
    
    # TODO Part 3: Implement here the measurement model
    def measurement_model(self):
        x, y, th, w, v, vdot = self.x
        return np.array([
            v, # v
            w, # w
            vdot, # ax
            v*w, # ay
        ])
        
    # TODO Part 3: Impelment the motion model (state-transition matrice)
    def motion_model(self):
        
        x, y, th, w, v, vdot = self.x
        dt = self.dt
        
        self.x = np.array([
            x + v * np.cos(th) * dt,
            y + v * np.sin(th) * dt,
            th + w * dt,
            w, 
            v  + vdot*dt,
            vdot,
        ])
        


    
    def jacobian_A(self):
        x, y, th, w, v, vdot = self.x
        dt = self.dt

        # each row is the partial derivative of each element of A wrt. x, y, th, w, v, vdot
        # A is the motion model transition matrix
        return np.array([
            #x, y,               th, w,             v, vdot
            [1, 0,           -v*np.sin(th)*dt, 0,   np.cos(th)*dt,  0],
            [0, 1,            v*np.cos(th)*dt , 0,   np.sin(th)*dt,  0],
            [0, 0,                1, dt,           0,  0],
            [0, 0,                0, 1,            0,  0],
            [0, 0,                0, 0,            1,  dt],
            [0, 0,                0, 0,            0,  1 ]
        ])
    
    
    # TODO Part 3: Implement here the jacobian of the H matrix (measurements)    
    def jacobian_H(self):
        x, y, th, w, v, vdot=self.x

        # each row is the partial derivative of each element of H wrt. x, y, th, w, v, vdot
        # H is the measurement model transition matrix
        return np.array([
            #x, y,th, w, v,vdot
            [0,0,0  , 0, 1, 0], # v
            [0,0,0  , 1, 0, 0], # w
            [0,0,0  , 0, 0, 1], # ax
            [0,0,0  , v, w, 0], # ay
        ])
        
    # TODO Part 3: return the states here    
    def get_states(self):
        return self.x
