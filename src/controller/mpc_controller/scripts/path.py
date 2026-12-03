import numpy as np

p0 = np.array([0.0, 0.0])                       # start point
theta = 0.0                                      # direction: along x
t = np.array([np.cos(theta), np.sin(theta)])    # tangent
n = np.array([-np.sin(theta), np.cos(theta)])   # normal
v_ref = 0.4                                      # constant speed reference, m/s



