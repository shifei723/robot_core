"""Known sensor intrinsics/extrinsics, independent of simulation geometry or pose."""
import numpy as np
WIDTH, HEIGHT, FX = 320, 200, 228.
CX, CY, BASELINE = (WIDTH-1)/2, (HEIGHT-1)/2, .095
R_BC = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
LEFT = np.array([.096, BASELINE/2, .290])
RIGHT = np.array([.096, -BASELINE/2, .290])
