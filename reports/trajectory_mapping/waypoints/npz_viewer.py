import numpy as np

data = np.load("waypoints/folder_lm4_b/waypoints.npz")
for key in data.files:
    print(key, data[key].shape, data[key].dtype)
