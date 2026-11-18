import numpy as np
p_t = np.array([1.0, 0.0, 0.0])
offset = 0.1
# R_t = np.eye(3)  # Identity matrix for rotation
R_t = np.array([[1.0, 0.0, 0.0],
                [0.0,  -1.0, 0.0],
                [0.0,  0.0, -1.0]])  # Example rotation matrix
ans = p_t + np.array([0.0, 0.0, -offset]) * R_t[:, 2]
print(f"p_t: {p_t}, offset: {offset}, R_t[:, 2]: {R_t[:, ]}, ans: {ans}")