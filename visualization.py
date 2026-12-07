import numpy as np
import mujoco
# connects0 the trajectory with position points
def draw_trajectory(scene, positions, color):
# iterates the trajectory positions
    for i in range(len(positions) - 1):
# prevents exceeding the maximum number of visual objects
        if scene.ngeom >= scene.maxgeom:
            break
# defines the starting coordinates of the line the Z coords the line above the plane
        p1 = np.array([
            positions[i][0],
            positions[i][1],
            0.06
        ])
# defines the ending coordinates of the line
        p2 = np.array([
            positions[i + 1][0],
            positions[i + 1][1],
            0.06
        ])
# selects the next available geometry in the scene
        geom = scene.geoms[scene.ngeom]
# initializes the geometry and its color
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_LINE,
            np.zeros(3),
            np.zeros(3),
            np.eye(3).flatten(),
            np.array(color, dtype=np.float32)
        )
# connects the two positions using a line
# the value 3.0 represents the line width in pixels
        mujoco.mjv_connector(
            geom,
            mujoco.mjtGeom.mjGEOM_LINE,
            3.0,
            p1,
            p2
        )
# increases the number of visual geometries
        scene.ngeom += 1
