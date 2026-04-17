from typing import Sequence

import pybullet as p


TABLE_URDF = "table/table.urdf"
CUBE_URDF = "cube_small.urdf"


class SceneObjects:
    """Load objects needed by the demo scene."""

    def __init__(self, client_id: int):
        self.client_id = client_id

    def load_table(
        self,
        position: Sequence[float] = (0.62, 0.0, -0.65),
        orientation: Sequence[float] = (0.0, 0.0, 0.0, 1.0),
        scaling: float = 1.0,
    ) -> int:
        table_id = p.loadURDF(
            TABLE_URDF,
            basePosition=position,
            baseOrientation=orientation,
            useFixedBase=True,
            globalScaling=scaling,
            physicsClientId=self.client_id,
        )
        p.changeDynamics(
            table_id,
            -1,
            lateralFriction=1.2,
            spinningFriction=0.001,
            rollingFriction=0.001,
            physicsClientId=self.client_id,
        )
        return table_id

    def load_cube(
        self,
        position: Sequence[float] = (0.62, 0.0, 0.03),
        quaternion: Sequence[float] | None = None,
        euler: Sequence[float] | None = None,
        fixed_base: bool = False,
    ) -> int:
        if quaternion is None and euler is None:
            quaternion = (0.0, 0.0, 0.0, 1.0)
        if quaternion is None and euler is not None:
            quaternion = p.getQuaternionFromEuler(euler)

        cube_id = p.loadURDF(
            CUBE_URDF,
            basePosition=position,
            baseOrientation=quaternion,
            useFixedBase=fixed_base,
            physicsClientId=self.client_id,
        )
        p.changeDynamics(
            cube_id,
            -1,
            mass=0.08,
            lateralFriction=1.0,
            spinningFriction=0.001,
            rollingFriction=0.001,
            restitution=0.0,
            physicsClientId=self.client_id,
        )
        return cube_id
