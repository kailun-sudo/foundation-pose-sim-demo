import time

import pybullet as p
import pybullet_data


DEFAULT_TIME_STEP = 1.0 / 240.0


class SimulationEnv:
    """Minimal PyBullet environment wrapper."""

    def __init__(self, use_gui: bool = True, time_step: float = DEFAULT_TIME_STEP):
        self.use_gui = use_gui
        self.time_step = time_step
        self.client_id = self._connect()
        self._setup_world()

    def _connect(self) -> int:
        connection_mode = p.GUI if self.use_gui else p.DIRECT
        client_id = p.connect(connection_mode)
        if client_id < 0:
            raise RuntimeError("Failed to connect to PyBullet.")
        return client_id

    def _setup_world(self) -> None:
        p.resetSimulation(physicsClientId=self.client_id)
        p.setAdditionalSearchPath(
            pybullet_data.getDataPath(),
            physicsClientId=self.client_id,
        )
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=self.client_id)
        p.setTimeStep(self.time_step, physicsClientId=self.client_id)
        p.loadURDF("plane.urdf", physicsClientId=self.client_id)

        if self.use_gui:
            p.configureDebugVisualizer(
                p.COV_ENABLE_GUI,
                0,
                physicsClientId=self.client_id,
            )

    def step(self, sleep: bool = False) -> None:
        p.stepSimulation(physicsClientId=self.client_id)
        if sleep and self.use_gui:
            time.sleep(self.time_step)

    def disconnect(self) -> None:
        if p.isConnected(self.client_id):
            p.disconnect(self.client_id)
