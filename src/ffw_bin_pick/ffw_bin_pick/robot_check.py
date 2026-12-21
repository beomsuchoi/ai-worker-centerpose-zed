"""Minimal pre-motion check: do not start before joint states for both arms have arrived.

Note: /ffw_follower/dxl_state torque_state reads false for every Dynamixel on this robot even
while the motors hold position (current is flowing), so it is NOT used to block motion. Only a
non-zero dxl_hw_state (hardware error code) is reported, as a warning.
"""
ARM_JOINTS = [f'arm_{s}_joint{i}' for s in 'lr' for i in range(1, 8)]
DXL_STATE_TOPIC = '/ffw_follower/dxl_state'

try:
    from dynamixel_interfaces.msg import DynamixelState
except ImportError:  # pragma: no cover
    DynamixelState = None


class RobotStateCheck:
    def __init__(self, node):
        self.dxl = None
        if DynamixelState is not None:
            node.create_subscription(DynamixelState, DXL_STATE_TOPIC, self._on_dxl, 10)

    def _on_dxl(self, msg):
        self.dxl = msg

    def problems(self, positions):
        """(blocking, warnings) for a name -> position dict."""
        blocking, warnings = [], []
        if any(positions.get(j) is None for j in ARM_JOINTS):
            blocking.append('no joint state for both arms yet')
        if self.dxl is not None:
            bad = [i for i, s in zip(self.dxl.id, self.dxl.dxl_hw_state) if s != 0]
            if bad:
                warnings.append(f'Dynamixel hardware error code on id {bad}')
        return blocking, warnings
