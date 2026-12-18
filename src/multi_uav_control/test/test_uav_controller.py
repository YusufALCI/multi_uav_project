from multi_uav_control.autopilot.control_backend import ControlBackend
from multi_uav_control.autopilot.operation_result import OperationResult
from multi_uav_control.uav_controller import UAVController, UAVStatus


class _DummyLogger:
    def info(self, _msg):
        pass

    def warning(self, _msg):
        pass

    def error(self, _msg):
        pass


class _DummyNode:
    def __init__(self):
        self._logger = _DummyLogger()
        self.timers = []

    def get_logger(self):
        return self._logger

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return (period, callback)


class _FakeBackend(ControlBackend):
    def __init__(self):
        self.setpoints = []
        self.modes = []
        self.land_calls = 0
        self.should_succeed = True

    def arm(self, on_complete):
        on_complete(OperationResult(self.should_succeed, 'arm'))
        return self.should_succeed

    def disarm(self, on_complete):
        on_complete(OperationResult(self.should_succeed, 'disarm'))
        return self.should_succeed

    def takeoff(self, altitude, on_complete):
        on_complete(OperationResult(self.should_succeed, f'takeoff {altitude}'))
        return self.should_succeed

    def land(self, on_complete):
        self.land_calls += 1
        on_complete(OperationResult(self.should_succeed, 'land'))
        return self.should_succeed

    def set_mode(self, mode, on_complete):
        self.modes.append(mode)
        on_complete(OperationResult(self.should_succeed, f'mode {mode}'))
        return self.should_succeed

    def send_position_setpoint(self, x, y, z, yaw=None, frame_id='map'):
        self.setpoints.append((x, y, z, yaw, frame_id))
        return True


def test_error_state_is_preserved_until_reset():
    node = _DummyNode()
    backend = _FakeBackend()
    backend.should_succeed = False
    controller = UAVController(node, backend)

    controller.update_telemetry(True, False, 'STABILIZE', 0.0)
    res = controller.request_arm(True)
    assert not res.success
    assert controller.status == UAVStatus.ERROR

    # Subsequent telemetry must NOT silently overwrite ERROR
    controller.update_telemetry(True, False, 'STABILIZE', 0.0)
    assert controller.status == UAVStatus.ERROR

    # Explicit reset clears ERROR back to STANDBY
    reset_res = controller.reset_error()
    assert reset_res.success
    assert controller.status == UAVStatus.STANDBY


def test_landed_state_persists_while_armed_on_ground():
    node = _DummyNode()
    backend = _FakeBackend()
    controller = UAVController(node, backend)

    controller.update_telemetry(True, True, 'GUIDED', 5.0)
    assert controller.status == UAVStatus.FLYING

    land_res = controller.request_land(emergency=False)
    assert land_res.success
    assert controller.status == UAVStatus.LANDING

    controller.update_telemetry(True, True, 'LAND', 0.1)
    assert controller.status == UAVStatus.LANDED

    # Next telemetry tick while still armed on ground keeps LANDED
    controller.update_telemetry(True, True, 'LAND', 0.1)
    assert controller.status == UAVStatus.LANDED

    # Disarming transitions to STANDBY
    controller.update_telemetry(True, False, 'LAND', 0.1)
    assert controller.status == UAVStatus.STANDBY


def test_navigation_setpoint_arbitration_and_emergency_rtl():
    node = _DummyNode()
    backend = _FakeBackend()
    controller = UAVController(node, backend)

    # Blocked when on ground
    controller.update_telemetry(True, True, 'GUIDED', 0.0)
    assert not controller.send_navigation_setpoint(1.0, 2.0, 5.0).success
    assert len(backend.setpoints) == 0

    # Allowed when FLYING in GUIDED mode
    controller.update_telemetry(True, True, 'GUIDED', 5.0)
    assert controller.status == UAVStatus.FLYING
    assert controller.send_navigation_setpoint(10.0, 5.0, 5.0).success
    assert len(backend.setpoints) == 1

    # Emergency RTL blocks all navigation setpoints immediately
    rtl_res = controller.request_rtl(emergency=True)
    assert rtl_res.success
    assert controller.status == UAVStatus.RTL
    assert controller.emergency_active is True
    assert backend.modes[-1] == 'RTL'

    blocked = controller.send_navigation_setpoint(10.0, 5.0, 5.0)
    assert not blocked.success
    assert len(backend.setpoints) == 1

    # Touchdown completes RTL and clears emergency flag
    controller.update_telemetry(True, False, 'RTL', 0.1)
    assert controller.status == UAVStatus.LANDED
    assert controller.emergency_active is False


def test_arm_retries_automatically_from_error_state():
    node = _DummyNode()
    backend = _FakeBackend()
    backend.should_succeed = False
    controller = UAVController(node, backend)

    controller.update_telemetry(True, False, 'STABILIZE', 0.0)
    first = controller.request_arm(True)
    assert not first.success
    assert controller.status == UAVStatus.ERROR

    # Retrying ARM clears ERROR automatically and proceeds
    backend.should_succeed = True
    retry = controller.request_arm(True)
    assert retry.success
    assert controller.status == UAVStatus.ARMING

    # Once armed telemetry arrives, controller transitions to ARMED
    controller.update_telemetry(True, True, 'STABILIZE', 0.0)
    assert controller.status == UAVStatus.ARMED
