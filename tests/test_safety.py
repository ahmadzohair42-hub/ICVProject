"""Automated tests for safety interlocks, watchdogs, and simulation mode isolation."""

import pytest

from icv_teleop.input_processing import ProcessedInput
from icv_teleop.safety import (
    SafetyConfig,
    SafetyManager,
    SafetyState,
    validate_publish_target,
)
from icv_teleop.vehicle_control import VehicleController
from simulation.simulation_controller import SimulationController


def test_zero_velocity_on_startup():
    safety = SafetyManager(SafetyConfig(), operating_mode="simulation")
    ctrl = VehicleController()

    decision = safety.evaluate(now=10.0, hw_deadman=False)
    cmd = ctrl.compute_command(ProcessedInput(steering=0.8, throttle=1.0, valid=True), decision, dt=0.1)

    assert not decision.motion_allowed
    assert decision.state in (SafetyState.DISCONNECTED_LATCHED, SafetyState.SAFE_IDLE)
    assert cmd.linear_x == 0.0
    assert cmd.angular_z == 0.0


def test_emergency_stop_latch_and_deliberate_reset():
    safety = SafetyManager(SafetyConfig(), operating_mode="simulation")
    safety.on_controller_connection(True)
    safety.set_teleop_enabled(True)
    safety.record_input(timestamp=10.0, hw_deadman=True)

    assert safety.evaluate(now=10.05, hw_deadman=True).motion_allowed is True

    # Trigger E-stop
    safety.trigger_estop("Test E-stop")
    dec = safety.evaluate(now=10.06, hw_deadman=True)
    assert dec.motion_allowed is False
    assert dec.state == SafetyState.ESTOP_LATCHED

    # Unconfirmed reset fails
    assert safety.reset_estop(confirm=False) is False
    assert safety.evaluate(now=10.07, hw_deadman=True).motion_allowed is False

    # Deliberate reset succeeds, but dead-man was cleared so operator must re-engage dead-man
    assert safety.reset_estop(confirm=True) is True
    assert safety.evaluate(now=10.08, hw_deadman=False).motion_allowed is False
    assert safety.evaluate(now=10.08, hw_deadman=True).motion_allowed is True


def test_controller_disconnection_does_not_auto_resume():
    safety = SafetyManager(SafetyConfig(), operating_mode="simulation")
    safety.on_controller_connection(True)
    safety.set_teleop_enabled(True)
    safety.record_input(timestamp=1.0, hw_deadman=True)
    assert safety.evaluate(now=1.05, hw_deadman=True).motion_allowed is True

    # Controller disconnects
    safety.on_controller_connection(False)
    dec_disc = safety.evaluate(now=1.06, hw_deadman=True)
    assert dec_disc.motion_allowed is False
    assert dec_disc.state == SafetyState.DISCONNECTED_LATCHED

    # Reconnects -> MUST NOT auto-resume without deliberate acknowledge_reconnect()
    safety.on_controller_connection(True)
    safety.record_input(timestamp=1.10, hw_deadman=True)
    dec_reconn = safety.evaluate(now=1.11, hw_deadman=True)
    assert dec_reconn.motion_allowed is False
    assert dec_reconn.disconnect_latched is True

    assert safety.acknowledge_reconnect() is True
    assert safety.evaluate(now=1.12, hw_deadman=True).motion_allowed is True


def test_stale_input_timeout():
    cfg = SafetyConfig(input_timeout_sec=0.2)
    safety = SafetyManager(cfg, operating_mode="simulation")
    safety.on_controller_connection(True)
    safety.set_teleop_enabled(True)
    safety.record_input(timestamp=5.0, hw_deadman=True)

    assert safety.evaluate(now=5.10, hw_deadman=True).motion_allowed is True

    stale = safety.evaluate(now=5.30, hw_deadman=True)
    assert stale.motion_allowed is False
    assert stale.timed_out is True
    assert stale.state == SafetyState.TIMEOUT_LATCHED


def test_simulation_mode_isolation():
    with pytest.raises(RuntimeError):
        validate_publish_target("simulation", "/cmd_vel", "/cmd_vel")

    # Simulation controller defaults to isolated /sim/cmd_vel and produces valid commands
    sim = SimulationController(scenario="slalom")
    tel_idle = sim.step(now=1.0)
    assert tel_idle.operating_mode == "simulation"
    assert tel_idle.sim_topic == "/sim/cmd_vel"
    assert tel_idle.robot_connected is False
    assert tel_idle.command.linear_x == 0.0

    sim.start()
    tel_active = sim.step(now=1.1)
    assert tel_active.safety.motion_allowed is True
    assert tel_active.command.linear_x > 0.0
