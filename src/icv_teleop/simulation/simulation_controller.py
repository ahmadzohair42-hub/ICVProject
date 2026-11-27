"""Standalone and ROS-compatible simulation controller strictly isolated from /cmd_vel."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import time
from typing import Any, Dict, Optional

from icv_teleop.config_loader import load_yaml_config
from icv_teleop.input_processing import InputProcessor, ProcessedInput
from icv_teleop.safety import SafetyConfig, SafetyDecision, SafetyManager, validate_publish_target
from icv_teleop.vehicle_control import DriveMode, VehicleController, VelocityCommand

from .simulated_wheel import SimulatedWheel


@dataclass
class SimulationTelemetry:
    """Snapshot of all signals for the dashboard or CLI monitor."""

    operating_mode: str
    drive_mode: str
    scenario: str
    g923_connected: bool
    robot_connected: bool
    ros2_connected: bool
    processed_input: ProcessedInput
    safety: SafetyDecision
    command: VelocityCommand
    sim_topic: str


class SimulationController:
    """Executes the full teleop pipeline in isolated simulation mode."""

    def __init__(
        self,
        g923_cfg: Optional[Dict[str, Any]] = None,
        robot_cfg: Optional[Dict[str, Any]] = None,
        safety_cfg: Optional[Dict[str, Any]] = None,
        scenario: str = "slalom",
    ) -> None:
        self.g923_cfg = g923_cfg or load_yaml_config("g923_config.yaml")
        self.robot_cfg = robot_cfg or load_yaml_config("robot_config.yaml")
        self.safety_cfg = safety_cfg or load_yaml_config("safety_config.yaml")

        self.operating_mode = "simulation"
        topics = self.robot_cfg.get("robot", {}).get("topics", {})
        self.real_topic = str(topics.get("cmd_vel_real", "/cmd_vel"))
        self.sim_topic = str(topics.get("cmd_vel_sim", "/sim/cmd_vel"))
        validate_publish_target(self.operating_mode, self.sim_topic, self.real_topic)

        self.processor = InputProcessor.from_config(self.g923_cfg)
        self.wheel = SimulatedWheel(self.processor, scenario=scenario)
        self.safety = SafetyManager(
            config=SafetyConfig.from_dict(self.safety_cfg),
            operating_mode=self.operating_mode,
            require_calibration_for_real_robot=False,
            calibrated=True,
        )
        self.safety.on_controller_connection(True)
        self.controller = VehicleController.from_config(self.robot_cfg)

        self._start_time = time.monotonic()
        self._last_step_time = self._start_time
        self.teleop_running = False

    def start(self) -> None:
        self.teleop_running = True
        self.safety.set_teleop_enabled(True)

    def stop(self) -> None:
        self.teleop_running = False
        self.safety.set_teleop_enabled(False)
        self.controller.reset()

    def set_drive_mode(self, mode_name: str) -> None:
        mode = DriveMode.ACKERMANN if mode_name.lower() == "ackermann" else DriveMode.DIFFERENTIAL
        self.controller.drive_mode = mode

    def step(self, now: Optional[float] = None) -> SimulationTelemetry:
        """Advance one simulation control cycle."""
        current = time.monotonic() if now is None else now
        dt = max(0.001, current - self._last_step_time)
        self._last_step_time = current
        elapsed = current - self._start_time

        raw = self.wheel.sample(elapsed)
        processed = self.processor.process_raw_axes(raw.axes, raw.buttons)

        if processed.estop_pressed:
            self.safety.trigger_estop("Simulated hardware E-stop button pressed")

        self.safety.record_input(timestamp=current, hw_deadman=processed.deadman_pressed)
        decision = self.safety.evaluate(
            now=current,
            hw_deadman=processed.deadman_pressed,
            input_valid=processed.valid,
        )
        cmd = self.controller.compute_command(processed, decision, dt=dt)

        return SimulationTelemetry(
            operating_mode=self.operating_mode,
            drive_mode=self.controller.drive_mode.value,
            scenario=self.wheel.scenario,
            g923_connected=True,
            robot_connected=False,
            ros2_connected=False,
            processed_input=processed,
            safety=decision,
            command=cmd,
            sim_topic=self.sim_topic,
        )


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Standalone G923 + Limo Pro Simulation Runner")
    parser.add_argument(
        "--scenario",
        default="slalom",
        choices=["manual", "slalom", "figure8", "accelerate_brake", "estop_test"],
    )
    parser.add_argument("--duration", type=float, default=5.0, help="Run duration in seconds (0=forever)")
    args = parser.parse_args(argv)

    sim = SimulationController(scenario=args.scenario)
    sim.start()
    print(
        f"Running isolated simulation ({args.scenario}) -> target={sim.sim_topic} "
        f"(real topic {sim.real_topic} blocked)"
    )
    start = time.monotonic()
    try:
        while args.duration <= 0.0 or (time.monotonic() - start) < args.duration:
            tel = sim.step()
            print(
                f"steer={tel.processed_input.steering:+.2f} "
                f"throt={tel.processed_input.throttle:.2f} "
                f"brake={tel.processed_input.brake:.2f} | "
                f"state={tel.safety.state.value:<16} | "
                f"v={tel.command.linear_x:+.3f} m/s w={tel.command.angular_z:+.3f}"
            )
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        sim.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
