"""Convenience CLI entrypoint re-exporting icv_teleop.simulation.simulation_controller."""

from icv_teleop.simulation.simulation_controller import (  # noqa: F401
    SimulationController,
    SimulationTelemetry,
    main,
)

if __name__ == "__main__":
    raise SystemExit(main())
