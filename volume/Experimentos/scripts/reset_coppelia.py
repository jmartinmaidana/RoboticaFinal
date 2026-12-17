#!/usr/bin/env python3
"""Reinicia la escena de CoppeliaSim mediante la API remota ZMQ."""

import argparse
import sys
import time
from pathlib import Path


DEFAULT_ZMQ = (
    "/opt/CoppeliaSim_Edu_V4_7_0_rev2_Ubuntu20_04/"
    "programming/zmqRemoteApi/clients/python/src"
)
DEFAULT_SCENE = (
    "/root/ros2_ws/src/robotica/ArchivosCoppeliaRviz/omni_ekf.ttt"
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=23000)
    parser.add_argument("--scene", default=DEFAULT_SCENE)
    parser.add_argument("--zmq-python", default=DEFAULT_ZMQ)
    parser.add_argument("--stop-only", action="store_true")
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    scene = Path(args.scene)
    if not args.stop_only and not scene.exists():
        raise SystemExit(f"No existe la escena: {scene}")

    sys.path.insert(0, args.zmq_python)
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient

    client = RemoteAPIClient(host=args.host, port=args.port)
    sim = client.require("sim")
    sim.stopSimulation()

    stop_deadline = time.monotonic() + args.timeout
    while sim.getSimulationState() != 0:
        if time.monotonic() >= stop_deadline:
            raise SystemExit("La simulación no se detuvo a tiempo.")
        time.sleep(0.1)

    if args.stop_only:
        print("CoppeliaSim detenido.")
        return

    sim.loadScene(str(scene))
    sim.startSimulation()

    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        if sim.getSimulationTime() > 0.0:
            print(
                f"Escena reiniciada: {scene.name}, "
                f"t={sim.getSimulationTime():.2f} s."
            )
            return
        time.sleep(0.2)

    raise SystemExit("La simulación no comenzó a avanzar.")


if __name__ == "__main__":
    main()
