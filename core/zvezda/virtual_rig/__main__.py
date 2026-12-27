"""``python -m zvezda.virtual_rig --broker localhost:1883 --node node1 --seed 1 --speed 1``."""
from __future__ import annotations

import argparse
import logging
import signal
import threading

from .model import DEFAULT_CONFIG, load_config
from .node import VirtualRig

log = logging.getLogger("zvezda.virtual_rig")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m zvezda.virtual_rig", description=__doc__)
    ap.add_argument("--broker", help="host[:port] (default: from the config)")
    ap.add_argument("--ca", help="CA certificate file; enables TLS")
    ap.add_argument("--node", help="node id (default: from the config)")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--speed", type=float, default=1.0, help="must match ZVEZDA_SPEED of the API")
    ap.add_argument("--arm", choices=("on", "off"), help="ARM switch position")
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    cfg = load_config(args.config)
    if args.node:
        cfg["node"] = args.node
    if args.broker:
        host, _, port = args.broker.rpartition(":") if ":" in args.broker else (args.broker, "", "1883")
        cfg["broker"] = {**cfg["broker"], "host": host, "port": int(port)}
    if args.ca:
        cfg["broker"] = {**cfg["broker"], "ca_certs": args.ca}
    if args.arm:
        cfg["arm_switch"] = args.arm == "on"
    rig = VirtualRig(cfg, seed=args.seed, speed=args.speed)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *a: stop.set())
    if not rig.start():
        log.warning("not connected to the broker yet; retrying in the background")
    log.info("virtual rig %s running at speed %g", rig.node, args.speed)
    stop.wait()
    rig.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
