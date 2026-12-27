# ADR 0001: MQTT for transport between nodes and host

Status: Accepted

## Context
ESP32 remote terminals and the host need a publish/subscribe link over Wi-Fi and USB.
The broker must enforce authentication and per-node topic ACLs (ZV-SEC-001).

## Decision
Use MQTT with Mosquitto as the broker. Topics follow `zvezda/<node>/#` for telemetry and
`zvezda/cmd/#` for telecommands. Anonymous access is off; each node has its own credentials.

## Consequences
- Mature clients exist for ESP32 (ESP-IDF / PlatformIO), Python (paho-mqtt) and browsers.
- The broker is one more process to run; docker-compose and deploy/mosquitto cover it.
- ZeroMQ was considered: lighter, but no built-in authentication and ACL model comparable
  to Mosquitto's, so the security requirement would need custom code.
- Onboard safety does not depend on MQTT (see ADR 0006).
