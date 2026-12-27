# Mosquitto broker (deploy/mosquitto)

This folder holds the broker configuration for the ZVEZDA message bus. The broker must reject
anonymous clients and give each node its own credentials and topic ACL (ZV-SEC-001).

Files:
- `mosquitto.conf`: listener on 127.0.0.1:1883, anonymous access off, password and ACL file paths.
- `acl`: template ACL. Nodes publish only under `zvezda/<node>/#`; the `tc` user publishes `zvezda/cmd/#`.
- `passwd`: NOT in git (see `.gitignore`). You create it on your machine.

## Creating passwords

Run these from the repository root. You need the `mosquitto_passwd` tool
(from the `mosquitto-clients` package on Debian/Ubuntu, or the broker's own package on macOS).

```sh
# First user: -c creates the file. Enter a password when prompted.
mosquitto_passwd -c deploy/mosquitto/passwd tc

# Further users: no -c, so the file is kept.
mosquitto_passwd deploy/mosquitto/passwd esp32_thermal
```

Usernames must match the node names used in `acl`. Use a different password for every node.
Do not put passwords in the repository, in issues, or in `docker-compose.yml`.

Inside Docker, the compose file mounts this folder at `/mosquitto/config`.
