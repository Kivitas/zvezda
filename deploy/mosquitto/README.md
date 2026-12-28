# Mosquitto broker (deploy/mosquitto)

This folder holds the broker configuration for the ZVEZDA message bus. The broker must reject
anonymous clients and give each node its own credentials and topic ACL (`ZV-SEC-001`; see
[docs/hil.md](../../docs/hil.md)).

Files:
- [`mosquitto.conf`](mosquitto.conf): listener on `127.0.0.1:1883`, `allow_anonymous false`, password and ACL file paths, `persistence false`, `set_tcp_nodelay true`.
- [`acl`](acl): topic ACL matching [docs/hil.md](../../docs/hil.md):
  - Node users (`username = <node id>`, e.g. `node1`): may `write` only `zvezda/%u/tm`, `zvezda/%u/sync`, and `zvezda/%u/tc_ack`, and `read` only `zvezda/%u/tc`.
  - `user ground`: reads `zvezda/+/tm`, `zvezda/+/sync`, and `zvezda/+/tc_ack`, and is the **sole publisher** (`write`) of `zvezda/+/tc`.
- `passwd`: NOT in git (see [`.gitignore`](../../.gitignore)). You create it on your machine.

## Creating passwords

Run these from the repository root. You need the `mosquitto_passwd` tool
(from the `mosquitto-clients` package on Debian/Ubuntu, or the broker's own package on macOS).

```sh
# First user (ground segment): -c creates the file. Enter a password when prompted.
mosquitto_passwd -c deploy/mosquitto/passwd ground

# Further users (one per node, username = node id, e.g. node1): no -c, so the file is kept.
mosquitto_passwd deploy/mosquitto/passwd node1
```

Usernames must match `ground` or the node IDs used with `acl` (e.g. `node1`, matching `ZVEZDA_NODE`).
Use a different password for every user. Do not put passwords in the repository, in issues, or in
[`docker-compose.yml`](../../docker-compose.yml).

Inside Docker, [`docker-compose.yml`](../../docker-compose.yml) mounts this folder at `/mosquitto/config`.

