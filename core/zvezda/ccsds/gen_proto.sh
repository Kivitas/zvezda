#!/bin/sh
# Regenerate pb/zvezda_pb2.py from proto/zvezda.proto (needs only the grpcio-tools package).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
proto_dir="$here/../../../proto"
python3 -m grpc_tools.protoc -I "$proto_dir" --python_out="$here/pb" "$proto_dir/zvezda.proto"
