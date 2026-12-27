#!/bin/sh
# Regenerate firmware/lib/zv_proto from proto/zvezda.proto + proto/zvezda.options.
# Needs: grpcio-tools (protoc) and the nanopb 0.4.9x generator, e.g.
#   pio pkg install -g -l "nanopb/Nanopb@0.4.93"
# The runtime vendored in firmware/lib/nanopb must be the same version.
set -eu
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
NANOPB=${NANOPB_DIR:-$HOME/.platformio/lib/Nanopb}
OUT=$ROOT/firmware/lib/zv_proto/src
INC=$(python3 -c 'import os, grpc_tools; print(os.path.join(os.path.dirname(grpc_tools.__file__), "_proto"))')
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
python3 -m grpc_tools.protoc -I"$ROOT/proto" -I"$INC" --include_imports \
    --descriptor_set_out="$TMP/all.pb" zvezda.proto
mkdir -p "$OUT"
# struct.proto is only needed for the Event.data descriptor; all its members are callbacks.
python3 -m grpc_tools.protoc -I"$INC" --descriptor_set_out="$TMP/struct.pb" google/protobuf/struct.proto
gen() { python3 "$NANOPB/generator/nanopb_generator.py" -q -D "$OUT" "$@"; }
gen -s type:FT_CALLBACK "$TMP/struct.pb"
gen -f "$ROOT/proto/zvezda.options" -I "$TMP" "$TMP/all.pb"
