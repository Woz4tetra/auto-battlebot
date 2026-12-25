#!/bin/bash

set -euo pipefail

usage() {
    cat <<'EOF'
gen_proto.sh: regenerate the committed Python and TypeScript code for proto/.

Writes auto_battlebot/msg/**/*_pb2.py(i) with protoc and web/src/generated/msg/**/*_pb.ts with
protoc-gen-es, then formats the TypeScript with prettier. hello.proto is skipped: only the
firmware tests read it.

Options:
  --check    Change nothing; exit 1 when the committed files differ from a fresh generation.

Needs /opt/protobuf-<.protobuf-version>/bin/protoc and web/node_modules. Exits 3 when either is
missing.
EOF
}

CHECK=false
for arg in "$@"; do
    case "$arg" in
        --check) CHECK=true ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $arg (try --help)" >&2
            exit 2
            ;;
    esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
PROTO_DIR="$PROJECT_ROOT/proto"
PY_DIR="$PROJECT_ROOT/auto_battlebot/msg"
TS_DIR="$PROJECT_ROOT/web/src/generated/msg"
WEB_DIR="$PROJECT_ROOT/web"

PROTOBUF_VERSION=$(tr -d '[:space:]' <"$PROJECT_ROOT/.protobuf-version")
PROTOC="/opt/protobuf-$PROTOBUF_VERSION/bin/protoc"
PROTOC_GEN_ES="$WEB_DIR/node_modules/.bin/protoc-gen-es"
PRETTIER="$WEB_DIR/node_modules/.bin/prettier"

if [ ! -x "$PROTOC" ]; then
    echo "no $PROTOC; run install/install_protobuf.sh" >&2
    exit 3
fi
if [ ! -x "$PROTOC_GEN_ES" ] || [ ! -x "$PRETTIER" ]; then
    echo "no web/node_modules; run scripts/build_web.sh" >&2
    exit 3
fi

mapfile -t PROTOS < <(cd "$PROTO_DIR" && find auto_battlebot -name '*.proto' ! -name hello.proto | sort)

OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
mkdir -p "$OUT/py" "$OUT/ts"

if [ ${#PROTOS[@]} -gt 0 ]; then
    (cd "$PROTO_DIR" && "$PROTOC" -I. \
        --python_out="$OUT/py" --pyi_out="$OUT/py" \
        --plugin=protoc-gen-es="$PROTOC_GEN_ES" --es_out="$OUT/ts" --es_opt=target=ts \
        "${PROTOS[@]}")
    mapfile -t TS_FILES < <(find "$OUT/ts" -name '*_pb.ts')
    (cd "$WEB_DIR" && "$PRETTIER" --write --log-level warn --config .prettierrc "${TS_FILES[@]}")
fi

generated_py() { (cd "$1" && find . \( -name '*_pb2.py' -o -name '*_pb2.pyi' \) | sort); }
generated_ts() { (cd "$1" && find . -name '*_pb.ts' | sort); }

FRESH_PY="$OUT/py/auto_battlebot/msg"
FRESH_TS="$OUT/ts/auto_battlebot/msg"
COMMITTED_TS="$TS_DIR/auto_battlebot/msg"
mkdir -p "$FRESH_PY" "$FRESH_TS"

same_tree() {
    local fresh=$1 committed=$2 lister=$3 f
    [ "$($lister "$fresh")" = "$([ -d "$committed" ] && $lister "$committed")" ] || return 1
    while read -r f; do
        cmp -s "$fresh/$f" "$committed/$f" || return 1
    done < <($lister "$fresh")
}

if [ "$CHECK" = true ]; then
    if same_tree "$FRESH_PY" "$PY_DIR" generated_py && same_tree "$FRESH_TS" "$COMMITTED_TS" generated_ts; then
        exit 0
    fi
    echo "generated protobuf code is stale; run scripts/gen_proto.sh" >&2
    exit 1
fi

mkdir -p "$PY_DIR" "$COMMITTED_TS"
find "$PY_DIR" \( -name '*_pb2.py' -o -name '*_pb2.pyi' \) -delete
find "$TS_DIR" -name '*_pb.ts' -delete
(cd "$FRESH_PY" && find . \( -name '*_pb2.py' -o -name '*_pb2.pyi' \) -exec cp --parents {} "$PY_DIR" \;)
(cd "$FRESH_TS" && find . -name '*_pb.ts' -exec cp --parents {} "$COMMITTED_TS" \;)
