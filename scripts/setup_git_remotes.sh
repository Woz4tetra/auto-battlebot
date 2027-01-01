#!/bin/bash
set -euo pipefail

FORGEJO_SSH_HOST=100.97.149.90
FORGEJO_SSH_PORT=2222
FORGEJO_WEB=https://genericservername.tail291fd.ts.net/forgejo
FORGEJO_REPO=beb/auto-battlebot
ORIGIN_URL="forgejo:$FORGEJO_REPO.git"
FORGE_CLI_TOOL=git+ssh://forgejo/beb/forge-cli.git
FORGE_CLI_MARKETPLACE=git@forgejo:beb/forge-cli.git
GITHUB_URL=git@github.com:Woz4tetra/auto-battlebot.git

usage() {
    cat <<EOF
Usage: scripts/setup_git_remotes.sh --prefix <name> [--identity <key>] [--no-auth-check]

Set up a dev machine to push to Forgejo: origin at $ORIGIN_URL,
a fetch-only "github" remote (push URL DISABLED; forge branch push-github still
works), a "forgejo" host in ~/.ssh/config, branch_prefix in
~/.config/forge/forgejo.toml, core.hooksPath, the forge command, and its
Claude Code plugin. Safe to re-run.

  --prefix <name>    branch prefix for forge branch new, e.g. benw
  --identity <key>   private key registered on Forgejo (default ~/.ssh/id_ed25519,
                     generated when missing)
  --no-auth-check    skip the ssh login check and the forge install, which need Forgejo
EOF
}

PREFIX=""
IDENTITY="$HOME/.ssh/id_ed25519"
IDENTITY_GIVEN=false
AUTH_CHECK=true
while [ $# -gt 0 ]; do
    case "$1" in
        --prefix) PREFIX="${2:?--prefix needs a value}"; shift 2 ;;
        --prefix=*) PREFIX="${1#--prefix=}"; shift ;;
        --identity) IDENTITY="${2:?--identity needs a value}"; IDENTITY_GIVEN=true; shift 2 ;;
        --identity=*) IDENTITY="${1#--identity=}"; IDENTITY_GIVEN=true; shift ;;
        --no-auth-check) AUTH_CHECK=false; shift ;;
        -h | --help) usage; exit 0 ;;
        *) echo "Unknown option: $1 (try --help)" >&2; exit 2 ;;
    esac
done
PREFIX="${PREFIX%/}"
if [ -z "$PREFIX" ]; then
    echo "--prefix is required (try --help)" >&2
    exit 2
fi

ROOT="$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)"
SSH_CONFIG="$HOME/.ssh/config"
CONFIG_DIR="$HOME/.config/forge"
LEGACY_CONFIG_DIR="$HOME/.config/auto-battlebot"
FORGE_TOML="$CONFIG_DIR/forgejo.toml"
TOKEN_FILE="$CONFIG_DIR/forgejo_token"
TODO=()

ensure_identity() {
    if [ -f "$IDENTITY" ]; then
        return 0
    fi
    if $IDENTITY_GIVEN; then
        echo "No key at $IDENTITY" >&2
        exit 1
    fi
    mkdir -p "$(dirname "$IDENTITY")"
    chmod 700 "$(dirname "$IDENTITY")"
    ssh-keygen -q -t ed25519 -N "" -C "$(whoami)@$(hostname)" -f "$IDENTITY"
    echo "generated $IDENTITY"
}

ensure_ssh_host() {
    mkdir -p "$(dirname "$SSH_CONFIG")"
    touch "$SSH_CONFIG"
    chmod 600 "$SSH_CONFIG"
    if grep -qiE '^[[:space:]]*Host[[:space:]]+forgejo[[:space:]]*$' "$SSH_CONFIG"; then
        echo "ssh: Host forgejo already in $SSH_CONFIG, left as is"
        return 0
    fi
    {
        [ -s "$SSH_CONFIG" ] && echo
        echo "Host forgejo"
        echo "  HostName $FORGEJO_SSH_HOST"
        echo "  Port $FORGEJO_SSH_PORT"
        echo "  User git"
        echo "  IdentityFile $IDENTITY"
        echo "  IdentitiesOnly yes"
    } >>"$SSH_CONFIG"
    echo "ssh: added Host forgejo ($FORGEJO_SSH_HOST:$FORGEJO_SSH_PORT, $IDENTITY) to $SSH_CONFIG"
}

ensure_remotes() {
    if git -C "$ROOT" remote get-url origin >/dev/null 2>&1; then
        git -C "$ROOT" remote set-url origin "$ORIGIN_URL"
    else
        git -C "$ROOT" remote add origin "$ORIGIN_URL"
    fi
    git -C "$ROOT" config --unset-all remote.origin.pushurl || true
    if git -C "$ROOT" remote get-url github >/dev/null 2>&1; then
        git -C "$ROOT" remote set-url github "$GITHUB_URL"
    else
        git -C "$ROOT" remote add github "$GITHUB_URL"
    fi
    git -C "$ROOT" config --unset-all remote.github.pushurl || true
    git -C "$ROOT" remote set-url --push github DISABLED
    git -C "$ROOT" config core.hooksPath scripts/git-hooks
    echo "git: origin -> $ORIGIN_URL, github -> $GITHUB_URL (push DISABLED), hooks -> scripts/git-hooks"
}

copy_legacy_config() {
    local name
    for name in forgejo.toml forgejo_token; do
        if [ -f "$LEGACY_CONFIG_DIR/$name" ] && [ ! -e "$CONFIG_DIR/$name" ]; then
            cp -p "$LEGACY_CONFIG_DIR/$name" "$CONFIG_DIR/$name"
            echo "forge: copied $LEGACY_CONFIG_DIR/$name to $CONFIG_DIR"
        fi
    done
}

ensure_forge_config() {
    mkdir -p "$CONFIG_DIR"
    copy_legacy_config
    if [ ! -f "$FORGE_TOML" ]; then
        printf 'url = "%s"\nbranch_prefix = "%s"\n' "$FORGEJO_WEB" "$PREFIX" >"$FORGE_TOML"
        echo "forge: wrote $FORGE_TOML"
    elif grep -qE '^[[:space:]]*branch_prefix[[:space:]]*=' "$FORGE_TOML"; then
        sed -i -E "s|^[[:space:]]*branch_prefix[[:space:]]*=.*|branch_prefix = \"$PREFIX\"|" "$FORGE_TOML"
        echo "forge: branch_prefix = \"$PREFIX\" in $FORGE_TOML"
    else
        printf 'branch_prefix = "%s"\n' "$PREFIX" >>"$FORGE_TOML"
        echo "forge: added branch_prefix = \"$PREFIX\" to $FORGE_TOML"
    fi
    if [ ! -s "$TOKEN_FILE" ]; then
        TODO+=("Make a token with write:repository and write:issue at $FORGEJO_WEB/user/settings/applications and save it to $TOKEN_FILE (chmod 600).")
    fi
}

install_forge() {
    if ! command -v uv >/dev/null; then
        TODO+=("Install uv (https://docs.astral.sh/uv/), then re-run to install forge.")
    elif uv tool install --quiet --upgrade "$FORGE_CLI_TOOL"; then
        echo "forge: installed from $FORGE_CLI_TOOL"
    else
        TODO+=("uv could not install forge from $FORGE_CLI_TOOL.")
    fi
}

install_forge_plugin() {
    if ! command -v claude >/dev/null; then
        echo "claude: not installed, skipped the forge plugin"
    elif claude plugin marketplace add "$FORGE_CLI_MARKETPLACE" >/dev/null &&
        claude plugin install forge@forge-cli >/dev/null &&
        claude plugin update forge@forge-cli >/dev/null; then
        echo "claude: installed the forge plugin"
    else
        TODO+=("claude could not install forge@forge-cli from $FORGE_CLI_MARKETPLACE.")
    fi
}

check_auth() {
    local reply
    reply=$(ssh -F "$SSH_CONFIG" -o BatchMode=yes -o StrictHostKeyChecking=accept-new \
        -o ConnectTimeout=10 -T forgejo 2>&1 || true)
    if grep -q "successfully authenticated" <<<"$reply"; then
        echo "ssh: $(grep -o "authenticated with the key named [^,]*" <<<"$reply")"
        git -C "$ROOT" fetch -q --prune origin
        echo "git: fetched origin"
        install_forge
        install_forge_plugin
        return 0
    fi
    TODO+=("Forgejo refused $IDENTITY. Add this public key at $FORGEJO_WEB/user/settings/keys, then re-run:
$(cat "$IDENTITY.pub")")
}

ensure_identity
ensure_ssh_host
ensure_remotes
ensure_forge_config
$AUTH_CHECK && check_auth

if [ ${#TODO[@]} -gt 0 ]; then
    echo
    printf 'TODO: %s\n' "${TODO[@]}"
    exit 1
fi
echo "done"
