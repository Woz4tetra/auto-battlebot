FROM node:22.11.0-bookworm-slim

ARG RUNNER_VERSION=13.2.2
ARG CLAUDE_CODE_VERSION=2.1.323

RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates curl git jq python3 ripgrep \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL -o /usr/local/bin/forgejo-runner \
        "https://code.forgejo.org/forgejo/runner/releases/download/v${RUNNER_VERSION}/forgejo-runner-${RUNNER_VERSION}-linux-amd64" \
    && chmod 755 /usr/local/bin/forgejo-runner

RUN npm install -g "@anthropic-ai/claude-code@${CLAUDE_CODE_VERSION}" && npm cache clean --force

USER node
WORKDIR /data
CMD ["forgejo-runner", "daemon", "--config", "/data/config.yml"]
