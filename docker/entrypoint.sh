#!/usr/bin/env bash
set -e

PKG_DIR="/workspace/ToPoDualArm_Isaac/isaac_lab"
PYTHON_BIN="/opt/isaaclab-venv/bin/python"

if [ -f "${PKG_DIR}/setup.py" ] || [ -f "${PKG_DIR}/pyproject.toml" ]; then
    if command -v uv >/dev/null 2>&1; then
        uv pip install --python "${PYTHON_BIN}" --no-deps -e "${PKG_DIR}"
    else
        "${PYTHON_BIN}" -m pip install --no-cache-dir --no-deps -e "${PKG_DIR}"
    fi
fi

exec "$@"
