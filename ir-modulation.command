#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
set -eu
cd "$(dirname "$0")"
exec .venv/bin/python tools/ir_modulation.py "$@"
