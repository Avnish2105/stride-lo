#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
# Entrypoint of every STRIDE image target: source the environment, then run the command.
source /usr/local/bin/stride_env.sh
exec "$@"
