#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
exec bash tools/real/cplus_once.sh repeat "$@"
