#!/usr/bin/env bash
set -eo pipefail
exec bash /home/yk/ws/src/semantic_mapping/scripts/run_quality_comparison.sh \
  --manual-views "$@"
