#!/usr/bin/env bash
# Fixed exploratory reference view; operator invokes this once in a normal terminal.
set -eo pipefail
exec bash /home/yk/ws/src/semantic_mapping/scripts/run_quality_comparison.sh \
  --reference-backoff-m 0.6 --assess-recovery "$@"
