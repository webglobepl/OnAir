#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# End-of-build log lines: the compiler cache hit rate, and when the R2 cache is on, the bucket usage. Never fails.
ccache -s 2>&1 | tail -40   # with the R2 cache on, "ccache" is the sccache shim (tools/ci/r2_setup.sh)
if [ "${ONAIR_R2_CACHE:-}" = 1 ]; then
  H=$(ccache -s 2>/dev/null | awk -F'  +' '/Cache hits +[0-9]/{print $2; exit}')
  M=$(ccache -s 2>/dev/null | awk -F'  +' '/Cache misses +[0-9]/{print $2; exit}')
  echo "r2cache: hits ${H:-?} misses ${M:-?} mode ${SCCACHE_S3_RW_MODE:-?}"
  if command -v aws >/dev/null 2>&1; then
    AWS_DEFAULT_REGION=auto aws s3 ls "s3://$SCCACHE_BUCKET" --recursive --summarize --endpoint-url "$SCCACHE_ENDPOINT" 2>/dev/null \
      | awk '/Total Objects/{o=$3} /Total Size/{printf "r2cache: bucket %d objects, %.2f GB of 6 GB cap\n", o, $3/1073741824}'
  fi
fi
exit 0
