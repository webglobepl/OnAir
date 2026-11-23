#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# Optional shared compiler cache in the Cloudflare R2 bucket onair-build-cache (docs/BUILD-CACHE.md). Runs in a GitHub job after ccache is installed.
# Needs R2_ACCESS_KEY_ID and R2_SECRET_ACCESS_KEY in the environment (repository secrets). Without them, or if anything below fails, it does
# nothing and exits 0: the build then uses the GitHub cache exactly as before. R2 can never fail a build.
# How: sccache (S3 protocol, R2 endpoint) is put in front of the compiler through a small "ccache" shim earlier on PATH, so every
# `-DCMAKE_*_COMPILER_LAUNCHER=ccache`, `ccache -s` and `ccache -z` in the workflows and packaging scripts keeps working unchanged.
# Read-write only on main, integ-* and tags/release runs; every other ref reads only. Over R2_CAP_GB (default 6) in the bucket: read only.
set -u
if [ -z "${R2_ACCESS_KEY_ID:-}" ] || [ -z "${R2_SECRET_ACCESS_KEY:-}" ]; then echo "r2cache: no secrets, using the GitHub cache"; exit 0; fi
ACCOUNT=${R2_ACCOUNT_ID:-a214ca5b8d6cdda4b4802acc6cc7f8be}; BUCKET=${R2_BUCKET:-onair-build-cache}; CAP_GB=${R2_CAP_GB:-6}
ENDPOINT="https://$ACCOUNT.r2.cloudflarestorage.com"; VER=${SCCACHE_VERSION:-v0.10.0}
REF=${GITHUB_REF:-}; MODE=READ_ONLY
case "$REF" in refs/heads/main|refs/heads/integ-*|refs/tags/*) MODE=READ_WRITE;; esac
[ "${GITHUB_EVENT_NAME:-}" = release ] && MODE=READ_WRITE
TMP=${RUNNER_TEMP:-/tmp}; BIN="$TMP/r2cache/bin"; mkdir -p "$BIN" || exit 0
fail() { echo "r2cache: $1, using the GitHub cache"; exit 0; }

case "$(uname -s)-$(uname -m)" in
  Linux-x86_64) T=x86_64-unknown-linux-musl;; Linux-aarch64|Linux-arm64) T=aarch64-unknown-linux-musl;;
  Darwin-arm64) T=aarch64-apple-darwin;; Darwin-x86_64) T=x86_64-apple-darwin;; *) fail "no sccache build for this platform";; esac
if ! command -v sccache >/dev/null 2>&1; then
  curl -fsSL --retry 3 "https://github.com/mozilla/sccache/releases/download/$VER/sccache-$VER-$T.tar.gz" -o "$TMP/r2cache/s.tgz" \
    && tar -xzf "$TMP/r2cache/s.tgz" -C "$TMP/r2cache" --strip-components=1 "sccache-$VER-$T/sccache" && mv "$TMP/r2cache/sccache" "$BIN/sccache" \
    || fail "could not fetch sccache"
  chmod +x "$BIN/sccache"; SC="$BIN/sccache"
else SC=$(command -v sccache); fi

# usage guard: the bucket must stay inside the free tier, so over the cap nothing more is written (the 14-day lifecycle rule frees space)
if command -v aws >/dev/null 2>&1; then
  USED=$(AWS_ACCESS_KEY_ID=$R2_ACCESS_KEY_ID AWS_SECRET_ACCESS_KEY=$R2_SECRET_ACCESS_KEY AWS_DEFAULT_REGION=auto \
    aws s3 ls "s3://$BUCKET" --recursive --summarize --endpoint-url "$ENDPOINT" 2>/dev/null | awk '/Total Size/{print $3}')
  if [ -n "${USED:-}" ] && [ "$USED" -gt $((CAP_GB * 1024 * 1024 * 1024)) ]; then MODE=READ_ONLY; echo "r2cache: bucket over ${CAP_GB} GB, read only"; fi
fi

export SCCACHE_BUCKET=$BUCKET SCCACHE_ENDPOINT=$ENDPOINT SCCACHE_REGION=auto SCCACHE_S3_USE_SSL=true SCCACHE_S3_RW_MODE=$MODE \
  AWS_ACCESS_KEY_ID=$R2_ACCESS_KEY_ID AWS_SECRET_ACCESS_KEY=$R2_SECRET_ACCESS_KEY SCCACHE_IGNORE_SERVER_IO_ERROR=1 SCCACHE_ERROR_LOG="$TMP/r2cache/sccache.log"
"$SC" --stop-server >/dev/null 2>&1
"$SC" --start-server >/dev/null 2>&1 || fail "sccache server did not start"
"$SC" -s 2>/dev/null | grep -qi 's3' || fail "sccache is not using R2 (see $TMP/r2cache/sccache.log)"
# one real round trip: a read of a key that does not exist must answer "not found", not an error
if command -v aws >/dev/null 2>&1 && ! AWS_DEFAULT_REGION=auto aws s3 ls "s3://$BUCKET" --endpoint-url "$ENDPOINT" >/dev/null 2>&1; then fail "bucket not reachable"; fi

printf '#!/bin/sh\nexec "%s" "$@"\n' "$SC" > "$BIN/ccache"; chmod +x "$BIN/ccache"
if [ -n "${GITHUB_PATH:-}" ]; then
  echo "$BIN" >> "$GITHUB_PATH"
  { for v in SCCACHE_BUCKET SCCACHE_ENDPOINT SCCACHE_REGION SCCACHE_S3_USE_SSL SCCACHE_S3_RW_MODE SCCACHE_IGNORE_SERVER_IO_ERROR SCCACHE_ERROR_LOG \
             AWS_ACCESS_KEY_ID AWS_SECRET_ACCESS_KEY; do echo "$v=${!v}"; done; echo "ONAIR_R2_CACHE=1"; } >> "$GITHUB_ENV"
fi
echo "r2cache: on ($MODE, bucket $BUCKET)"
