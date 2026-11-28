#!/usr/bin/env bash
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
set -eo pipefail
cd "$(dirname "$0")/../config"
if [[ -e tls ]]; then
  missing=()
  for file in root.crt server.crt server.key; do
    [[ -f tls/$file && -s tls/$file ]] || missing+=("tls/$file")
  done
  if (( ${#missing[@]} )); then
    printf 'Missing or empty TLS file: %s\n' "${missing[@]}" >&2
    exit 1
  fi
  openssl verify -purpose sslserver -trusted tls/root.crt tls/server.crt
  cert_pub=$(openssl x509 -in tls/server.crt -noout -pubkey)
  key_pub=$(openssl pkey -in tls/server.key -passin pass: -pubout)
  if [[ $cert_pub != "$key_pub" ]]; then
    echo 'server.key does not match server.crt. Restore the matching pair or renew with the original CA.' >&2
    exit 1
  fi
  echo 'Certificates already exist in config/tls. Keeping the existing files.'
  exit 0
fi

host="$(hostname).local"
sans="DNS:localhost,IP:127.0.0.1,DNS:$host"
sans+=$(ip -o -4 address show | awk '$4 !~ /^127\./ {split($4, a, "/"); printf ",IP:%s", a[1]}')

# Publish the CA and server identity together.
tmp=$(mktemp -d .tls.XXXXXXXX)
trap 'rm -rf -- "$tmp"' EXIT
openssl req -x509 -newkey rsa:2048 -noenc -sha256 -days 3650 \
  -subj "/CN=OpenArm $host Root CA" -addext 'basicConstraints=critical,CA:TRUE' \
  -addext 'keyUsage=critical,keyCertSign,cRLSign' -keyout "$tmp/root.key" -out "$tmp/root.crt"
openssl req -new -newkey rsa:2048 -noenc -subj "/CN=$host" \
  -addext "subjectAltName=$sans" -addext 'extendedKeyUsage=serverAuth' -keyout "$tmp/server.key" |
  openssl x509 -req -sha256 -days 365 -copy_extensions copy -CA "$tmp/root.crt" \
    -CAkey "$tmp/root.key" -out "$tmp/server.crt"
mv -T "$tmp" tls
echo 'Created the root CA and server certificate in config/tls.'
