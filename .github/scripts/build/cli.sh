#!/usr/bin/env bash
set -euo pipefail
version=$1
mkdir -p "$2"
out=$(cd "$2" && pwd)
cd "$(dirname "$0")/../../../server"
for target in linux/amd64 linux/arm64 darwin/arm64 darwin/amd64 windows/amd64; do
  os=${target%/*} arch=${target#*/} name=pancake-${target/\//-}
  [ "$os" = windows ] && name=pancake-windows.exe
  CGO_ENABLED=0 GOOS=$os GOARCH=$arch go build -trimpath -mod=vendor -ldflags "-s -w -X main.version=$version" -o "$out/$name" ./cmd/pancake
done
ls -l "$out"
