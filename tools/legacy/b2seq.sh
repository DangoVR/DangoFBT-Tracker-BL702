#!/bin/zsh
ROOT=${0:A:h:h:h}
# Wait until boot2 answers a fresh handshake (loader idle-exits after ~16 s), then send the sequence.
PORT=${B2PORT:?Set B2PORT to the bootloader port}
for i in $(seq 1 40); do
  out=$(uv run --with pyserial python -u -I $ROOT/tools/legacy/b2one.py $PORT "$@" 2>&1)
  if echo "$out" | grep -q "handshake b'OK'"; then echo "$out"; exit 0; fi
  sleep 0.5
done
echo "no handshake"; exit 1
