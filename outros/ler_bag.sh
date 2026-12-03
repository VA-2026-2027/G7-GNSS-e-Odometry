#!/bin/bash
# Lê um bag MCAP no portátil (sem ROS). Cria sozinho um ambiente Python na primeira vez.
#   outros/ler_bag.sh data/<pasta_do_bag>      (o ler_bag.py está na raiz do repositório)
if [ -z "$1" ]; then echo "uso: outros/ler_bag.sh data/<pasta_do_bag>"; exit 1; fi
BAG="$(realpath "$1")"
cd "$(dirname "$0")/.." || exit 1
if [ ! -d .venv ]; then
    python3 -m venv .venv || { echo "Falta o venv. Corre: sudo apt install -y python3-venv"; exit 1; }
fi
.venv/bin/pip install -q mcap mcap-ros2-support matplotlib || exit 1
.venv/bin/python ler_bag.py "$BAG"
