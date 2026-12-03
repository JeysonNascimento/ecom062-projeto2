#!/usr/bin/env bash
# Gera todas as tabelas, figuras e vídeos do projeto.
set -euo pipefail
cd "$(dirname "$0")"
export MUJOCO_GL=${MUJOCO_GL:-egl}
PY=.venv/bin/python
$PY -m testes.parteA_fk
$PY -m testes.parteB_ik
$PY -m testes.parteC_jacobiana
$PY -m cenarios.cenario1 --video
$PY -m cenarios.cenario2 --video --exato --varredura
$PY -m cenarios.cenario3 --video
$PY -m cenarios.clipes_apresentacao