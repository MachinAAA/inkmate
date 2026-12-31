#!/usr/bin/env bash
cd /d/prowork/2026-12-29-20-39-26 || exit 1
PY=".tools/kicad/bin/python.exe"
PCB="hardware/mainboard/mainboard.kicad_pcb"
BEST="scripts/mb_push_best.kicad_pcb"

cp "$PCB" "$BEST"
BEST_UN=3
if [ -f scripts/start_un.txt ]; then BEST_UN=$(cat scripts/start_un.txt); fi

for STEP in $(seq 0 49); do
  # Alternate strict and soft; never stay stuck on one mode
  if [ $((STEP % 3)) -eq 0 ]; then MODE="strict"; else MODE="soft"; fi
  SCOSTS=(25.0 12.0 5.0 40.0)
  SCOST=${SCOSTS[$((STEP % 4))]}
  IDX=$STEP
  SEED=$((STEP + 777))
  rm -f scripts/bridge_one_result.json
  timeout 25 "$PY" scripts/bridge_one.py mainboard "$IDX" "$MODE" "$SCOST" "$SEED" > scripts/bo_push.log 2>&1
  if [ ! -f scripts/bridge_one_result.json ]; then
    echo "step $STEP timeout/crash -> restore best"
    cp "$BEST" "$PCB"
    continue
  fi
  read CLEAN END_UN END_ERR END_PAR < <(python -c "import json; d=json.load(open('scripts/bridge_one_result.json')); print(str(d.get('clean',False)), d.get('end_un',99), d.get('end_err',99), d.get('end_par',99))")
  echo "step $STEP $MODE sc=$SCOST -> un=$END_UN err=$END_ERR par=$END_PAR clean=$CLEAN (best=$BEST_UN)"
  if [ "$CLEAN" = "True" ]; then
    echo "MAINBOARD 100% CLEAN DRC!"
    cp "$PCB" scripts/mb_final_clean.kicad_pcb
    exit 0
  fi
  if [ "$END_ERR" = "0" ] && [ "$END_PAR" = "0" ]; then
    if [ "$END_UN" -lt "$BEST_UN" ]; then
      BEST_UN=$END_UN
      cp "$PCB" "$BEST"
      echo "  *** new best un=$BEST_UN saved"
    fi
    # keep evolving on current PCB (no rollback on sideways/up moves unless explosion)
    if [ "$END_UN" -gt $((BEST_UN + 14)) ]; then
      cp "$BEST" "$PCB"
    fi
  else
    # any DRC error -> immediately revert to last known 0-error best
    echo "  error introduced -> revert to best"
    cp "$BEST" "$PCB"
  fi
done
cp "$BEST" "$PCB"
echo "Push done best_un=$BEST_UN"
exit 0
