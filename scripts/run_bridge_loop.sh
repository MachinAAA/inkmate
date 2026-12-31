#!/usr/bin/env bash
# Pure Bash loop invoking KiCad python directly (no intermediate Python subprocess wrapper)
cd /d/prowork/2026-12-29-20-39-26 || exit 1
PY=".tools/kicad/bin/python.exe"
PCB="hardware/mainboard/mainboard.kicad_pcb"
BEST="scripts/mb_loop_best.kicad_pcb"

cp scripts/mb_bridge_best.kicad_pcb "$PCB"
cp "$PCB" "$BEST"
BEST_UN=2
CUR_UN=2
STAGN=0

for STEP in $(seq 0 29); do
  if [ "$STAGN" -lt 2 ]; then MODE="strict"; else MODE="soft"; fi
  SCOSTS=(30.0 18.0 8.0 45.0 12.0)
  IDX_S=$((STEP % 3)); SCOST=${SCOSTS[$IDX_S]}
  IDX=$(( (STEP * 7 + STAGN) % (CUR_UN > 0 ? CUR_UN : 1) ))
  SEED=$((STEP + 31))
  rm -f scripts/bridge_one_result.json
  timeout 40 "$PY" scripts/bridge_one.py mainboard "$IDX" "$MODE" "$SCOST" "$SEED" > scripts/bo_run.log 2>&1
  if [ ! -f scripts/bridge_one_result.json ]; then
    echo "step $STEP no result (timeout or crash)"
    cp "$BEST" "$PCB"
    CUR_UN=$BEST_UN
    STAGN=$((STAGN + 1))
    continue
  fi
  read CLEAN END_UN END_ERR END_PAR < <(python -c "import json; d=json.load(open('scripts/bridge_one_result.json')); print(str(d.get('clean',False)), d.get('end_un', d.get('start_un',99)), d.get('end_err', d.get('start_err',99)), d.get('end_par', 99))")
  echo "step $STEP $MODE idx=$IDX scost=$SCOST -> un=$END_UN err=$END_ERR par=$END_PAR clean=$CLEAN (best=$BEST_UN)"
  if [ "$CLEAN" = "True" ]; then
    echo "MAINBOARD FULL CLEAN!"
    cp "$PCB" scripts/mb_final_clean.kicad_pcb
    exit 0
  fi
  if [ "$END_ERR" = "0" ] && [ "$END_PAR" = "0" ] && [ "$END_UN" -lt "$BEST_UN" ]; then
    BEST_UN=$END_UN
    cp "$PCB" "$BEST"
    CUR_UN=$BEST_UN
    STAGN=0
  elif [ "$END_ERR" = "0" ] && [ "$END_PAR" = "0" ] && [ "$END_UN" -le $((BEST_UN + 2)) ] && [ "$STAGN" -lt 7 ]; then
    CUR_UN=$END_UN
    STAGN=$((STAGN + 1))
  else
    cp "$BEST" "$PCB"
    CUR_UN=$BEST_UN
    STAGN=$((STAGN + 1))
  fi
done
cp "$BEST" "$PCB"
echo "Loop done best_un=$BEST_UN"
exit 0
