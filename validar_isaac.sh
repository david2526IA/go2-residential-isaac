#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
unset PYTHONPATH
export OPENBLAS_NUM_THREADS=1 FISICA=1 CARGA=1
mkdir -p salidas/rtx resultados/rtx
for MODO in inspeccion cortes rescate averia transporte amortiguada estable agil centrado trote cem ppo_base ppo_altura silencio precision robusta cruce tripode continua ventral dorsal frontal cinta formatos precision_cinta; do
    export MODO
    patas=(FR)
    if [[ $MODO == rescate || $MODO == averia || $MODO == tripode || $MODO == continua ]]; then patas=(FL FR RL RR); fi
    for PATA in "${patas[@]}"; do
        export PATA CORRIDA="test_${MODO}_$PATA"
        "${ISAAC_PY:-$HOME/isaac-sim-venv/bin/python}" -u isaac_g01.py >"salidas/rtx/$CORRIDA.log" 2>&1
        grep 'G01 FIN' "salidas/rtx/$CORRIDA.log"
    done
done
python3 - <<'PY'
import csv,json
from pathlib import Path
out=Path('resultados/rtx/politicas.csv')
rows=[]
for modo in ('inspeccion','cortes','rescate','averia','transporte','amortiguada','estable','agil','centrado','trote','cem','ppo_base','ppo_altura','silencio','precision','robusta','cruce','tripode','continua','ventral','dorsal','frontal','cinta','formatos','precision_cinta'):
    for pata in (['FL','FR','RL','RR'] if modo in ('rescate','averia','tripode','continua') else ['FR']):
        row=json.loads(Path(f'salidas/rtx/test_{modo}_{pata}/resultado.json').read_text())
        row['x'],row['y'],row['z']=row.pop('fin')
        rows.append(row)
with out.open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
    w.writeheader()
    w.writerows(rows)
PY
