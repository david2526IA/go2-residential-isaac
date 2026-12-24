#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
unset PYTHONPATH
export OPENBLAS_NUM_THREADS=1 FISICA=1
mkdir -p salidas/rtx resultados/rtx
for MODO in formatos precision_cinta; do
    for CARGA in 0 1 2; do
        export MODO CARGA CORRIDA="envio_${MODO}_$CARGA"
        "${ISAAC_PY:-$HOME/isaac-sim-venv/bin/python}" -u isaac_g01.py >"salidas/rtx/$CORRIDA.log" 2>&1
        grep 'G01 FIN' "salidas/rtx/$CORRIDA.log"
    done
done
python3 - <<'PY'
import csv,json
from pathlib import Path
with Path('resultados/rtx/formatos.csv').open('w',newline='') as f:
    w=csv.DictWriter(f, fieldnames=['modo','formato','carga_kg','error','suelta','rebote_m','depositado','erguido','exito'],extrasaction='ignore')
    w.writeheader()
    for modo in ('formatos','precision_cinta'):
        for i in range(3):
            w.writerow(json.loads(Path(f'salidas/rtx/envio_{modo}_{i}/resultado.json').read_text()))
PY
