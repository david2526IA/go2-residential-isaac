#!/usr/bin/env bash
# Descarga el robot original de NVIDIA. Los modelos del barrio ya están en G01.
set -euo pipefail
cd "$(dirname "$0")"
base=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.0/Isaac/IsaacLab/Robots/Unitree/Go2
mkdir -p salidas/rtx/Props
obtener_modelo() {
    local fichero="salidas/rtx/$1"
    if ! echo "$2  $fichero" | sha256sum --status -c; then
        curl -fLSs --retry 3 "$base/$1" -o "$fichero.part"
        echo "$2  $fichero.part" | sha256sum -c
        mv "$fichero.part" "$fichero"
    fi
}
obtener_modelo go2.usd ba171c972b987d8c8fb7157ccad2ba9c0c1fed105755d2d8af46bef96cc11c6d
obtener_modelo Props/instanceable_meshes.usd 2902646d0f4c13c9ecae3ac9046e32c7d18902eef9679de9829f642a15c93fb5
for modelo in resultados/barrio/barrio.glb resultados/vision/vision.glb escenario/residencial/cielo.hdr; do
    test -s "$modelo" || { echo "Falta $modelo"; exit 1; }
done
"${BLENDER:-blender}" -b -t 6 --python-exit-code 1 -P exportar_isaac.py
test -s salidas/rtx/Residencial.usdc
