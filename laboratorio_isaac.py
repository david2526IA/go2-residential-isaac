"""Lanzador local y lectura de la última pareja de cámaras de Isaac."""

import json
import os
import re
import subprocess
import threading
import time
import uuid
from pathlib import Path

from isaac_politicas import MODOS, PATAS
from protocolo import ROOT

CACHE = ROOT / "salidas/rtx"
LOCK = threading.Lock()
proceso = None
sesion = None


def estado():
    live = CACHE / "live.json"
    activo = proceso is not None and proceso.poll() is None
    if not live.is_file():
        return {"estado": "Iniciando" if activo else "Disponible"}
    datos = json.loads(live.read_text())
    if sesion and datos["carpeta"] != sesion:
        return {"estado": "Iniciando" if activo else "Error de arranque"}
    final = CACHE / datos["carpeta"] / "resultado.json"
    if final.exists():
        datos.update(estado="Finalizada", resultado=json.loads(final.read_text()))
    elif time.time() - live.stat().st_mtime < 3:
        datos.update(estado="En directo")
    else:
        datos.update(estado="Esperando datos" if activo else "Interrumpida")
    return datos


def iniciar(args):
    global proceso, sesion
    if (
        not isinstance(args, dict)
        or set(args) - {"ruta", "carga", "modo", "pata", "sensor"}
        or args.get("sensor", "rtx") not in ("rtx", "fusion", "camara", "lidar")
        or args.get("modo", "reparto") not in MODOS
        or args.get("pata", "FR") not in PATAS
        or any(
            type(args.get(k)) is not int or args[k] not in range(3)
            for k in ("ruta", "carga")
        )
    ):
        return {"error": "Elige ruta y carga entre 0 y 2"}, 400
    with LOCK:
        if (proceso and proceso.poll() is None) or estado()["estado"] == "En directo":
            return {"error": "Ya hay una misión RTX en ejecución"}, 409
        py = Path(os.environ.get("ISAAC_PY", Path.home() / "isaac-sim-venv/bin/python"))
        if not py.is_file() or not all(
            (CACHE / f).is_file()
            for f in ("go2.usd", "Props/instanceable_meshes.usd", "Residencial.usdc")
        ):
            return {
                "error": "Prepara los activos con preparar_isaac.sh y revisa ISAAC_PY"
            }, 503
        sesion = uuid.uuid4().hex
        env = dict(
            os.environ,
            CORRIDA=sesion,
            SENSOR=args.get("sensor", "rtx"),
            MODO=args.get("modo", "reparto"),
            PATA=args.get("pata", "FR"),
            RUTA=str(args["ruta"]),
            CARGA=str(args["carga"]),
            OPENBLAS_NUM_THREADS="1",
        )
        env.pop("PYTHONPATH", None)
        env.pop("FISICA", None)
        with (CACHE / (sesion + ".log")).open("wb") as log:
            proceso = subprocess.Popen(
                [str(py), "-u", "isaac_g01.py"],
                env=env,
                cwd=ROOT,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        return {"sesion": sesion}, 202


def servir(handler, ruta):
    if ruta == "/isaac":
        return handler.enviar(
            (ROOT / "barrio_web/isaac.html").read_bytes(), "text/html; charset=utf-8"
        )
    if ruta == "/isaac/estado":
        return handler.enviar(estado())
    if m := re.fullmatch(r"/isaac/camara/([a-zA-Z0-9_-]+)/([0-9]{5}\.jpg)", ruta):
        path = CACHE / m[1] / m[2]
        if path.is_file():
            return handler.enviar(path.read_bytes(), "image/jpeg")
    if re.fullmatch(
        r"/isaac/(?:(?:precision|cruce|rescate|centrado|cortes|frontal|cinta|fusion|camara|lidar)/)?(doble[.]mp4|sensores[.]mp4|resultado[.]json|telemetria[.]csv|serie[.]json)",
        ruta,
    ):
        path = ROOT / "resultados/rtx" / ruta.removeprefix("/isaac/")
        if path.is_file():
            return handler.enviar(
                path.read_bytes(),
                {".mp4": "video/mp4", ".csv": "text/csv", ".json": "application/json"}[
                    path.suffix
                ],
            )
    return handler.send_error(404)
