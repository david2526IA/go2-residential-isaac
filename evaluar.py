"""Banco reproducible de locomoción y resumen de telemetría."""

import argparse
import csv
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from statistics import mean

import numpy as np

from locomocion import SUELOS, Go2
from protocolo import ORDENES, PASOS, ROOT, SEMILLAS, Actor
from trote import Trote

METODOS = ("trote", "cem", "ppo_base", "ppo_altura")


def controlador(nombre):
    if nombre == "cem":
        return Trote(json.loads((ROOT / "pesos/trote.json").read_text()))
    if nombre == "trote":
        return Trote()
    if nombre not in METODOS:
        raise ValueError("Controlador desconocido")
    return Actor(ROOT / f"pesos/{nombre}.npz")


def puntuacion(filas, orden):
    """No mezclar los primeros 0,6 s de asentamiento con la precisión de crucero."""
    caida = bool(filas[-1]["caida"])
    tramo = filas[30:]
    resultado = {
        "caida": caida,
        "exito": False,
        "muestras": len(filas),
        "error_xy_instantaneo": None,
        "error_giro_instantaneo": None,
        "vx": None,
        "vy": None,
        "giro": None,
        "error_xy": None,
        "error_giro": None,
    }
    if not tramo or caida or len(filas) != PASOS:
        return resultado
    v = np.array([[r[k] for k in ("vx", "vy", "giro")] for r in tramo])
    if not np.isfinite(v).all():
        raise ValueError("Telemetría no finita")
    e = v - np.array(orden)
    resultado["error_xy_instantaneo"] = float(np.linalg.norm(e[:, :2], axis=1).mean())
    resultado["error_giro_instantaneo"] = float(np.abs(e[:, 2]).mean())
    # Ventana de 0,5 s para separar el balanceo del paso del cambio de rumbo.
    e = np.lib.stride_tricks.sliding_window_view(e, 25, axis=0).mean(axis=-1)
    xy = float(np.linalg.norm(e[:, :2], axis=1).mean())
    yaw = float(np.abs(e[:, 2]).mean())
    resultado.update(zip(("vx", "vy", "giro"), map(float, v.mean(axis=0))))
    resultado.update(error_xy=xy, error_giro=yaw, exito=xy <= 0.25 and yaw <= 0.35)
    return resultado


def iniciar():
    global sim
    sim = Go2()


def ensayo(caso):
    metodo, suelo, orden, semilla = caso
    filas = sim.ejecutar(controlador(metodo), ORDENES[orden], semilla, suelo)
    return dict(
        metodo=metodo,
        suelo=suelo,
        orden=orden,
        semilla=semilla,
        **puntuacion(filas, ORDENES[orden]),
        x=filas[-1]["x"],
        y=filas[-1]["y"],
        pico_grados=max(f["inclinacion"] for f in filas),
        trabajo_J=filas[-1]["trabajo_J"],
    )


def escribir(path, filas):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=filas[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(filas)


def resumen(filas, claves):
    grupos = {}
    for fila in filas:
        grupos.setdefault(tuple(fila[k] for k in claves), []).append(fila)
    tabla = [
        "| "
        + " | ".join(claves)
        + " | Éxitos | Caídas | Error XY (m/s) | Error giro (rad/s) |",
        "|" + "---|" * len(claves) + "---:|---:|---:|---:|",
    ]
    for grupo, casos in grupos.items():

        def promedio(k):
            vals = [r[k] for r in casos if r[k] is not None]
            return f"{mean(vals):.3f}" if vals else "—"

        tabla.append(
            "| "
            + " | ".join(grupo)
            + f" | {sum(r['exito'] for r in casos)}/{len(casos)} | {sum(r['caida'] for r in casos)} | {promedio('error_xy')} | {promedio('error_giro')} |"
        )
    return "\n".join(tabla)


def evaluar(metodos, trabajadores, salida):
    casos = list(product(metodos, SUELOS, ORDENES, SEMILLAS))
    with ProcessPoolExecutor(max_workers=trabajadores, initializer=iniciar) as pool:
        filas = list(pool.map(ensayo, casos, chunksize=3))
    escribir(salida / "episodios.csv", filas)
    texto = (
        "# Go2 · Seguimiento de órdenes en MuJoCo\n\n"
        + resumen(filas, ["metodo"])
        + "\n\n## Superficies\n\n"
        + resumen(filas, ["metodo", "suelo"])
        + "\n\n## Órdenes\n\n"
        + resumen(filas, ["metodo", "orden"])
    )
    texto += "\n\nLos errores se calculan sobre recorridos completos. Las caídas cuentan como fracasos. Solo avance y giros pueden cruzar los resaltes situados delante del robot.\n"
    (salida / "informe.md").write_text(texto, encoding="utf-8")
    print(texto)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--metodos", choices=METODOS, nargs="+", default=METODOS)
    cli.add_argument("--procesos", type=int, default=4)
    cli.add_argument("--salida", type=Path, default=ROOT / "salidas/banco")
    args = cli.parse_args()
    evaluar(args.metodos, args.procesos, args.salida)
