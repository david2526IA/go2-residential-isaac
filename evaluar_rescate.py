"""Selección en validación y evaluación emparejada de la misión completa."""

import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np

from rescate import DIR, PESOS, Go2, controlador, ejecutar, escribir


def correr(
    sim,
    actor,
    seed=1225,
    par=0.55,
    golpe=49.0,
    suelo="normal",
    variante="adaptar",
    captura=None,
    politica=None,
    pata="FR",
):
    if politica is None:
        politica = json.loads(PESOS.read_text())
    if variante == "plegar":
        politica = None
    f = ejecutar(
        sim,
        actor,
        seed,
        par,
        golpe,
        politica,
        suelo,
        captura=captura,
        pata=pata,
        adaptar=variante in ("adaptar", "relocalizar"),
        relocalizar=variante == "relocalizar",
    )
    return calificar(f, variante, seed, par, golpe, suelo, pata)


def calificar(f, variante, seed, par, golpe, suelo, pata):
    if pata == "FR" and variante != "cuatro":
        for x in f:
            x["fr"] = x["par_restante"]
            x["pico_fr"] = x["pico_pata"]
    caida = next((x for x in f[65:] if x["inclinacion"] > 60), None)
    pie = None
    if caida:
        consecutivos = 0
        for j, x in enumerate(f[110:], 110):
            consecutivos = (
                consecutivos + 1 if x["inclinacion"] < 25 and x["z"] >= 0.20 else 0
            )
            if consecutivos == 20:
                pie = j
                break
    recaida = pie is not None and any(x["caida"] for x in f[pie:])
    avance = f[-1]["x"] - f[pie]["x"] if pie is not None else 0.0
    camina = pie is not None and avance >= 1 and not recaida
    fin = f[-50:]
    error = max(float(np.hypot(x["x"] - 2.65, x["y"])) for x in fin)
    estable = max(x["vel"] for x in fin) <= 0.03 and max(x["omega"] for x in fin) <= 0.1
    return dict(
        variante=variante,
        semilla=seed,
        par=par,
        golpe=golpe,
        suelo=suelo,
        caida=caida is not None,
        inclinacion=max(x["inclinacion"] for x in f),
        levantado=pie is not None,
        tiempo=round(f[pie]["t"] - caida["t"], 2) if pie is not None else None,
        recaida=recaida,
        avance=avance,
        camina=camina,
        error=error,
        estable=estable,
        exito=camina and estable and error <= 0.1,
        **(
            {"pico_fr": f[-1]["pico_pata"]}
            if pata == "FR" and variante != "cuatro"
            else {}
        ),
        pata=pata,
        pico_pata=f[-1]["pico_pata"],
        trabajo_J=f[-1]["trabajo_J"],
    ), f


def iniciar():
    global sim, actor
    sim, actor = Go2(), controlador("ppo_altura")


def ensayo(t):
    return correr(sim, actor, **t)[0]


def seleccionar(pool):
    candidatos = json.loads((DIR / "entrenamiento.json").read_text())
    registros = []
    for i, c in enumerate(candidatos):
        configs = [
            dict(seed=6300 + j, par=par, golpe=g, politica=c["p"])
            for j, (par, g) in enumerate(product([0.5, 0.55, 0.65], [46.0, 49.0, 51.0]))
        ]
        casos = list(pool.map(ensayo, configs))
        registro = dict(
            generacion=i + 1,
            levantado=sum(r["levantado"] for r in casos),
            camina=sum(r["camina"] for r in casos),
            exito=sum(r["exito"] for r in casos),
            error=np.mean([r["error"] for r in casos]),
        )
        registros.append(registro)
        print(registro, flush=True)
    escribir(DIR / "seleccion.csv", registros)
    mejor = max(
        registros, key=lambda r: (r["exito"], r["camina"], r["levantado"], -r["error"])
    )
    PESOS.write_text(
        json.dumps(candidatos[mejor["generacion"] - 1]["p"], indent=2) + "\n"
    )


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--seleccionar", action="store_true")
    with ProcessPoolExecutor(max_workers=12, initializer=iniciar) as pool:
        if parser.parse_args().seleccionar:
            seleccionar(pool)
        casos = [
            dict(seed=j, par=p, golpe=g, suelo=s, variante=v)
            for j, p, g, s, v in product(
                range(41000, 41004),
                [0.4, 0.55, 0.7],
                [46.0, 49.0, 51.0],
                ["normal", "deslizante"],
                ["adaptar", "sin_ajuste", "plegar"],
            )
        ]
        registros = list(pool.map(ensayo, casos))
        escribir(DIR / "pruebas.csv", registros)
        for v, s in product(
            ["adaptar", "sin_ajuste", "plegar"], ["normal", "deslizante"]
        ):
            grupo = [r for r in registros if r["variante"] == v and r["suelo"] == s]
            print(
                v,
                s,
                len(grupo),
                *[
                    sum(r[k] for r in grupo)
                    for k in ["caida", "levantado", "camina", "exito", "recaida"]
                ],
            )
