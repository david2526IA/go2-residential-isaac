"""Perfil de ensayo RTX. Aproximación rotativa de la cobertura del L2."""

import numpy as np


def configurar(prim):
    n = 16
    core = "omni:sensor:Core:"
    valores = {
        "numberOfEmitters": n,
        "numberOfChannels": n,
        "nearRangeM": 0.05,
        "farRangeM": 30.0,
        "scanRateBaseHz": 10,
        "patternFiringRateHz": 4000,
        "maxReturns": 1,
    }
    for key, value in valores.items():
        prim.GetAttribute(core + key).Set(value)
    for attr in prim.GetAttributes():
        if not attr.GetName().startswith(core + "emitterState:s001:"):
            continue
        if not attr.GetTypeName().isArray:
            continue
        key = attr.GetName().split(":")[-1]
        if key not in (
            "channelId",
            "azimuthDeg",
            "elevationDeg",
            "fireTimeNs",
        ) and not len(attr.Get() or []):
            continue
        values = {
            "channelId": list(range(1, n + 1)),
            "elevationDeg": np.linspace(-48, 48, n).tolist(),
            "reportRateDiv": [1] * n,
        }.get(key, [0] * n)
        attr.Set(values)
