"""Contrato del laboratorio. No se necesita GPU para verificar las evidencias."""

import csv
import json
import unittest
from unittest.mock import patch

import numpy as np

from isaac_control import Ruta
from isaac_politicas import Ensayo
from laboratorio_isaac import iniciar
from protocolo import ROOT, Actor


class IsaacRTX(unittest.TestCase):
    def test_decision(self):
        ruta = Ruta()
        nube = np.array([[5.3, 0.02, 0.59]] * 6)
        ruta.ordenar(1.0, np.array([0.5, 0, 0.3]), 0, nube, [], [])
        self.assertEqual(ruta.desvio, 0)
        ruta.fase = 1
        ruta.ordenar(1.0, np.array([3.5, 0, 0.3]), 0, nube, [], [])
        self.assertLess(ruta.desvio, 0)
        ruta.ordenar(2.0, np.array([6.2, -0.55, 0.3]), 0, None, [], [])
        self.assertEqual(ruta.desvio, 0)
        ruta.fase = 3
        ruta.ordenar(
            3.0, np.array([1.0, 0, 0.3]), np.pi, np.array([[-0.7, 0, 0.5]] * 8), [], []
        )
        self.assertEqual(ruta.desvio, 0)

    def test_procesos(self):
        for config in [
            None,
            {},
            {"ruta": True, "carga": 0},
            {"ruta": 0, "carga": 4},
            {"ruta": 0, "carga": 0, "modo": "otro"},
            {"ruta": 0, "carga": 0, "pata": "otro"},
        ]:
            self.assertEqual(iniciar(config)[1], 400)
        with patch("laboratorio_isaac.estado", return_value={"estado": "En directo"}):
            self.assertEqual(iniciar({"ruta": 1, "carga": 2})[1], 409)

    def test_politicas(self):
        from unittest.mock import Mock

        rot = Mock()
        rot.as_matrix.return_value = np.eye(3)
        for modo in ("inspeccion", "cortes", "rescate", "averia"):
            actor = Ensayo(modo, "FR", Actor())
            obs = np.zeros(48)
            obs[8] = -1
            a, _ = actor.paso(0, None, np.array([0.0, 0.0, 0.31]), rot, obs)
            self.assertEqual(a.shape, (12,))
            self.assertTrue(np.all(np.isfinite(a)))

    def test_evidencias(self):
        carpeta = ROOT / "resultados/rtx"
        data = json.loads((carpeta / "serie.json").read_text())
        resumen = json.loads((carpeta / "resultado.json").read_text())
        with (carpeta / "telemetria.csv").open() as f:
            tabla = list(csv.DictReader(f))
        self.assertEqual(resumen["muestras"], len(tabla))
        self.assertEqual(len(data), len(tabla))
        self.assertTrue(resumen["exito"])
        self.assertEqual(resumen["entregas"], [True, True])
        self.assertLess(resumen["regreso"], 0.35)
        self.assertGreater(sum(x["accion"] == "Rodear" for x in data), 10)
        np.testing.assert_allclose(np.diff([r["t_lidar"] for r in data]), 0.1)
        for r, line in zip(data, tabla, strict=True):
            self.assertGreater(r["retornos"], 0)
            self.assertLessEqual(r["filtrados"], r["retornos"])
            self.assertLessEqual(r["t_lidar"], r["t"] + 0.001)
            for k in (
                "t",
                "t_lidar",
                "frente",
                "izquierda",
                "derecha",
                "minimo",
                "retornos",
                "filtrados",
            ):
                self.assertEqual(r[k], float(line[k]) if line[k] else None)


class NuevasPruebas(unittest.TestCase):
    def test_reloj(self):
        from verificar_l2 import verificar

        datos = json.loads((ROOT / "resultados/rtx/serie.json").read_text())
        informe = verificar(datos)
        self.assertAlmostEqual(informe["hz_produccion"], 10, places=2)
        with self.assertRaises(ValueError):
            verificar(datos[:3] + datos[4:])

    def test_banco(self):
        from isaac_politicas import MODOS, PATAS, PLANES

        with (ROOT / "resultados/rtx/politicas.csv").open() as f:
            registros = list(csv.DictReader(f))
        self.assertEqual({r["modo"] for r in registros}, set(MODOS) - {"reparto"})
        for modo in (*PLANES, "rescate", "averia"):
            self.assertEqual(
                sorted(r["pata"] for r in registros if r["modo"] == modo), sorted(PATAS)
            )
        for modo in MODOS:
            self.assertIn(
                f'value="{modo}"', (ROOT / "barrio_web/isaac.html").read_text()
            )

    def test_plan(self):
        from isaac_marcha import Plan

        for pata in ("FL", "FR", "RL", "RR"):
            p = Plan(pata, True)
            self.assertEqual(p.k.shape, (len(p.q), 12, 36))
            self.assertEqual(p.ref.shape, (len(p.q) + 1, 37))
            self.assertTrue(np.all(np.isfinite(p.k)))

    def test_profundidad(self):
        from unittest.mock import Mock

        from isaac_vision import camara

        r = Mock()
        r.apply.side_effect = lambda v: v
        puntos = camara(np.zeros(3), r, np.ones((120, 200)))
        self.assertEqual(puntos.shape, (960, 3))
        np.testing.assert_allclose(np.linalg.norm(puntos - [0.31, 0, 0.042], axis=1), 1)
        self.assertEqual(len(camara(np.zeros(3), r, np.full((120, 200), np.inf))), 0)
        ruta = Ruta(politica=[1.45, 1.94, 0.58, 0.54])
        _, stop = ruta.ordenar(
            1, np.zeros(3), 0, np.array([[1.0, 0.0, 1.0]] * 3), [], []
        )
        self.assertTrue(stop)
        self.assertEqual(
            iniciar({"modo": "reparto", "ruta": 0, "carga": 1, "sensor": "otro"})[1],
            400,
        )

    def test_descargas(self):
        from isaac_politicas import DESCARGAS

        with (ROOT / "resultados/rtx/politicas.csv").open() as f:
            casos = [r for r in csv.DictReader(f) if r["modo"] in DESCARGAS]
        self.assertEqual(len(casos), 6)
        for r in casos:
            if r["exito"] == "True":
                self.assertEqual(r["depositado"], "True")
                self.assertLess(float(r["error"]), 0.20)
                self.assertGreater(float(r["suelta"]), 0)
                self.assertEqual(r["erguido"], "True")

    def test_fusion_real(self):
        path = ROOT / "resultados/rtx/fusion"
        filas = json.loads((path / "serie.json").read_text())
        informe = json.loads((path / "resultado.json").read_text())
        self.assertEqual(informe["sensor"], "fusion")
        self.assertTrue(informe["exito"])
        self.assertEqual(informe["muestras"], len(filas))
        self.assertTrue(
            all(0 < r["profundidad"] <= 960 and r["retornos"] > 0 for r in filas)
        )
        self.assertTrue(any(r["accion"] == "Rodear" for r in filas))
