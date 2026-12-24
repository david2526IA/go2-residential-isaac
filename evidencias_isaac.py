"""Publica una ejecución RTX completa y conserva los relojes de cámara y láser."""

import csv
import json
import math
import shutil
import statistics
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "resultados/rtx"
FUENTE = "/usr/share/fonts/truetype/dejavu/DejaVuSans"
fonts = {
    size: ImageFont.truetype(FUENTE + ("-Bold" if size > 15 else "") + ".ttf", size)
    for size in (13, 15, 17, 21)
}


def panel(row):
    im = Image.new("RGB", (354, 640), "#0a161c")
    d = ImageDraw.Draw(im)
    mint = "#83edca"

    def label(x, y, s, size=15, col="#d8e6e9"):
        d.text((x, y), s, font=fonts[size], fill=col)

    label(18, 14, "G01    /    ISAAC SIM", 17, mint)
    label(18, 46, row["accion"], 21)
    label(230, 49, f"{row['t']:.2f} s", 17)
    tarea = row.get("modo", "reparto")
    extra = (
        f"Sueltas   {row['sueltas']} / 2" if tarea == "reparto" else tarea.capitalize()
    )
    label(18, 83, f"Go2   {row['v']:.2f} m/s       {extra}")
    d.line((18, 115, 336, 115), fill="#33515d")
    label(18, 130, "LiDAR RTX", 17, mint)
    label(203, 132, f"{row['t_lidar']:.2f} s   /   10 Hz", 13)
    for i in range(1, 5):
        r = i * 34
        d.ellipse((177 - r, 300 - r, 177 + r, 300 + r), outline="#314853")
        label(183, 300 - r, str(i), 13, "#93aeb9")
    for x, y in row["nube"]:
        if x * x + y * y > 400**2:
            continue
        u, v = 177 - 0.34 * y, 300 - 0.34 * x
        d.ellipse(
            (u - 1, v - 1, u + 1, v + 1),
            fill="#ffc078" if 0 < x < 155 and abs(y) < 67 else "#63d8f6",
        )
    d.polygon([(177, 291), (171, 306), (183, 306)], fill="white")
    for j, (k, title) in enumerate(
        [
            ("frente", "Frente"),
            ("minimo", "Mínimo"),
            ("izquierda", "Izquierda"),
            ("derecha", "Derecha"),
        ]
    ):
        x, y = 18 + j % 2 * 167, 449 + j // 2 * 58
        label(x, y, title, 13)
        label(x, y + 17, "—" if row[k] is None else f"{row[k]:.2f} m", 17, mint)
    label(18, 570, f"{row['retornos']} retornos hasta 8 m")
    if row.get("hz_wall"):
        label(
            18, 617, f"L2 aprox.   ·   {row['hz_wall']:.2f} Hz de producción", 13, mint
        )
    label(18, 595, "Frente arriba   ·   Anillos de 1 m", 13)
    return im


def exportar(src):
    rows = [
        json.loads(line) for line in (src / "datos.ndjson").read_text().splitlines()
    ]
    result = json.loads((src / "resultado.json").read_text())
    from isaac_politicas import MODOS

    modo = result.get("modo", "reparto")
    if modo not in MODOS:
        raise ValueError("Tarea desconocida")
    sensor = result.get("sensor", "rtx")
    if sensor not in ("rtx", "camara", "lidar", "fusion"):
        raise ValueError(sensor)
    destino = (
        (OUT if sensor == "rtx" else OUT / sensor) if modo == "reparto" else OUT / modo
    )
    if len(rows) < 2 or len(rows) != result["muestras"]:
        raise ValueError("Sesión incompleta")
    for i, r in enumerate(rows):
        if r["imagen"] != f"{i:05d}.jpg" or not (src / r["imagen"]).exists():
            raise ValueError("Falta una imagen")
        if abs(r["t_lidar"] - rows[0]["t_lidar"] - 0.1 * i) > 0.001:
            raise ValueError("Barrido discontinuo")
    destino.mkdir(exist_ok=True, parents=True)
    (destino / "serie.json").write_text(json.dumps(rows, separators=(",", ":")))
    result.update(
        hz_efectivos=(len(rows) - 1) / (rows[-1]["wall"] - rows[0]["wall"]),
        factor_tiempo=result["tiempo"] / result["real"],
        retornos_mediana=statistics.median(r["retornos"] for r in rows),
    )
    if modo == "reparto":
        result["regreso"] = math.hypot(*result["fin"][:2])
    (destino / "resultado.json").write_text(json.dumps(result, indent=2))
    names = [k for k in rows[0] if k not in ("nube", "paquetes", "imagen")]
    with (destino / "telemetria.csv").open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=names + ["x1", "y1", "z1", "x2", "y2", "z2"],
            extrasaction="ignore",
        )
        writer.writeheader()
        for r in rows:
            writer.writerow(
                {
                    **r,
                    **{
                        f"{k}{i + 1}": v
                        for i, p in enumerate(r["paquetes"])
                        for k, v in zip("xyz", p)
                    },
                }
            )
    for i, r in enumerate(rows):
        panel(r).save(src / f"p{i:05d}.png")
    common = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-framerate",
        "10",
        "-i",
        str(src / "%05d.jpg"),
    ]
    enc = [
        "-frames:v",
        str(len(rows)),
        "-c:v",
        "libx264",
        "-threads",
        "6",
        "-preset",
        "fast",
        "-g",
        "20",
        "-crf",
        "17",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
    ]
    subprocess.run(common + enc + [str(destino / "doble.mp4")], check=True)
    subprocess.run(
        common
        + [
            "-framerate",
            "10",
            "-i",
            str(src / "p%05d.png"),
            "-filter_complex",
            "[0:v][1:v]hstack=inputs=2:shortest=1",
        ]
        + enc
        + [str(destino / "sensores.mp4")],
        check=True,
    )
    tomas = (
        [
            ("salida", 1.6),
            ("entrega1", result["sueltas"][0] + 1.8),
            ("esquiva", 15.8),
            ("entrega2", result["sueltas"][1] + 1.8),
            ("regreso", rows[-1]["t"] - 0.5),
        ]
        if modo == "reparto"
        else [
            ("inicio", 0.8),
            (
                "maniobra",
                result.get("suelta", 0) + 1.65 if result.get("suelta") else 2.5,
            ),
            ("fin", rows[-1]["t"]),
        ]
    )
    for label, t in tomas:
        row = min(rows, key=lambda a: abs(a["t"] - t))
        shutil.copyfile(src / row["imagen"], destino / (label + ".jpg"))
    print(result)


if __name__ == "__main__":
    exportar(Path(sys.argv[1]))
