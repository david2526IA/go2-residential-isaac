# Unitree Go2 · Reparto autónomo con LiDAR RTX y visión de profundidad en NVIDIA Isaac Sim

Ejecuta una ruta de dos entregas, observa el robot desde dos cámaras y revisa cómo responde a los obstáculos. Las nueve grabaciones se pueden consultar en CPU. Para generar misiones nuevas hacen falta Isaac Sim y una GPU compatible.

El banco de PhysX registró 21 éxitos en 37 ensayos. La recuperación con una pata sin par sigue siendo experimental. El perfil LiDAR aproxima el L2 en simulación. No se ha validado en hardware.

[Guía, alcance y resultados](ISAAC_SIM.md) · [Vídeo](resultados/rtx/sensores.mp4) · [Banco PhysX](resultados/rtx/politicas.csv)

![Dos perspectivas y LiDAR](resultados/rtx/visor15.7.png)

## Ejecutar en Linux con CPU

Para consultar las grabaciones en Python 3.12 basta con ejecutar estos comandos desde la raíz.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest -q test_isaac_rtx
python servidor.py
```

Abre [el visor](http://127.0.0.1:8751/isaac). Para simular con RTX sigue la guía. Este repositorio incluye una copia de inferencia de go2-policy-bench con [huellas SHA-256](POLITICAS.json). El banco es el origen de los pesos. Los módulos importados de ese banco se incluyen para inferencia. Los entrenadores y escenarios históricos completos se ejecutan en el repositorio de origen.

Los activos del Go2 conservan la [licencia de Unitree](unitree_go2/LICENSE). Texturas e iluminación de Poly Haven bajo CC0. Los USD de NVIDIA se descargan por separado.

**Autor** [David (@david2526IA)](https://github.com/david2526IA)
