# G01 · Reparto e inspección con el Unitree Go2 en Isaac Sim

[Laboratorio local](http://127.0.0.1:8751/isaac) · [Doble cámara](resultados/rtx/doble.mp4) · [Vídeo con LiDAR](resultados/rtx/sensores.mp4) · [Telemetría](resultados/rtx/telemetria.csv) · [Informe de la misión](resultados/rtx/resultado.json)

![El Go2 rodea la papelera mientras el laboratorio registra los retornos RTX](resultados/rtx/visor15.7.png)

El objetivo es comprobar si el Go2 puede llevar dos pedidos por una acera, detectar un obstáculo con su propio sensor, entregar cada paquete y volver al vehículo. PhysX calcula el movimiento del robot, las articulaciones, los empujadores y las cajas. El laboratorio recibe imágenes de dos cámaras de Isaac y datos de un OmniLidar RTX. También permite ensayar la inspección de una fuente de señal, el transporte suspendido y la recuperación tras una caída.

## Ver la grabación

Puedes abrir los dos MP4 directamente. Para recorrer el vídeo con la nube y las distancias sincronizadas, sigue la [instalación para CPU](README.md#ejecutar-en-linux-con-cpu), activa el entorno del proyecto y ejecuta desde la raíz

```bash
source .venv/bin/activate
OPENBLAS_NUM_THREADS=1 python servidor.py
```

En [Isaac Sim](http://127.0.0.1:8751/isaac), el modo **Sesión grabada** lee una misión de referencia. Funciona sin instalar Isaac Sim. El vídeo reproduce el reloj de simulación. El frente del robot aparece hacia arriba en el radar y la cámara aérea conserva los ejes de la calle. Por ello, durante el regreso, los lados del radar cambian respecto a la vista aérea.

## Ejecutar una misión nueva

Probado en Linux con Isaac Sim 6.0.1, Python 3.12 en un entorno independiente, una RTX 4090 Laptop de 16 GB y Blender 4.5.16. Se necesita el controlador NVIDIA con Vulkan, los paquetes de Isaac Sim completos con sensores RTX, NumPy, SciPy, OpenCV y MuJoCo para importar controladores heredados. La ejecución física de esta página usa PhysX. Para las pruebas sin render se utilizó también [Isaac Lab](https://github.com/isaac-sim/IsaacLab). Comprueba la [instalación oficial](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/installation/install_python.html) si no dispones de Isaac Sim.

```bash
export ISAAC_PY="$HOME/isaac-sim-venv/bin/python"
export ISAACLAB="$HOME/IsaacLab"
export BLENDER="$(command -v blender)"
unset PYTHONPATH
bash preparar_isaac.sh
source .venv/bin/activate
OPENBLAS_NUM_THREADS=1 python servidor.py
```

El [preparador](preparar_isaac.sh) obtiene los dos USD originales del Go2 de NVIDIA y verifica sus hashes. [Blender](exportar_isaac.py) convierte los dos GLB del repositorio a una capa USD local en metros, con Z vertical. La capa y las texturas se generan en `salidas/rtx`. Puedes inspeccionar `Residencial.usdc` en Isaac Sim. Esa capa contiene los recursos gráficos. El lanzador añade articulaciones, colisiones, sensores y control en cada ejecución. El origen y las licencias de la geometría y los materiales figuran en [Recursos del escenario](#recursos-del-escenario).

1. Abre [el laboratorio](http://127.0.0.1:8751/isaac) y selecciona **Reparto**, **27 → 28** y **450 / 450 g** para repetir la referencia.
2. Pulsa **Iniciar en Isaac Sim**. El proceso se inicia en el equipo que ejecuta el servidor. La primera compilación de sombreadores puede tardar varios minutos. Solo se admite una ejecución desde el servidor a la vez.
3. **Ver directo** sigue la misión en curso. **Sesión grabada** vuelve al vídeo sin detener la física. Los dos paneles comparten un solo fotograma y las medidas se actualizan con él. El navegador puede omitir imágenes si se retrasa.
4. Cada misión tiene una carpeta en `salidas/rtx/<sesión>` con parejas JPEG, `datos.ndjson` y `resultado.json`. El registro de arranque está junto a esa carpeta con la extensión `.log`. Si falta una dependencia, revisa ese registro. Si el directorio crece, conserva las sesiones que quieras reproducir.

## Reparto de referencia

| Medida | Valor |
|---|---:|
| Trayecto y tiempo simulado | 21,17 m en 51,00 s |
| Duración de la ejecución medida desde el bucle de control | 52,41 s |
| Frecuencia nominal y efectiva entre barridos | 10 Hz y 10,00 Hz |
| Parejas RGB y barridos registrados | 509 |
| Mediana de retornos válidos hasta 8 m | 2.641 |
| Error horizontal en los portales 27 y 28 | 8,85 cm y 7,31 cm |
| Distancia final al origen | 10,97 cm |
| Inclinación máxima del cuerpo | 5,65° |
| Contactos notificados entre el Go2 y la papelera | 0 |

[Salida](resultados/rtx/salida.jpg) · [Primera entrega](resultados/rtx/entrega1.jpg) · [Esquiva](resultados/rtx/esquiva.jpg) · [Segunda entrega](resultados/rtx/entrega2.jpg) · [Regreso](resultados/rtx/regreso.jpg)

El [análisis temporal](resultados/rtx/frecuencia.json) utiliza marcas monotónicas del proceso entre el primer y el último barrido. El reloj de Isaac avanzó en pasos regulares de 100 ms. En tiempo de producción la mediana fue de 100 ms, el percentil 95 de 130,13 ms y el máximo de 247,48 ms. De 508 intervalos, 46 superaron 110 ms. El valor mostrado en pantalla usa hasta 20 intervalos recientes. Los plazos absolutos permiten recuperar retrasos. El navegador puede omitir fotogramas. Las marcas de inicio del barrido preceden a la pose de cámara en 100 ms. Para repetir el cálculo ejecuta `python verificar_l2.py`. La grabación de 50,9 s cubre los 509 barridos completos, a partir de la primera pareja disponible. El contador de sueltas indica aperturas de los seguros. La verificación de entrega usa las poses finales de las cajas.

[El control](isaac_control.py) utiliza odometría del simulador, el eje conocido de la acera y las posiciones de los portales. La red PPO congelada produce consignas para las doce articulaciones a 50 Hz. PhysX avanza a 200 Hz. Cuatro puntos o más en la zona de paso, entre 0,41 y 0,76 m de altura, activan el rodeo por el lado previsto. La posición de la papelera se usa para montar y medir la escena, y no se pasa al supervisor. Las cámaras RGB sirven para inspección. No hay reconocimiento visual de domicilios ni planificación en calles desconocidas.

[El mecanismo](isaac_carga.py) emplea dos uniones fijas liberables y dos juntas prismáticas con accionamiento limitado a 18 N. La superficie de apoyo se prolongó para evitar que la caja cayera entre la bandeja y el buzón. La malla exterior de la bandeja conserva su diseño original. Los paquetes se dan por entregados si el centro queda a menos de 20 cm en planta, la altura está a menos de 12 mm del objetivo de 43,3 cm y la caja queda erguida. La misión requiere además terminar el regreso a menos de 35 cm, no superar 60° de inclinación y no registrar contacto con la papelera. No se ha certificado el equipo físico.

## Interpretar el LiDAR

[El sensor](isaac_sensores.py) usa el [perfil L2 aproximado](perfil_l2.py). La [ficha de Unitree](https://www.unitree.com/L2/) indica 128.000 muestras/s, 64.000 puntos efectivos/s, barrido circunferencial ajustable de 5,55 Hz y vertical de 216 Hz. La [ficha del Go2](https://shop.unitree.com/products/unitree-go2) especifica 360° × 96° y 5 cm de distancia mínima. El modelo RTX distribuye 16 rayos entre −48° y +48°, con 4.000 disparos de grupo por segundo, un retorno y alcance de 0,05 a 30 m. Son 6.400 rayos por vuelta simulada a 10 Hz. Se ha aproximado la densidad efectiva con una rejilla repetitiva. El patrón real es no repetitivo. Verificar una unidad física requiere capturas con blancos a distancias conocidas, extrínsecos medidos y marcas de tiempo del equipo. Está unido al tronco, 31 cm por delante y 3,8 cm por debajo de su origen. El perfil simula 360° con barridos acumulados de 100 ms. La geometría del cuerpo y los objetos pueden ocultar sectores. No es una calibración del sensor Unitree L2. La referencia usa RTX con Motion BVH desactivado. Isaac avisa de posibles errores durante el movimiento. La opción experimental `MOTION_BVH=1` solicita [compensación de movimiento](https://docs.isaacsim.omniverse.nvidia.com/6.0.1/sensors/isaacsim_sensors_rtx.html) y requiere recompilar sombreadores. No se ha validado esa opción.

El flujo GenericModelOutput entrega azimut, elevación y distancia radial. Se descartan valores no finitos y lecturas exteriores a 8 m. El filtro espacial conserva retornos a más de 32 cm del sensor y entre 8 cm y 1,70 m sobre el suelo. Los sectores frontal (±25°), izquierdo y derecho (de 25° a 90°) muestran mínimos. El mínimo global incluye la parte posterior. Una raya significa que faltan retornos útiles. La nube dibujada es una reducción de hasta 4 m. Las distancias son desde el sensor, no desde el contorno del robot.

En [la serie](resultados/rtx/serie.json), `t` identifica la muestra de control, `t_lidar` el reloj de inicio de barrido y `wall` el tiempo real desde el inicio del bucle. En la referencia hay 100 ms entre los dos primeros relojes. `nube` usa centímetros en coordenadas del sensor. Las distancias del CSV usan metros y los ángulos de rumbo, radianes. El panel incluye la última decisión disponible al capturar la imagen.

## Reproducir y comprobar

Desde la raíz, con las variables anteriores, usa otra terminal y espera a que acabe la ejecución antes de exportar. No lances dos procesos que compartan el fichero de directo.

```bash
unset PYTHONPATH
export OPENBLAS_NUM_THREADS=1
MODO=reparto RUTA=0 CARGA=1 CORRIDA=referencia "$ISAAC_PY" isaac_g01.py
.venv/bin/python evidencias_isaac.py salidas/rtx/referencia
bash validar_isaac.sh
.venv/bin/python -m unittest -q test_isaac_rtx
```

La exportación requiere FFmpeg con libx264, Pillow y fuentes DejaVu Sans. Sustituye la referencia en `resultados/rtx`. RUTA 0, 1 y 2 corresponden a 27–28, 27–29 y 28–29. CARGA 0, 1 y 2 elige 350/550, 450/450 o 550/350 g. Solo la primera ruta y la carga central tienen aquí evidencia RTX completa. El [banco de políticas](validar_isaac.sh) ejecuta PhysX sin cámaras ni láser. Las columnas de muestras a cero en ese banco son intencionadas.

## Inspección, recuperación y transporte

El [adaptador de políticas](isaac_politicas.py) reutiliza los pesos y las maniobras existentes. Para repetir la recuperación con la pata trasera izquierda y exportar el vídeo, usa un identificador de ejecución nuevo, sin espacios.

```bash
unset FISICA
MODO=rescate PATA=RL CORRIDA=recuperacion "$ISAAC_PY" isaac_g01.py
.venv/bin/python evidencias_isaac.py salidas/rtx/recuperacion
```

La exportación de estas tareas escribe en `resultados/rtx/<modo>`. Para cada modo se conservan las dos vistas, el vídeo con telemetría, tres fotos, la serie temporal y el resultado. Puedes consultar la [captura del laboratorio en directo](resultados/rtx/directo40.png).

El [banco de 37 pruebas](resultados/rtx/politicas.csv) usa suelo plano y semilla 1225. En inspección, marcha y transporte se exige terminar a menos de 20 cm de (2,65 m, 0), con altura superior a 22 cm y componente vertical de la gravedad proyectada inferior a −0,9. La inclinación debe superar 60° en las pruebas de caída y mantenerse dentro de ese límite en las demás. Cada fila representa un ensayo individual. Para estimar fiabilidad habría que repetir con otras semillas, superficies y perturbaciones.

- **Inspección**. En `inspeccion` se combinan Silent Walk, Active Inspection y Precision Stop con una fuente virtual de señal. El error final fue de 1,16 cm. En [cortes](resultados/rtx/cortes/sensores.mp4) se interrumpe esa fuente y el error sube a 5,59 cm. El LiDAR sigue funcionando en la grabación.
- **Recuperación**. Se provoca el vuelco con una velocidad angular de 12 rad/s y se limita el par de las tres articulaciones de la pata seleccionada. Con el 55 % disponible, [rescate](resultados/rtx/rescate/sensores.mp4) funcionó en FL y FR (delanteras izquierda y derecha) y RL (trasera izquierda). Falló en RR (trasera derecha). Con `averia` y par cero fallaron las cuatro patas. El vídeo muestra el caso RL al 55 %.
- **Transporte**. Una articulación D6 de PhysX permite oscilar la carga en dos ejes. CARGA 0, 1 y 2 selecciona 0,5, 1 y 2 kg. Las cinco variantes cumplieron el criterio de llegada con 1 kg. El balanceo se mide por separado.

| MODO | Error final | Balanceo máximo |
|---|---:|---:|
| transporte | 2,10 cm | 14,13° |
| amortiguada | 1,73 cm | 17,50° |
| estable | 1,87 cm | 14,14° |
| agil | 4,77 cm | 10,21° |
| [centrado](resultados/rtx/centrado/sensores.mp4) | 4,77 cm | 10,21° |

La variante amortiguada redujo el error pero aumentó el balanceo. Las variantes ágil y centrada dieron el mismo resultado en este recorrido. Estos valores corresponden al banco PhysX y no permiten comparar directamente con las pruebas anteriores de MuJoCo.

## Alcance de la migración

El escenario residencial usa modelos 3D convertidos a USD, materiales e iluminación RTX, sin peatones. Las capturas permiten juzgar la escala y el acabado. Aún se aprecian superficies y objetos de aspecto sintético. Se conservan en MuJoCo la replanificación predictiva en C, los entrenadores originales y los bancos específicos y el gimnasio manual. El reparto de Isaac emplea dos empujadores físicos. No se han reentrenado todas las políticas ni validado en un robot real.


## Políticas transferidas y pruebas de regresión

El selector ofrece 26 modos. Hay 37 ensayos de PhysX sin render para los 25 modos distintos de reparto. Veintiuno llegan al objetivo según el criterio común. La evidencia de reparto se evalúa por separado. Los vídeos previos de rescate, transporte centrado y cortes conservan el perfil anterior de 128 emisores. Los vídeos de reparto y cruce usan el perfil L2 aproximado. Se ha ajustado la altura y distancia de seguimiento, la luz solar rasante, el relleno HDR y la dureza de las sombras. El entorno conserva las mallas residenciales anteriores.

| Modo | Resultado en el banco |
|---|---|
| ppo_altura, silencio, precision, robusta | Errores de 4,07, 4,04, 2,91 y 1,12 cm respectivamente |
| trote, cem, ppo_base | Fuera de tolerancia. Se mantienen como referencias de comparación |
| [cruce](resultados/rtx/cruce/sensores.mp4) | La carga cinemática atraviesa la acera, el Go2 cede el paso y reanuda con 0,78 cm de error |
| tripode | Secuencia articular abierta de la referencia. Fallan las cuatro patas sin par |
| continua | Corrección de estado con las ganancias K aprendidas. Fallan las cuatro patas sin par |

El cruce conoce la posición lateral del carro en PhysX. Es una prueba del supervisor de paso. El rodeo de la papelera sí usa la nube RTX. El [seguimiento articular](isaac_marcha.py) transforma las velocidades al marco de la referencia y limita cada corrección a 0,35 rad. Se anula la corrección de la pata sin par. Las ganancias ajustadas en MuJoCo requieren nueva optimización para las condiciones de caída y contacto en PhysX.

La [telemetría del cruce](resultados/rtx/cruce/telemetria.csv) muestra cuándo frena y reanuda. Los ensayos de banco sin render requieren Isaac Lab para el arranque ligero. La ejecución de reparto se bloquea si se solicita sin sensores. Si falta un barrido durante más de 450 ms simulados se interrumpe el recorrido.


## Descarga sobre la acera

La [planta de descarga](isaac_descarga.py) simula una caja libre con retén, gravedad y contactos. Se usa una pista rígida de 1,10 m con bisagra motorizada y dos guías. El motor de la cinta usa la velocidad superficial de PhysX. Esta simplificación sustituye los rodillos y la extensión telescópica del mecanismo de MuJoCo. Se reutilizan las consignas de postura y las curvas de velocidad. El esfuerzo individual de los rodillos y la recogida telescópica no se modelan. El reparto de dos pedidos sigue usando los empujadores laterales independientes.

El objetivo de estas seis pruebas es dejar una caja de 1,75 kg en (3,35 m, 0). Se exige menos de 20 cm de error, caja apoyada y erguida, robot en pie y sin caída. El rebote es la máxima separación vertical estimada de la caja después del primer apoyo, medida a 50 Hz. Los picos entre observaciones pueden ser mayores.

| Modo | Error | Resultado |
|---|---:|---|
| ventral | 2,50 cm | Entrega válida |
| dorsal | 15,37 cm | Entrega válida |
| [frontal](resultados/rtx/frontal/sensores.mp4) | 10,74 cm | Entrega válida |
| [cinta](resultados/rtx/cinta/sensores.mp4) | 9,81 cm | Entrega válida |
| formatos | 9,81 cm | Entrega válida |
| precision_cinta | 9,81 cm | Entrega válida |

Los tres últimos modos coinciden para esta caja. El [banco por tamaño](validar_formatos_isaac.sh) prueba los pares S y 1 kg, M y 1,75 kg, L y 2,5 kg. Las dimensiones son 110 × 80 × 80, 131 × 99 × 113 y 180 × 140 × 120 mm. [Resultados por formato](resultados/rtx/formatos.csv). Al variar masa y dimensiones juntas no se puede aislar su contribución.

## Percepción del reparto

En el desplegable **Percepción**, la referencia utiliza el LiDAR RTX. Las opciones de profundidad, LiDAR entrenado y fusión aplican los [cuatro parámetros aprendidos](resultados/vision/politica.json) de aviso, anticipación, anchura y salida. La cámara frontal RTX es independiente de las dos cámaras de observación. Su salida de distancia de 200 × 120 se reduce a 40 × 24 rayos. Se proyectan al marco de la acera los puntos de 5 cm a 4 m. La fusión concatena los puntos de ambos sensores y evalúa las zonas de frenado y desvío. Los clics en **Grabación** cambian la sesión, sus dos imágenes, la nube de puntos y sus enlaces de descarga.

Para elegir el sensor desde la terminal usa SENSOR=rtx, SENSOR=lidar, SENSOR=camara o SENSOR=fusion con MODO=reparto. El sensor RTX se registra incluso cuando solo se usa la profundidad para decidir. La altura del obstáculo se usa para elegir entre frenar y rodear. No se clasifica el tipo de objeto.

### Resultados de fusión y formatos

La [misión con fusión](resultados/rtx/fusion/sensores.mp4) completó 21,16 m en 50,48 s simulados, con 503 parejas de imágenes y barridos. La profundidad aportó entre 336 y 960 puntos por imagen, con mediana de 580. La producción media fue de 10,00 Hz entre el primer y el último registro. Los errores fueron 8,85 y 5,84 cm, y el regreso quedó a 9,73 cm. No se registraron contactos con la papelera. Consulta el [CSV sincronizado](resultados/rtx/fusion/telemetria.csv) y el [resultado](resultados/rtx/fusion/resultado.json). Se ha descartado un ensayo preliminar sin profundidad válida. La referencia y la fusión son las dos configuraciones de percepción con evidencia de recorrido completo. Las otras opciones están disponibles para comparar.

En la [prueba de tamaños](resultados/rtx/formatos.csv) se completaron cuatro de seis entregas. Las dos estrategias dejaron erguidas las cajas M y L. La S terminó de lado con ambas estrategias pese a quedar a 14,01 y 12,29 cm del punto solicitado. Los casos M se solapan con el banco de 37 ensayos. El ajuste de la cinta usa una fricción dinámica de 0,21, una consigna máxima de inclinación de 0,45 rad y una transición de velocidad desplazada 50 cm para la pista rígida. El valor de fricción es un supuesto del simulador pendiente de medición. La ejecución con rampa frontal produjo 9,11 Hz de media. Cada vídeo conserva sus propios tiempos y el promedio de 10 Hz de reparto no es una garantía para otras cargas del equipo.

### Límites de la transferencia

Se reutilizan pesos históricos y supervisores, con adaptación a los sensores y mecanismos de PhysX. Quedan fuera de esta versión la búsqueda de planes alternativos del supervisor C, la equivalencia del mecanismo telescópico y una validación de recuperación sin par. La opción de trípode abierto y la de realimentación continua se ofrecen para investigación. No deben usarse como estrategias de rescate fiable. La trayectoria de reparto se controla con el supervisor de Isaac y no reproduce todas las ganancias del controlador de barrio de MuJoCo.

## Recursos del escenario

El logotipo original de Bravo Robots procede del proyecto MicroDuck. La marca conserva sus derechos. El modelo visual del Go2 mantiene la [licencia de Unitree](unitree_go2/LICENSE).

Los siguientes recursos de Poly Haven se distribuyen bajo [CC0](https://polyhaven.com/license).

- [kloofendal 48d partly cloudy puresky](https://polyhaven.com/a/kloofendal_48d_partly_cloudy_puresky)

- [asphalt 02](https://polyhaven.com/a/asphalt_02)

- [concrete pavement 02](https://polyhaven.com/a/concrete_pavement_02)

- [wood table 001](https://polyhaven.com/a/wood_table_001)

- [grass path 2](https://polyhaven.com/a/grass_path_2)

- [red brick 03](https://polyhaven.com/a/red_brick_03)

- [roof tiles 14](https://polyhaven.com/a/roof_tiles_14)

- [fire hydrant](https://polyhaven.com/a/fire_hydrant)

- [street lamp 01](https://polyhaven.com/a/street_lamp_01)

- [potted plant 02](https://polyhaven.com/a/potted_plant_02)

- [shrub 01](https://polyhaven.com/a/shrub_01)

Se añadieron [árboles](https://polyhaven.com/a/island_tree_02), [flores Gazania](https://polyhaven.com/a/flower_gazania), [Heliophila](https://polyhaven.com/a/flower_heliophila), [bancos](https://polyhaven.com/a/painted_wooden_bench) y una [papelera](https://polyhaven.com/a/metal_trash_can) de Poly Haven bajo [CC0](https://polyhaven.com/license).

## Comprobación antes de publicar

El repositorio go2-policy-bench reúne los pesos, sus entrenadores, los bancos históricos y los escenarios de MuJoCo. go2-residential-isaac contiene los activos residenciales, el servidor y las políticas de inferencia que se necesitan para ejecutar el laboratorio de forma autónoma. Los hashes de POLITICAS.json permiten contrastar las copias con el banco. Al cambiar una política se debe regenerar la copia y repetir los ensayos relevantes. El paquete local de Hugging Face contiene el actor PPO de altura, el protocolo de sus observaciones, una entrada de ejemplo, su salida esperada y hashes. Antes de publicar quedan pendientes la validación de los modos experimentales, la licencia de los pesos y los permisos de escritura en los destinos.
