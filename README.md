<a id="readme-top"></a>

<div align="center">

<img src="graficas/12_navegacion_integrada_9_salas.png" alt="Navegación autónoma integrada del robot Marvin por las 9 salas del museo (FM2 + EKF + Look-Ahead)" width="780">

<br><br>

<h1>Navegación Autónoma de Robot Móvil en Museo (FM² + EKF + Look-Ahead)</h1>

***Sistema completo de mapeo C-Space, localización probabilística con Filtro de Kalman Extendido (EKF), planificación global Fast Marching Square (FM²) vs. A\* y seguimiento de trayectorias Look-Ahead para el robot móvil Marvin en Apolo y MATLAB.***

<br>

[![MATLAB](https://img.shields.io/badge/MATLAB-Robotics_%26_Control-0076A8?style=flat-square)](https://www.mathworks.com/products/matlab.html)
[![Apolo](https://img.shields.io/badge/Apolo-Simulador_3D-E65100?style=flat-square)](#entorno-y-mapeo)
[![EKF](https://img.shields.io/badge/Localizaci%C3%B3n-EKF_(Joseph)-6A1B9A?style=flat-square)](#localizacion-ekf)
[![FM2](https://img.shields.io/badge/Planificador-FM%C2%B2_%26_A*-2E7D32?style=flat-square)](#planificacion)
[![LiDAR](https://img.shields.io/badge/Sensor-LiDAR_LMS100_(10_Balizas)-D95319?style=flat-square)](#localizacion-ekf)
[![Look-Ahead](https://img.shields.io/badge/Control-Look--Ahead_Reactivo-1AA096?style=flat-square)](#control-navegacion)

<br>

[Resumen](#resumen) ·
[Entorno y Mapeo](#entorno-y-mapeo) ·
[Planificación (A* vs. FM²)](#planificacion) ·
[Localización EKF](#localizacion-ekf) ·
[Sensibilidad EKF](#sensibilidad) ·
[Control e Integración](#control-navegacion) ·
[Resultados](#resultados) ·
[Estructura](#estructura) ·
[Ejecución](#ejecucion) ·
[Autores](#autores)

</div>

---

<a id="resumen"></a>
## Acerca del Proyecto y Resumen

Este repositorio implementa una arquitectura completa de **navegación autónoma para el robot móvil diferencial `Marvin`** en un entorno de **museo $3 \times 3$ de $28\,\text{m} \times 28\,\text{m}$** (9 salas con vitrinas, pasillos estrechos y puertas) simulado en **Apolo** y gobernado en tiempo real desde **MATLAB**.

El proyecto integra de extremo a extremo los cuatro pilares clásicos de la robótica móvil autónoma, junto con una batería completa de scripts de calibración, sensibilidad y generación automática de gráficas técnicas:

- **Mapeo de ocupación e inflado C-Space (`CrearMapaNavegacion.m`):** parseo automático de la geometría 3D de `MapaMuseo.xml`, rasterización a `0.10 m/celda` e inflado morfológico de seguridad (`0.40 m`).
- **Planificación global comparada (`PlanificadorFM2.m` vs. `PlanificadorAStar.m`):** generación de rutas suaves, centradas y libres de colisión mediante **Fast Marching Square (FM²)** multitramo frente a **A\*** 8-conectado, logrando **2× más holgura mínima** y **−71.4 % de giro acumulado** en el tour de las 9 salas.
- **Calibración experimental y localización EKF (`CalibracionQR_v2.m` + `EKF.m`):** estimación empírica de ruidos de odometría y LiDAR (`LMS100`), modelo de movimiento de punto medio, observación distancia + ángulo frente a **10 balizas reflectantes** con compensación de offset del láser (`Lx = 0.10 m`) y actualización en **forma de Joseph** para estabilidad numérica.
- **Seguimiento reactivo e integración total (`ControladorLookaHead.m` + `NavegarMuseo.m`):** recorrido cerrado autónomo por las **9 salas del museo** (`S1 → S2 → S3 → S6 → S9 → S8 → S7 → S4 → S5 → S1`) con errores RMS de **2.5 cm** tanto en seguimiento de ruta como en localización EKF.

---

<a id="entorno-y-mapeo"></a>
## Entorno del Museo y Mapa de Ocupación (C-Space)

El escenario [`MapaMuseo.xml`](MapaMuseo.xml) define una planta cuadrada de **$28\,\text{m} \times 28\,\text{m}$** distribuida en **9 salas** interconectadas, obstáculos interiores (vitrinas y tabiques) y **10 balizas reflectantes (`LM1`–`LM10`)** con coordenadas conocidas (`FuncionesAux/construirMapaBalizas.m`).

[`CrearMapaNavegacion.m`](CrearMapaNavegacion.m) filtra suelos y techos ($z < 0.15\,\text{m}$ o $z \ge 2.0\,\text{m}$), rasteriza paredes y vitrinas a resolución **`0.10 m/celda`** (`15.6 %` de celdas ocupadas) y aplica una dilatación morfológica de **`0.40 m`** (`radioRobot = 0.35 m` + `margenSeguridad = 0.05 m`), elevando la ocupación C-Space al **`45.4 %`** para tratar al robot como un punto seguro sin colisiones.

<table>
  <tr>
    <td width="46%"><img src="graficas/01_mapa_museo_entorno.png" alt="Entorno del museo 3x3 con 9 salas y 10 balizas reflectantes"></td>
    <td width="54%"><img src="graficas/02_mapa_ocupacion_inflado.png" alt="Mapa de ocupación original frente a mapa inflado C-Space"></td>
  </tr>
  <tr>
    <td align="center"><sub>Entorno 3×3 (28 m × 28 m), 9 salas, posición inicial de Marvin <code>[1.8, 1.5]</code> y 10 balizas (<code>LM1</code>–<code>LM10</code>).</sub></td>
    <td align="center"><sub>Mapa de ocupación original (<code>0.10 m</code>, 15.6 %) y mapa inflado C-Space (radio <code>0.40 m</code>, 45.4 %).</sub></td>
  </tr>
</table>

---

<a id="planificacion"></a>
## Planificación de Trayectorias: A\* vs. Fast Marching Square (FM²)

El repositorio implementa dos planificadores intercambiables mediante *function handle* sobre el mapa inflado:

1. **A\* (`Planificadores/PlanificadorAStar.m`):** búsqueda en rejilla **8-conectada** con heurística euclídea y costes ortogonales/diagonales ($1$ y $\sqrt{2}$). Minimiza distancia sobre la rejilla, pero tiende a pegarse a las esquinas y produce quiebros angulares.
2. **Fast Marching Square — FM² (`Planificadores/PlanificadorFM2.m`):** algoritmo en dos frentes de onda con soporte para destino único o **ruta multitramo**:
   - **Fase 1:** calcula la distancia a obstáculos y genera un mapa continuo de velocidades $W(x, y) \in [0, 1]$ (`distanciaSaturacion = 1.50 m`, `exponenteVelocidad = 1.50`).
   - **Fase 2 y 3:** propaga el potencial de llegada $T_2(x, y)$ con parada temprana (`margenParada = 1.08`) y extrae una trayectoria suave por descenso de gradiente (`pasoGradiente = 0.35`), manteniendo al robot centrado por pasillos y puertas.

<p align="center">
  <img src="graficas/03_fm2_fases_punto_a_punto.png" alt="Fases de Fast Marching Square (W, T2) y comparativa de ruta frente a A*">
  <br>
  <sub>Fases de FM² (mapa de velocidades <i>W</i>, potencial <i>T<sub>2</sub></i> con frentes de onda) y comparación de trayectoria frente a A*.</sub>
</p>

<p align="center">
  <img src="graficas/05_fm2_tour_9_salas.png" alt="Tour completo FM2 por las 9 salas del museo frente a A*">
  <br>
  <sub>Planificación multitramo del tour cerrado por las 9 salas del museo: FM² produce rutas continuas y centradas frente a los zigzags de A*.</sub>
</p>

<p align="center">
  <img src="graficas/06_comparativa_metricas_AStar_vs_FM2.png" alt="Comparativa cuantitativa de métricas entre A* y FM2 en el tour de 9 salas" width="96%">
  <br>
  <sub>Comparativa cuantitativa en el tour de las 9 salas: FM² duplica la holgura mínima (0.82 m vs. 0.41 m), reduce el giro acumulado un 71.4 % y calcula la ruta un 39.5 % más rápido.</sub>
</p>

---

<a id="localizacion-ekf"></a>
## Calibración de Sensores y Localización Probabilística (EKF)

### 1. Calibración empírica (`CalibracionQR_v2.m`)

Antes de lanzar la localización, `CalibracionQR_v2.m` estima en Apolo las matrices de ruido de proceso y observación guardadas en `parametros_calibracion.mat`:
- **Odometría lineal y angular (`N_odo = 100` ensayos por nivel):** obtención de los factores $\alpha_d$ y $\alpha_\theta$ a varias distancias (`~0.52 m`, `~1.02 m`, `~2.02 m`) y velocidades (`0.25` y `0.40 m/s`).
- **LiDAR `LMS100` (`N_sens = 200` lecturas frente a `LM10`):** estimación de varianzas de distancia ($R_{\text{dist}}$) y ángulo ($R_{\text{ang}}$).

### 2. Filtro de Kalman Extendido (`EKF.m`)

El filtro estima el vector de estado $X_k = [x_k,\; y_k,\; \theta_k]^T$ con paso $\Delta t = 0.10\,\text{s}$:
- **Predicción (punto medio):** integra los incrementos odométricos $(\Delta d, \Delta\theta)$ en el ángulo intermedio $\theta_k + \Delta\theta / 2$, propagando $P_{k|k-1} = \Phi P_{k-1} \Phi^T + B Q_k B^T$ con $Q_k = \operatorname{diag}(\alpha_d |\Delta d|,\; \alpha_\theta |\Delta\theta|)$.
- **Corrección por balizas (distancia + ángulo):** proyecta la posición del LiDAR con su desplazamiento físico **`Lx = 0.10 m`** respecto al centro del robot, construye el Jacobiano de observación $H$ para todas las balizas visibles sin oclusión y actualiza la covarianza mediante la **forma de Joseph** garantizando simetría y positividad definida:
  $$P_k = (I - W_k H) P_{k|k-1} (I - W_k H)^T + W_k R_k W_k^T$$

<p align="center">
  <img src="graficas/07_localizacion_real_odo_ekf.png" alt="Localización EKF frente a odometría pura en recorrido teleoperado con oclusión de paredes">
  <br>
  <sub>Validación en recorrido teleoperado (Salas 1–2–3–6–9 con oclusión realista de paredes): el EKF reduce el error RMS de <code>0.101 m</code> (odometría pura con deriva creciente) a <code>0.055 m</code>.</sub>
</p>

---

<a id="sensibilidad"></a>
## Análisis de Sensibilidad del EKF

El script [`Test/Test_sensibilidad.m`](Test/Test_sensibilidad.m) evalúa la robustez del filtro ante variaciones de la covarianza inicial $P_0$, el ruido de proceso $Q$, el ruido de medida $R$, el modelo de observación y la densidad de balizas:

<table>
  <tr>
    <td width="50%"><img src="graficas/08_sensibilidad_P0.png" alt="Sensibilidad del EKF frente a la covarianza inicial P0"></td>
    <td width="50%"><img src="graficas/11_sensibilidad_modelo_y_balizas.png" alt="Sensibilidad del EKF frente al modelo de observación y número de balizas"></td>
  </tr>
  <tr>
    <td align="center"><sub>Influencia de <i>P<sub>0</sub></i> en la convergencia inicial: rígida (<code>10⁻⁵</code>, RMS 0.171 m), equilibrada (<code>0.5</code>, RMS 0.077 m) y abierta (<code>10</code>, RMS 0.049 m).</sub></td>
    <td align="center"><sub>Modelo Distancia+Ángulo con 10 balizas (RMS <code>0.062 m</code>) frente a solo ángulo (<code>0.146 m</code>) y mapa disperso de 4 balizas (<code>0.152 m</code>).</sub></td>
  </tr>
</table>

Las gráficas completas de sensibilidad sobre $Q$ y $R$ también están disponibles en [`graficas/09_sensibilidad_Q.png`](graficas/09_sensibilidad_Q.png) y [`graficas/10_sensibilidad_R.png`](graficas/10_sensibilidad_R.png).

---

<a id="control-navegacion"></a>
## Controlador Look-Ahead y Navegación Integrada

El seguimiento de trayectorias se implementa en [`Controladores/ControladorLookaHead.m`](Controladores/ControladorLookaHead.m) seleccionando en cada iteración el punto de referencia adelantado sobre la ruta a distancia `distanciaLookAhead = 0.30 m`:

| Parámetro de navegación (`NavegarMuseo.m`) | Valor | Comportamiento |
| :--- | :---: | :--- |
| Periodo de muestreo `dt` | `0.10 s` | Bucle EKF + control a `10 Hz` en Apolo |
| Velocidad lineal nominal `velocidadLineal` | `0.30 m/s` | Escalada por $\max(0.35, \cos(e_\theta))$ y frenada a `0.08 m/s` si $d < 0.25\,\text{m}$ |
| Velocidad angular máxima `velocidadAngularMax` | `0.85 rad/s` | Saturación proporcional con `KpAngular = 1.8` |
| Umbral de giro en el sitio `umbralGiro` | `0.65 rad` | Si $|e_\theta| > 0.65\,\text{rad}$, detiene avance ($v = 0$) y rota sobre su eje |
| Radio de llegada `radioLlegada` | `0.15 m` | Condición de waypoint alcanzado para encadenar la siguiente sala |

En la prueba integrada de las **9 salas** (véase la figura de cabecera, [`graficas/12_navegacion_integrada_9_salas.png`](graficas/12_navegacion_integrada_9_salas.png)), `Marvin` completa el circuito cerrado en ~`415 s` simulados sin colisiones, manteniendo un error de seguimiento y de localización EKF de **`0.025 m` RMS**.

---

<a id="resultados"></a>
## Resultados Clave Verificados

| Experimento / Módulo | Métrica | Resultado verificado |
| :--- | :--- | :--- |
| **Mapa C-Space (`MapaMuseo.xml`)** | Dimensiones / Resolución / Ocupación | `28 m × 28 m` · `0.10 m/celda` · `15.6 %` original → `45.4 %` inflado (`r = 0.40 m`) |
| **Planificador A\* (Tour 9 salas)** | Distancia / Holgura mín. / Giro / Tiempo | `111.48 m` · `0.41 m` (media `0.91 m`) · `197.92 rad` · `0.86 s` |
| **Planificador FM² (Tour 9 salas)** | Distancia / Holgura mín. / Giro / Tiempo | `123.38 m` · **`0.82 m`** (media **`1.23 m`**) · **`56.60 rad`** · **`0.52 s`** |
| **Localización teleoperada (160 s)** | Error de posición RMS (Odo vs. EKF) | Odometría pura: `0.101 m` → **EKF (Dist+Áng, 10 balizas): `0.055 m`** |
| **Sensibilidad modelo / balizas** | Error RMS comparativo | **Propuesto (10 balizas): `0.062 m`** · Solo ángulo: `0.146 m` · 4 balizas: `0.152 m` |
| **Navegación integrada (9 salas)** | Error seguimiento / Error EKF | **Seguimiento ruta RMS: `0.025 m`** · **Localización EKF RMS: `0.025 m`** |

---

<a id="estructura"></a>
## Estructura del Repositorio

```text
NavegacionRobotMuseo/
├── README.md                              # Documentación principal del proyecto
├── MapaMuseo.xml                          # Escenario 3D del museo (9 salas y 10 balizas) para Apolo
├── parametros_calibracion.mat             # Parámetros calibrados (alpha_d, alpha_th, R_dist, R_ang)
├── CalibracionQR_v2.m                     # Calibración empírica de odometría y LiDAR LMS100
├── CrearMapaNavegacion.m                  # Rasterización del XML e inflado morfológico C-Space
├── EKF.m                                  # Filtro de Kalman Extendido (punto medio + Joseph)
├── NavegarMuseo.m                         # Navegación secuencial completa por una lista de waypoints
├── ejecutarNav_Plani_EKF.m                # Script interactivo: destino [x y] o tour automático de 9 salas
├── PruebaConexion.m                       # Verificación de comunicación MATLAB ↔ Apolo
├── Planificadores/
│   ├── PlanificadorFM2.m                  # Fast Marching Square (destino único y multitramo)
│   └── PlanificadorAStar.m                # A* en rejilla 8-conectada con heurística euclídea
├── Controladores/
│   └── ControladorLookaHead.m             # Controlador Look-Ahead con giro en el sitio y frenado
├── FuncionesAux/                          # Lectura XML, balizas, conversiones m↔px, waypoints y utilidades
├── Plots/
│   ├── GenerarGraficasMemoria.m           # Generador automático de las 12 figuras técnicas
│   ├── PlotFM2.m / PlotAstar.m            # Visualización de frentes de onda, rutas y comparativas
│   └── PlotMapaXml.m / PlotMapaOcupacion.m# Visualización del entorno y C-Space
├── Test/
│   ├── TestMuseoTotal.m                   # Lanzador principal del tour completo por las 9 salas
│   ├── Test_FM2.m / Test_Planificador.m   # Pruebas unitarias y comparativas de planificadores
│   ├── Test_localizacion.m                # Validación de EKF frente a odometría pura
│   ├── Test_sensibilidad.m                # Experimentos de sensibilidad (P0, Q, R, modelo y balizas)
│   └── Test_Navegacion.m                  # Pruebas de integración en lazo cerrado
└── graficas/                              # Figuras técnicas exportadas (01..12)
```

---

<a id="ejecucion"></a>
## Requisitos y Cómo Ejecutar

### Requisitos

- **MATLAB** (con *Image Processing Toolbox* para `imdilate` / `strel` / `poly2mask`).
- **Simulador Apolo** con el mundo [`MapaMuseo.xml`](MapaMuseo.xml) cargado y los wrappers de MATLAB de Apolo (`apoloUpdate`, `apoloMoveMRobot`, `apoloGetOdometry`, etc.) en el `path`.

### Pasos de ejecución

1. **Abrir el entorno en Apolo** cargando `MapaMuseo.xml` y comprobar la conexión desde MATLAB:
   ```matlab
   PruebaConexion
   ```
2. *(Opcional)* **Recalibrar odometría y LiDAR** para regenerar `parametros_calibracion.mat`:
   ```matlab
   CalibracionQR_v2
   ```
3. **Ejecutar navegación autónoma interactiva** (pide destino `[x y]` o pulsa `Enter` para el tour completo de las 9 salas):
   ```matlab
   ejecutarNav_Plani_EKF
   ```
4. **Lanzar el tour completo de 9 salas** (`FM² + EKF + Look-Ahead`, o cambiar a `@PlanificadorAStar` / `PuntosTotalMuseo()`):
   ```matlab
   run('Test/TestMuseoTotal.m')
   ```
5. **Regenerar las gráficas de análisis y sensibilidad:**
   ```matlab
   run('Plots/GenerarGraficasMemoria.m')
   ```

---

<a id="autores"></a>
## Autores

Proyecto desarrollado por:

- **Germán R. V.** ([@germanrv20](https://github.com/germanrv20))
- **Fernando Martín** ([@FernandoMartin02](https://github.com/FernandoMartin02))

<p align="right"><a href="#readme-top">↑ Volver arriba</a></p>
