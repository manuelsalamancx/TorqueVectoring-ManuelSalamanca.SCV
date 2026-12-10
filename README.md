# Torque Vectoring · Monoplaza FSD con un motor en cada rueda

**Sistemas de Control de Vehículos · Proyecto final**
Manuel José Salamanca Tejada · Grado en Ingeniería Electrónica, Robótica y Mecatrónica · Universidad de Málaga · 2026/27

Proyecto individual de la asignatura: partiendo del monoplaza autónomo de las prácticas (P1–P5, modelo de bicicleta), se profundiza en el **modelo del vehículo y su control de estabilidad**: un **modelo de 4 ruedas con un motor independiente en cada una** y un **controlador de vectorización de par (torque vectoring, TV)** que reparte el par entre las ruedas para que el coche gire como pide el volante. El coche se pone a competir en las cuatro pruebas de la competición UMA-FSD contra el modelo base de las prácticas.

---

## Estructura del repositorio

```
Proyecto1/
├── Coche.m              ← el coche: parámetros + todos sus módulos (un solo archivo)
├── Simulaciones.mlx     ← las pruebas E1–E4, gráficas y animaciones
├── Simulaciones.m       ← copia en texto de Simulaciones.mlx (para leerla en GitHub)
├── Monoplaza_base.mlx   ← versión anterior de trabajo (historial)
└── Monoplaza_base.m
```

## Cómo se ejecuta

1. Abrir MATLAB en la carpeta `Proyecto1/` (`Coche.m` y `Simulaciones.mlx` tienen que estar juntos).
2. Abrir `Simulaciones.mlx` y ejecutar la **sección 0** (carga el coche: `coche = Coche();`).
3. Ejecutar la prueba que se quiera (secciones 1–7). Las animaciones (secciones 4 y 5b) necesitan antes su prueba.

Para cambiar el coche se edita **solo `Coche.m`**: lo usan todas las pruebas.

```matlab
coche = Coche();                         % parámetros (coche.p, coche.ctrl) y módulos
z = coche.modeloTV(z, [Fx; delta], coche.p, dt);   % un paso del coche con TV
```

---

## El coche (`Coche.m`)

Al coche solo le entran **la trayectoria** (la línea central del circuito, como en la P4) y **su estado** (real en E1–E3; estimado con GPS + IMU + EKF en el E4b). Con eso decide todo él solo:

```
 línea central ──► perfilVelocidad ──► v_ref en cada punto              (una vez, antes de salir)

 estado ──┬──► controlLateral  (Pure Pursuit)          ──► δ   volante
          ├──► controlPI       (feedforward + PI)      ──► Fx  empuje total
          └──► controlTV       (P sobre la guiñada)    ──► Mz  momento de vectorización
                                       │
                 pasoDinamico4R: Fx repartido según el agarre de cada rueda + Mz ──► 4 motores
```

| Módulo | Qué hace |
|---|---|
| `pasoDinamico4R` | Modelo dinámico de 4 ruedas: transferencia de carga longitudinal y lateral, deriva y fuerza lateral de cada rueda (neumático lineal), reparto del empuje según el agarre que le queda a cada rueda, vectorización y círculo de fricción por rueda. |
| `controlTV` | Compara la guiñada real `r` con la que pide el volante, `r_ref = vx·tan(δ)/L` (limitada a `μg/vx`), y pide `Mz = Kr·(r_ref − r)`, saturado a `Mz_max`. |
| `filtroTV` | Filtro paso bajo de primer orden sobre `Mz` para trabajar con sensores con ruido. |
| `controlPI` | Control de velocidad único para todas las pruebas: feedforward (`m·a_ref` + aire + rodadura) + PI con anti-windup. |
| `perfilVelocidad` | Planificación: radio de cada curva, `v = √(k·μ·g·R)` y pasadas hacia atrás/delante con el círculo de fricción. |
| `planificarVelocidad` | Lo mismo para una curva de radio constante (skidpad). |
| `controlLateral` | Pure Pursuit de la P4.|
| `controlACC` | ACC de la P3. |
| `estimadorEstado`, `frenadoEmergencia` | EKF (GPS + IMU) y frenada de emergencia por TTC de la P5. |

## Las pruebas (`Simulaciones.mlx`)

Compiten tres coches: **Bici (P2)** (referencia de las prácticas), **4 ruedas** (mi modelo sin TV) y **4 ruedas + TV**.

| Sección | Prueba | Escenario |
|---|---|---|
| 1 | **E1 · Aceleración**: 75 m y frenada hasta parar dentro de la caja | P1 |
| 2–4 | **E2 · Skidpad en 8** (reglamento FS: 2 vueltas a la derecha, 2 a la izquierda; tiempo = media de la 2.ª y la 4.ª), barrido de agresividad y animación | P2 + P4 |
| 5–5b | **E3 · Autocross + Trackdrive**: 1 + 10 vueltas a un circuito de ~400 m con horquilla tras recta larga; animación de la carrera | P4 |
| 6 | **E4a · ACC**: seguimiento de un líder | P3 |
| 7 | **E4b · Parada de emergencia** con sensores reales (GPS + IMU + EKF) y TTC | P5 |

---

## Revisión de la literatura

**Modelado y dinámica del vehículo.** El modelo de bicicleta dinámico, el neumático lineal con rigidez de deriva y las ecuaciones de guiñada siguen a Rajamani [1], bibliografía básica de la asignatura. De ahí salen también la transferencia de carga por momentos en el CG y el círculo de fricción de cada rueda que usa el modelo de 4 ruedas.

**Torque vectoring.** En vehículos eléctricos con motores independientes, el TV genera un momento de guiñada directo repartiendo par entre ruedas. De Novellis et al. [3] comparan varias estructuras de control de guiñada (feedforward + PID convencional o adaptativo frente a sliding mode de segundo orden) y concluyen que todos los controladores  cambian significativamente el comportamiento subvirador frente al vehículo sin control; los basados en PID dan muy buen resultado en régimen permanente y transitorio, y los de sliding mode son más robustos a variaciones de parámetros. La estructura habitual —generador de `r_ref` a partir del volante y la velocidad, controlador de alto nivel sobre el error de guiñada y reparto de par a las ruedas— es la que se usa en este proyecto (control P con saturación y referencia limitada por la adherencia).Se utiliza esa misma estructura de controlador de guiñada pero con un controlador P, y se estima la K, a través de un barrido.

**Planificación de velocidad.** El perfil de velocidad con límite por curvatura y pasadas hacia delante y hacia atrás respetando el círculo de fricción es el método de Kapania, Subosits y Gerdes [7], que obtienen el perfil de velocidad de tiempo mínimo para un camino dado mediante un esquema de integración hacia delante y hacia atrás, muestran el control longitudinal con feedforward de la aceleración del perfil y el círculo de tracción para conducir en el límite, idea en la que se basa el `controlPI` con `a_ref`.

### Referencias

1. R. Rajamani, *Vehicle Dynamics and Control*, 2.ª ed. Springer, 2012.
3. L. De Novellis, A. Sorniotti, P. Gruber, A. Pennycott, "Comparison of Feedback Control Techniques for Torque-Vectoring Control of Fully Electric Vehicles", *IEEE Transactions on Vehicular Technology*, 63(8), 3612–3623, 2014. doi:10.1109/TVT.2014.2305475
7. N. R. Kapania, J. Subosits, J. C. Gerdes, "A Sequential Two-Step Algorithm for Fast Generation of Vehicle Racing Trajectories", *ASME Dynamic Systems and Control Conference*, 2016. arXiv:1902.00606
8. K. Kritayakirana, J. C. Gerdes, "Autonomous vehicle control at the limits of handling", *Int. J. Vehicle Autonomous Systems*, 10(4), 271–296, 2012.

---

## Limitaciones y trabajo futuro

- El coche conoce el coeficiente de adherencia μ; en la realidad habría que estimarlo.
- La línea central se da completa desde el principio (como en P4/P5). En un autocross real habría que planificar con lo que ven los sensores o mapear el circuito en una vuelta de reconocimiento (puntos medios entre conos).
- Control del TV proporcional; posibles mejoras: feedforward de `Mz`, PI, control de deriva del vehículo o asignación óptima del par.
