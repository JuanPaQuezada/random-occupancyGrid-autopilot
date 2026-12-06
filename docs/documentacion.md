# Documentación del proyecto

## Portada

**Nombre del proyecto:** Random Occupancy Grid Autopilot

**Asignatura:** Estructuras de Datos y Algoritmos de Grafos

**Fecha:** 10 de diciembre de 2026

**Integrantes:** Pendiente

**Responsabilidades:** Pendiente

---

## 1. Nombre del proyecto

**Random Occupancy Grid Autopilot** es un sistema de navegación autónoma que representa el entorno mediante una cuadrícula estocástica, genera obstáculos, calcula rutas y realiza replanteamiento dinámico con D* Lite.

## 2. Integrantes y responsabilidades

| Integrante | Responsabilidades |
|---|---|
| Pendiente | Pendiente |

## 3. Descripción de la problemática

El proyecto aborda el problema de permitir que un robot móvil encuentre una ruta segura dentro de un entorno desconocido o generado aleatoriamente. Los obstáculos pueden aparecer durante el recorrido y obligar al sistema a actualizar el camino sin iniciar necesariamente toda la planificación desde cero.

El repositorio **no implementa actualmente** la problemática completa de movilidad y atención de emergencias urbanas descrita en la asignación. No contiene hospitales, estaciones de bomberos, ambulancias, incidentes, zonas urbanas ni asignación de recursos. Por tanto, esta documentación describe honestamente el alcance real: navegación autónoma en una cuadrícula de ocupación 50 × 50.

En este contexto, la problemática se expresa como:

- Seleccionar una ruta desde el origen `(0,0)` hasta el destino `(49,49)`.
- Evitar celdas ocupadas.
- Mantener, cuando sea posible, distancia respecto de las paredes.
- Detectar obstáculos nuevos durante el recorrido.
- Recalcular o reparar incrementalmente la ruta.
- Guiar al TurtleBot3 por la ruta mediante velocidades de giro y avance.

## 4. Objetivo general

Diseñar e implementar un sistema de navegación autónoma que genere un entorno aleatorio, encuentre una ruta válida y replantee dinámicamente dicha ruta al detectarse obstáculos.

## 5. Objetivos específicos

- Representar el entorno mediante una cuadrícula de ocupación.
- Generar obstáculos reproducibles o aleatorios mediante una función de spatial hashing.
- Construir corredores transitables con Kruskal y la estructura disjoint-set.
- Calcular rutas iniciales mediante A* o D* Lite.
- Mantener una distancia preferente respecto de obstáculos.
- Detectar obstáculos dinámicos mediante una representación visual simulada.
- Publicar el mapa y la ruta mediante topics ROS.
- Hacer que un controlador siga los waypoints publicados.
- Verificar el comportamiento con casos simples, con obstáculos y sin solución.

## 6. Planeación y distribución de actividades

| Actividad | Responsable | Estado |
|---|---|---|
| Definición del problema y objetivos | Pendiente | Pendiente |
| Diseño del modelo de mapa y cuadrícula | Pendiente | Pendiente |
| Implementación de generación de obstáculos y corredores | Pendiente | Pendiente |
| Implementación de A* y D* Lite | Pendiente | Pendiente |
| Integración con ROS y RViz | Pendiente | Pendiente |
| Implementación del detector de obstáculos | Pendiente | Pendiente |
| Diseño e ejecución de pruebas | Pendiente | Pendiente |
| Documentación y preparación de la defensa | Pendiente | Pendiente |
| Cronograma con fechas y seguimiento | Pendiente | Pendiente |

**Cronograma:** pendiente de completar por el equipo.

## 7. Justificación de la utilización de grafos

La cuadrícula se puede interpretar como un grafo implícito:

- Cada celda libre es un vértice.
- Dos celdas adyacentes vertical u horizontalmente están conectadas por una arista.
- El coste base de una celda libre es `1.0`.
- Las celdas ocupadas tienen coste infinito y no pueden atravesarse.
- Los vértices de inicio y destino son `(0,0)` y `(49,49)`.

Esta representación permite aplicar algoritmos de búsqueda y actualización de rutas. Además, Kruskal utiliza un grafo completo entre un conjunto de puntos representativos del mapa para encontrar conexiones entre componentes.

El proyecto sí usa grafos y estructuras relacionadas, pero no representa una red vial urbana ni incorpora los grafos completos asociados a emergencias urbanas.

## 8. Modelado del entorno y sus conexiones

### Elementos del modelo

- **Cuadrícula:** 50 filas × 50 columnas.
- **Resolución:** 0.5 metros por celda.
- **Origen del mapa:** `(-12.5, -12.5)` metros.
- **Centro de una celda:** `-12.5 + (x + 0.5) * 0.5`.
- **Origen:** celda `(0,0)`.
- **Destino:** celda `(49,49)`.
- **Celda libre:** coste `1.0` y ocupación publicada como `0`.
- **Celda ocupada:** coste infinito y ocupación publicada como `100`.

### Vecinos

Cada celda se conecta con sus vecinos superior, inferior, izquierdo y derecho. El proyecto no utiliza movimientos diagonales.

### Modelado de obstáculos

Cuando el detector identifica un obstáculo, `stocasticMapROS.py` convierte su posición mundial a una celda mediante:

```text
grid_x = floor((world_x + 12.5) / 0.5)
grid_y = floor((world_y + 12.5) / 0.5)
```

El resultado se limita a los rangos válidos de la cuadrícula.

## 9. Descripción de los datos utilizados

### Datos de origen

La generación del mapa utiliza:

- Dimensiones: 50 × 50.
- Densidad configurada en el nodo ROS: `0.3`.
- Semilla inicial: `42` en la clase `Map`.
- Semilla dinámica: reemplazada por `time.thread_time_ns() // 100` en `generate_map()`.
- Punto inicial: `(0,0)`.
- Punto objetivo: `(49,49)`.
- Número de puntos muestreados por Kruskal: 10.

Los datos no provienen de una ciudad real ni de OpenStreetMap. Se generan de forma programática y sirven como entorno simulador. La semilla dinámica hace que cada ejecución tenga una distribución potencialmente distinta.

### Servicios o ubicaciones urbanas

En el estado actual no existen datos de:

- hospitales,
- estaciones de bomberos,
- estaciones de ambulancias,
- zonas de atención,
- incidentes,
- capacidades de recursos,
- restricciones de asignación.

Estos datos deben agregarse si se adapta el proyecto a la problemática de emergencias urbanas.

## 10. Algoritmos implementados y su funcionamiento

### 10.1 Spatial hashing

**Archivo:** `src/mazeMapping.py`

`space_hashing` divide las coordenadas en bloques de 4 × 4 y genera una cadena basada en las coordenadas del bloque y la semilla. Después aplica CRC32 y compara el residuo con la densidad configurada.

**Resultado:** una celda recibe coste infinito u `1.0` de manera determinista para una semilla dada.

### 10.2 Kruskal

**Archivo:** `src/mazeMapping.py`

El método `kruskal()`:

1. Incluye inicio y destino.
2. Muestrea ocho puntos aleatorios adicionales, hasta completar diez puntos.
3. Construye todas las aristas posibles entre esos puntos.
4. Ordena las aristas por distancia Manhattan.
5. Las agrega si sus componentes todavía están desconectados.
6. Usa `find` con compresión de ruta para localizar componentes.
7. Usa `carve_corridor` para abrir trayectorias horizontales y verticales.

### 10.3 Uniones disjuntas

**Archivo:** `src/mazeMapping.py`

La implementación interna de `parent` y `find` representa una estructura disjoint-set. Permite saber si dos puntos pertenecen a la misma componente y evitar agregar una arista redundante.

### 10.4 BFS / Brushfire

**Archivo:** `src/pathfinding_engine.py`

`bushfire_distance_bfs` calcula una transformación de distancia desde todas las paredes. Inicializa la cola con los obstáculos y propaga el nivel de distancia hacia las celdas transitables.

Este método es una BFS multi-origen, pero no se utiliza como búsqueda de ruta independiente.

### 10.5 A*

**Archivo:** `src/pathfinding_engine.py`

A* usa:

- cola de prioridad por `g + h`,
- heurística Manhattan,
- movimientos ortogonales,
- coste de celda,
- penalización por cercanía a paredes,
- lista cerrada basada en el coste acumulado.

A* favorece rutas que conservan al menos una celda libre alrededor del punto candidato.

### 10.6 D* Lite

**Archivo:** `src/d_star_lite.py`

D* Lite mantiene los valores `g` y `rhs` de cada celda y una cola de prioridad. Al detectar un obstáculo, `update_obstacle` cambia el coste de la celda, actualiza vértices cercanos y vuelve a calcular los vértices inconsistentes.

El método `get_path()` reconstruye una ruta desde la posición actual hasta el objetivo siguiendo el vecino con menor coste.

### 10.7 Detección visual simulada

**Archivo:** `simulation/vision_detector.py`

El algoritmo crea una imagen sintética de 640 × 480, convierte BGR a HSV y usa un intervalo de color naranja. Después encuentra contornos y reporta una detección cuando el área supera 500 píxeles.

### 10.8 Seguimiento de ruta

**Archivo:** `simulation/autopilot_follower.py`

El seguidor aplica un controlador proporcional:

- calcula distancia al siguiente waypoint,
- calcula el ángulo objetivo,
- limita la velocidad angular a `±3.5`,
- gira en el sitio si la diferencia angular supera 0.4 rad,
- limita la velocidad lineal a `0.85`.

### 10.9 Algoritmos no implementados

La versión actual no implementa las siguientes opciones solicitadas por la asignación:

- DFS como recorrido independiente,
- BFS como recorrido de ciudad independiente,
- componentes conexas o fuertemente conexas,
- Kosaraju o Tarjan,
- Dijkstra,
- Bellman-Ford,
- Floyd-Warshall,
- verificación general de si el grafo es árbol,
- Prim, excepto el uso de Kruskal,
- grafos bipartitos,
- pareos,
- Teorema de Hall,
- Hopcroft-Karp,
- algoritmo húngaro.

## 11. Análisis de complejidad Big-O

Sea `V = w × h` el número de celdas, `E` el número de aristas del grafo implícito y `k = 10` el número de puntos usados por Kruskal.

### Spatial hashing

El cálculo de una celda revisa operaciones constantes. Si se generan `V` celdas:

- Temporal: `O(V)`.
- Espacial: `O(V)` para almacenar la cuadrícula.
- n representa el número de celdas.

### Kruskal

El método construye aproximadamente `k(k-1)/2` aristas y las ordena. En el proyecto, `k` es fijo, pero se puede expresar por generalización:

- Temporal: `O(k² + k log k)` para construir y ordenar hasta `k²/2` aristas.
- Espacial: `O(k² + k)` para puntos, aristas y la estructura disjoint-set.
- n representa el número de puntos representativos.
- El tamaño de la cuadrícula no controla directamente el coste de esta implementación, aunque el número de puntos sí.

### BFS / Brushfire

- Temporal: `O(V)`.
- Espacial: `O(V)`.
- n representa el número de celdas.
- Cada celda libre se procesa una vez y se almacena en una cola y una matriz de distancias.

### A*

- Temporal en el peor caso: `O(E + V log V)` con cola de prioridad eficiente.
- Espacial: `O(V)`.
- n representa el número de celdas del mapa.
- El coste depende de las expansiones, de las operaciones de heap y de las matrices auxiliares.
- En un entorno abierto puede expandir menos celdas que en un laberinto con muchos obstáculos.

### D* Lite

- Temporal por inserciones y actualizaciones: depende de los vértices afectados y puede expresarse, de manera conservadora, como `O(V log V)` por replanificación.
- Espacial: `O(V)` para cuadrículas `g`, `rhs`, cola y mapa.
- n representa el número de celdas.
- Los cambios sucesivos suelen permitir reparar parte del estado en lugar de recalcular todas las rutas.

### Controlador del autopilot

- Temporal por iteración: `O(1)` más `O(w)` si se debe actualizar el índice de waypoint.
- Espacial: `O(w)` para conservar los waypoints.
- n representa el número de waypoints de la ruta.

## 12. Casos de prueba y resultados

### Pruebas compartidas de planificadores

`test/test_algorithms.py` usa pytest y una parametrización común para A* y D* Lite.

#### Caso simple

- Mapa: 6 × 7 sin obstáculos.
- Inicio: `(1,1)`.
- Destino: `(5,4)`.
- Comprobación: el resultado debe comenzar en inicio, terminar en destino y tener distancia Manhattan mínima.
- Resultado esperado: 8 posiciones, considerando la celda inicial y final.

#### Caso con edificios

- Mapa: 20 × 20.
- Cuatro bloques rectangulares representan obstáculos.
- Inicio: `(1,1)`.
- Destino: `(18,18)`.
- Comprobación: ruta no vacía, dentro de la cuadrícula, libre de obstáculos y con movimientos unitarios.

#### Caso límite

- Mapa: 1 × 1.
- Inicio y destino: `(0,0)`.
- Resultado esperado: `[(0,0)]`.

#### Caso sin solución

- Mapa: 7 × 7.
- Una pared vertical llena toda la columna x = 3.
- Inicio: `(1,3)`.
- Destino: `(5,3)`.
- Resultado esperado: ruta vacía.

### Pruebas manuales adicionales

- `test/generatorMaze_terminal.py`: genera e imprime un mapa 50 × 50.
- `test/test_pathfinding.py`: genera un mapa con densidad `0.3` y ejecuta A* entre `(0,0)` y `(49,49)`.
- `test/test_moreHardnessRate_Maze.py`: genera un ejemplo con densidad `0.6` y un valor de dureza `0.7`.

Los resultados exactos de los mapas generados pueden variar porque `generate_map()` reemplaza la semilla por una semilla temporal.

### Ejecución de las pruebas

```bash
python3 -m pytest test/test_algorithms.py -v
```

No se incluyó una carpeta `/tests/` ni un directorio `/data/` con datos versionados. La estructura actual usa `test/`, por lo que se recomienda reorganizarla para ajustarse al formato solicitado por la asignación.

## 13. Interpretación de los resultados

El sistema puede encontrar rutas válidas en cuadrículas pequeñas y evita obstáculos mediante A* y D* Lite. Los casos de prueba permiten comprobar que:

- El punto inicial y el objetivo se conservan.
- Ningún movimiento salta dos celdas.
- Ninguna ruta atraviesa una celda ocupada.
- Cuando no existe solución, el algoritmo no devuelve una ruta falsa.

En el contexto del proyecto, los resultados representan el desplazamiento de un robot dentro de un entorno simulado. A* puede ser útil para obtener una ruta inicial con una penalización adicional por cercanía a las paredes. D* Lite permite actualizar el conocimiento después de detectar obstáculos.

Sin embargo, no permite todavía interpretar tiempos reales de traslado, asignar ambulancias, verificar componentes desconectadas de una ciudad real ni comparar costos de infraestructura urbana.

## 14. Propuestas de mejora para la problemática

### Mejoras cercanas al repositorio actual

- Reorganizar el mapa como una estructura de grafo reutilizable.
- Hacer que densidad y dureza sean parámetros externos configurables.
- Permitir establecer semilla para obtener resultados reproducibles.
- Agregar pruebas unitarias de Kruskal, spatial hashing y replanificación.
- Crear un generador de datos urbano como JSON o CSV.
- Añadir `/tests/` y `/data/` siguiendo la estructura solicitada.
- Agregar `requirements.txt` o `pyproject.toml`.
- Mostrar métricas como distancia recorrida, celdas exploradas y tiempo de ejecución.

### Adaptación a emergencias urbanas

- Modelar ubicaciones reales como vértices y calles como aristas dirigidas o no dirigidas.
- Agregar hospitales, estaciones de bomberos y ambulancias.
- Implementar BFS, DFS y componentes conectadas.
- Implementar Dijkstra, teniendo en cuenta pesos positivos de distancia o tiempo.
- Implementar Kruskal o Prim para infraestructura mínima.
- Representar brigadas y zonas mediante grafos bipartitos.
- Implementar un algoritmo de pareos o asignación con costos.
- Identificar zonas desconectadas y comparar alternativas ante cambios de tránsito o cierres.

## 15. Conclusiones

El proyecto actual integra generación estocástica de mapas, Kruskal, disjoint-set, A*, D* Lite, deteción visual simulada y control de un robot móvil dentro de ROS y RViz. Su código demuestra varias estructuras y algoritmos de grafos aplicados a navegación autónoma.

El alcance real no coincide todavía con el sistema integral de atención de emergencias descrito en la consigna. En particular, faltan representaciones urbanas, al menos quince ubicaciones y veinticinco conexiones, hospitales y estaciones, múltiples algoritmos de recorridos y componentes, asignación de recursos y pruebas específicas de ese dominio.

La documentación debe presentarse como una descripción honesta del proyecto existente y no atribuirle algoritmos o datos que no están implementados.

## 16. Bibliografía y fuentes de datos

### Documentación técnica consultada

- Open Robotics. ROS 1 Noetic Documentation.
- TurtleBot3 e-Manual: <https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/>
- OpenCV Documentation: <https://docs.opencv.org/>.
- NumPy Documentation: <https://numpy.org/doc/>.
- Python Documentation: <https://docs.python.org/3/>.
- Docker Documentation: <https://docs.docker.com/>.

### Técnicas y algoritmos

- Hart, P. E., Nilsson, N. J. y Raphael, B. (1968). A Formal Basis for the Heuristic Determination of Minimum Cost Paths. A*, IEEE Transactions on Systems Science and Cybernetics.
- Koenig, S. y Likhachev, M. (2002). D* Lite. AAAI.
- Cormen, T. H., Leiserson, C. E., Rivest, R. L. y Stein, C. Introduction to Algorithms.
- Tarjan, R. E. Data Structures and Network Algorithms.

### Fuentes de datos

- Los datos utilizados son generados de forma sintética por `Map.generate_map()`.
- No se utilizaron datos reales de una ciudad.
- No se consultaron fuentes públicas de ubicación, hospitales o servicios de emergencia.
- El modelo STL `roadster.stl` se utiliza únicamente como representación visual de un obstáculo dinámico.

## 17. Recursos tecnológicos

- Python 3.
- ROS Noetic.
- RViz.
- TurtleBot3 Fake Node.
- Docker.
- NumPy.
- OpenCV.
- pytest.
- Pygame, usado únicamente por una interfaz experimental no integrada al flujo principal.

## 18. Cómo ejecutar el proyecto

```bash
chmod +x run_sim.sh
./run_sim.sh
```

Para construir explícitamente la imagen:

```bash
docker build -t stochastic-maze-autopilot:noetic .
./run_sim.sh
```

### Pruebas

```bash
python3 -m pytest test/test_algorithms.py -v
```

## 19. Limitaciones conocidas

- `main.py` está vacío.
- `hardness_rate` se recibe en `Map`, pero no modifica el comportamiento actual.
- La interfaz Pygame no está integrada con ROS.
- La semilla de ejecución es dinámica y dificulta comparar resultados.
- No existe integración con mapas de ciudades reales.
- No existen módulos de asignación de ambulancias o brigadas.
- No existe un Catkin package propio; el repositorio ejecuta scripts dentro de un entorno con paquetes externos.
