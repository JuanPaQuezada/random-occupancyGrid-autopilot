# Documentación del proyecto

## Portada

**Nombre del proyecto:** Random Occupancy Grid Autopilot

**Asignatura:** Estructuras de Datos y Algoritmos de Grafos

**Profesor:** Miguel Angel Meza De Luna

**Fecha:** 6 de diciembre de 2026

**Integrantes:** 

- Axel Armando Belin Castorena
- Ian Christopher Hernandez Mera
- Brandon Alejandro Herrera Rodriguez
- Juan Pablo Quezada Jimenez 
- Jonathan Eduardo Rodriguez Perez

---

## 1. Nombre del proyecto

**Random Occupancy Grid Autopilot** es un prototipo de navegación autónoma para estudiar el desplazamiento de una unidad móvil en un entorno urbano esquemático. Representa calles y zonas transitables con una cuadrícula estocástica, genera obstáculos y calcula o repara rutas con D* Lite cuando la percepción simulada identifica un bloqueo durante el trayecto.

## 2. Integrantes y responsabilidades

| Integrante | Responsabilidades |
|---|---|
| Axel Armando Belin Castorena | Colaboró con Juan Pablo en la implementación de A* y D* Lite. A* busca rutas con heurística Manhattan, movimientos ortogonales y penalizaciones por cercanía a obstáculos; D* Lite permite reparar la ruta cuando cambia el mapa. También diseñó y ejecutó pruebas para validar rutas óptimas en mapas libres, evitar obstáculos, resolver el caso de una cuadrícula de 1 × 1 y devolver una ruta vacía cuando no existe solución. |
| Ian Christopher Hernandez Mera | Colaboró en la definición del problema y los objetivos del proyecto, participó en la toma de decisiones sobre el alcance de la demostración y los criterios de navegación del sistema, y estuvo a cargo de la organización de la documentación y la preparación de la defensa. También aportó ideas como representar la cuadrícula como un grafo, distinguir las rutas calculadas antes y después de una detección y presentar ejemplos visuales que comparen el recorrido con obstáculos y sin ellos. |
| Brandon Alejandro Herrera Rodriguez | Colaboró en el diseño del modelo de mapa y cuadrícula y participó en la toma de decisiones sobre la generación estocástica, los corredores transitables y la distribución de las actividades. Estuvo a cargo del cronograma, las fechas y el seguimiento del equipo. También aportó ideas como utilizar una semilla reproducible para generar cada mapa, reservar corredores garantizados para conservar rutas válidas y diferenciar visualmente las celdas libres, ocupadas y recalculadas. |
| Juan Pablo Quezada Jimenez | Lideró la definición del problema y los objetivos, el diseño del modelo de mapa y cuadrícula, la generación de obstáculos y corredores, la implementación de A* y D* Lite, la integración con ROS y RViz y el detector de obstáculos con OpenCV. También propuso e implementó ideas para mejorar el sistema: generar mapas pseudoaleatorios con una semilla dinámica y spatial hashing; conectar zonas transitables con corredores construidos mediante Kruskal y disjoint-set; y favorecer rutas con mayor separación de obstáculos mediante penalizaciones de despeje calculadas con BFS. Para la navegación dinámica, implementó la actualización de D* Lite ante obstáculos detectados en tiempo real y añadió a la demostración visualizaciones en RViz del campo de visión de la cámara y de obstáculos 3D. |
| Jonathan Eduardo Rodriguez Perez | Participó en la documentación del proyecto, en la toma de decisiones sobre la estructura de los resultados y en la preparación de la defensa. También aportó ideas como resumir el flujo del sistema mediante diagramas, separar la explicación de los algoritmos de la descripción de ROS y incluir escenarios de prueba con obstáculos estáticos, obstáculos dinámicos y rutas imposibles para comprobar el comportamiento del sistema. |

## 3. Descripción de la problemática

El problema se plantea como el desplazamiento de una unidad móvil de respuesta desde un punto de salida hasta un destino dentro de una ciudad representada de forma abstracta. Las celdas libres modelan calles o corredores; las celdas ocupadas representan edificios, zonas bloqueadas u obstáculos. Durante el trayecto puede aparecer un bloqueo, por ejemplo un vehículo o un incidente en la ruta, que el sistema detecta mediante un flujo de percepción simulado y comunica al planificador.

El escenario permite estudiar cómo se genera una ruta y cómo se adapta ante cambios, sin depender de un mapa urbano específico. El TurtleBot3 representa la unidad móvil; el destino y los obstáculos pertenecen a la simulación. La cuadrícula de ocupación es la abstracción del entorno, y no una cartografía geográfica de una ciudad real.

En este contexto, la problemática se expresa como:

- Calcular una ruta desde el punto de salida `(0,0)` hasta el destino `(49,49)`.
- Mantener el recorrido en celdas transitables y preferir, cuando sea posible, una separación de una celda respecto de los obstáculos.
- Percibir bloqueos dinámicos con un publisher de cámara simulado.
- Actualizar el mapa y reparar la ruta desde la posición actual sin reiniciar necesariamente toda la búsqueda.
- Guiar al TurtleBot3 por los waypoints publicados y visualizar el entorno y los cambios en RViz.

## 4. Objetivo general

Diseñar e implementar un sistema de navegación autónoma que genere un entorno aleatorio, encuentre una ruta válida y replantee dinámicamente dicha ruta al detectarse obstáculos.

## 5. Objetivos específicos

- Representar el entorno mediante una cuadrícula de ocupación.
- Generar obstáculos reproducibles o aleatorios mediante una función de spatial hashing.
- Construir corredores transitables con Kruskal y la estructura disjoint-set.
- Calcular rutas con A* como método de búsqueda y con D* Lite en la ejecución ROS para planificación inicial y replanteamiento incremental.
- Mantener una distancia preferente respecto de obstáculos.
- Detectar obstáculos dinámicos mediante una representación visual simulada.
- Publicar el mapa y la ruta mediante topics ROS.
- Hacer que un controlador siga los waypoints publicados.
- Verificar el comportamiento con casos simples, con obstáculos y sin solución.

## 6. Planeación y distribución de actividades


| Actividad | Responsable | Estado |
|---|---|---|
| Definición del problema y objetivos | Juan Pablo y Christopher | Terminado |
| Diseño del modelo de mapa y cuadrícula | Juan Pablo y Brandon | Terminado |
| Implementación de generación de obstáculos y corredores | Juan Pablo | Terminado |
| Implementación de A* y D* Lite | Axel y Juan Pablo | Terminado |
| Integración con ROS y RViz | Juan Pablo | Terminado |
| Implementación del detector de obstáculos | Juan Pablo | Terminado |
| Diseño e ejecución de pruebas | Axel | Terminado |
| Documentación y preparación de la defensa | Jonathan y Christopher | Terminado |
| Cronograma con fechas y seguimiento | Brandon | Terminado |

## 7. Justificación de la utilización de grafos

La cuadrícula se puede interpretar como un grafo implícito:

- Cada celda libre es un vértice.
- Dos celdas adyacentes vertical u horizontalmente están conectadas por una arista.
- El coste base de una celda libre es `1.0`.
- Las celdas ocupadas tienen coste infinito y no pueden atravesarse.
- Los vértices de inicio y destino son `(0,0)` y `(49,49)`.

Esta representación permite aplicar algoritmos de búsqueda y actualización de rutas. Además, Kruskal utiliza un grafo completo entre un conjunto de puntos representativos del mapa para encontrar conexiones entre componentes.

En el escenario urbano abstracto, los corredores equivalen a vías transitables y los obstáculos dinámicos a cierres o incidentes que pueden afectar el paso. No es una red vial georreferenciada; es un modelo de prueba para observar el comportamiento del planificador ante cambios en el entorno.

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
- **Corredores:** celdas abiertas por Kruskal para asegurar conexiones transitables entre puntos muestreados.

### Vecinos

Cada celda se conecta con sus vecinos superior, inferior, izquierdo y derecho. El proyecto no utiliza movimientos diagonales. Esta conectividad representa desplazamientos por tramos ortogonales del mapa.

### Modelado de obstáculos

Cuando el detector simulado identifica un obstáculo, `stocasticMapROS.py` convierte su posición mundial a una celda mediante:

```text
grid_x = floor((world_x + 12.5) / 0.5)
grid_y = floor((world_y + 12.5) / 0.5)
```

El resultado se limita a los rangos válidos de la cuadrícula. Si la celda es transitable, se marca como ocupada y D* Lite repara la ruta. Así, un bloqueo que aparece durante una misión simulada puede provocar un desvío hacia otro corredor disponible.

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

Los datos del mapa se generan de forma programática; no se importan calles de una ciudad real ni datos de OpenStreetMap. La cuadrícula funciona como una ciudad esquemática reproducible para ensayar navegación y respuesta ante bloqueos. Aunque la semilla cambia en cada generación, el spatial hashing y los corredores son deterministas para esa semilla concreta.


## 10. Algoritmos implementados y su funcionamiento

### Resumen de algoritmos de grafos

| Algoritmo o método | Implementación | Uso en el proyecto |
|---|---|---|
| Kruskal | `src/mazeMapping.py`, `Map.kruskal` | Conecta puntos muestreados mediante un árbol de expansión mínima y abre corredores transitables entre ellos. |
| Uniones disjuntas (Union-Find) | `src/mazeMapping.py`, dentro de `Map.kruskal` | Mantiene los componentes de los puntos mientras Kruskal procesa las aristas; `find` aplica compresión de ruta. |
| Búsqueda en anchura (BFS) | `src/pathfinding_engine.py`, `bushfire_distance_bfs`; `src/connectivity_analyzer.py`, `bfs_reachable` | Calcula distancias a paredes con Brushfire, encuentra componentes conexas y obtiene las celdas alcanzables desde ubicaciones configuradas. |
| Búsqueda en profundidad (DFS) | `src/connectivity_analyzer.py`, `dfs_explore` | Recorre iterativamente una componente de celdas libres. Está implementada como herramienta de exploración, pero el flujo ROS actual usa BFS. |
| Detección de componentes y zonas aisladas | `src/connectivity_analyzer.py`, `find_connected_components` y `find_isolated_zones` | Cuenta los componentes conexos y clasifica como aisladas las celdas transitables no alcanzables desde ninguno de los tres hospitales configurados. |
| Dijkstra | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.dijkstra_shortest_path` | Calcula la ruta de coste mínimo entre una estación y un incidente sobre celdas transitables y devuelve su coste y camino. |
| Verificación de grafo bipartito | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.is_bipartite_graph` | Comprueba mediante coloreo BFS si el grafo suministrado puede dividirse en dos conjuntos. El método está implementado, pero no es invocado por los métodos de asignación. |
| Emparejamiento bipartito máximo | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.max_bipartite_matching` | Usa caminos aumentantes con DFS para obtener la mayor cantidad de pares estación-incidente alcanzables y las estaciones que quedan sin pareja. |
| Algoritmo húngaro (asignación de coste mínimo) | `src/dispatch_matching.py`, `EmergencyDispatchMatcher.optimal_cost_assignment` | Construye costes con las distancias de Dijkstra y busca una asignación de coste total mínimo. El módulo está implementado de forma independiente y aún no está integrado al flujo ROS. |
| A* | `src/pathfinding_engine.py`, `a_star` | Busca una ruta con heurística Manhattan, costes de celda y penalización por cercanía a paredes; es una alternativa implementada, no el planificador del flujo ROS actual. |
| D* Lite | `src/d_star_lite.py`, `DStarLite` | Calcula la ruta inicial y la repara incrementalmente cuando se incorpora un obstáculo dinámico. |

La cuadrícula de navegación se interpreta como un grafo de cuatro vecinos: cada celda libre es un vértice y sus vecinos libres ortogonales son aristas. La comunicación entre nodos ROS mediante topics no es un algoritmo de grafos.

### 10.1 Spatial hashing

**Archivo:** `src/mazeMapping.py`

`space_hashing` divide las coordenadas en bloques de 4 × 4 y genera una cadena basada en las coordenadas del bloque y la semilla. Después aplica CRC32 y compara el residuo con la densidad configurada.

**Resultado:** una celda recibe coste infinito u `1.0` de manera determinista para una semilla dada.
El estado se calcula desde las coordenadas y no requiere recorrer previamente todas las celdas. Además, `get_cell_cost` asigna coste `1.0` a cualquier celda que pertenezca a `carved_corridors`, incluso si el hash la clasificaría como obstáculo; así se conservan los corredores que conectan los puntos muestreados.

<p align="center">
    <img width="248" height="219" alt="Muestra de cuadrícula estocástica" src="https://github.com/user-attachments/assets/a5658819-cf5e-42a9-bb12-2c7fefc8dbbf" />
</p>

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
La transformación Brushfire calcula distancia a paredes; no es una búsqueda de planificación Wavefront. La conexión entre nodos ROS se realiza mediante topics y tipos de mensaje compatibles, independientemente del módulo de emparejamiento de estaciones e incidentes documentado a continuación.

### 10.5 Componentes conexas y zonas aisladas

**Archivo:** `src/connectivity_analyzer.py`; integración en `simulation/stocasticMapROS.py`

`ConnectivityAnalyzer` construye una lista de adyacencia para cada celda transitable, conectándola únicamente con sus vecinos superior, inferior, izquierdo y derecho que también sean transitables. `find_connected_components()` inicia una BFS desde cada celda aún no visitada y cuenta las componentes conexas. El módulo también incluye `dfs_explore()`, un recorrido iterativo en profundidad que está disponible como herramienta, aunque no se invoca en el flujo actual.

Para detectar zonas aisladas, `find_isolated_zones()` calcula las celdas alcanzables desde las ubicaciones configuradas para los hospitales: `(0,0)`, `(25,25)` y `(49,49)`. Toda celda transitable que no pertenezca a ninguno de esos recorridos se clasifica como aislada. El nodo registra el número de componentes y celdas aisladas, y ejecuta el análisis después de generar el mapa y después de aceptar un obstáculo dinámico y reparar la ruta.

El resultado se publica en `/isolated_zones_3d` como un marcador `CUBE_LIST` translúcido de color morado, colocado sobre el pavimento para mostrar las celdas aisladas en RViz. Las ubicaciones de hospitales son coordenadas de cuadrícula configuradas en el nodo; no son entidades independientes de la simulación.

### 10.6 Asignación de estaciones de emergencia a incidentes

**Archivo:** `src/dispatch_matching.py`

`EmergencyDispatchMatcher` modela las estaciones y los incidentes como los dos conjuntos de un grafo bipartito. Para cada par estación-incidente, `dijkstra_shortest_path()` busca una ruta de coste mínimo en la cuadrícula de cuatro vecinos; las celdas ocupadas no se pueden atravesar y el coste de las celdas transitables determina el peso de la ruta. El resultado incluye la distancia y la secuencia de celdas, que se conserva en una caché para cada par.

Los pares con una ruta disponible forman el grafo de alcanzabilidad. `max_bipartite_matching()` aplica DFS con caminos aumentantes para maximizar el número de estaciones asignadas a incidentes alcanzables. `optimal_cost_assignment()` usa el algoritmo húngaro sobre la matriz de distancias de Dijkstra para minimizar el coste total y devuelve las asignaciones alcanzables, su coste, las rutas guardadas y la lista de adyacencia.

El módulo también incluye `is_bipartite_graph()`, que comprueba la propiedad bipartita mediante coloreo BFS; los otros métodos ya reciben o construyen una relación estación-incidente y no llaman a esta validación. Esta implementación es una utilidad independiente: no está conectada actualmente con los nodos ni topics de la simulación ROS. El algoritmo húngaro implementado espera que el número de estaciones no supere el número de incidentes (`estaciones ≤ incidentes`).

### 10.7 A*

**Archivo:** `src/pathfinding_engine.py`

A* usa:

- cola de prioridad por `g + h`,
- heurística Manhattan,
- movimientos ortogonales,
- coste de celda,
- penalización por cercanía a paredes,
- lista cerrada basada en el coste acumulado.

A* favorece rutas que conservan al menos una celda libre alrededor del punto candidato.
La función `has_clearance` rechaza siempre las celdas que son obstáculos y comprueba la separación preferente alrededor de cada candidata. Si no hay una ruta que conserve esa separación, puede aceptar un paso estrecho y aplicar una penalización de seguridad de al menos `0.5`, en lugar de declarar imposible el recorrido. A* es una alternativa implementada en el motor de búsqueda; el flujo ROS descrito en esta documentación inicializa y actualiza la ruta con D* Lite.

<p align="center">
    <img width="1207" height="847" alt="Ejemplo de despeje de ruta y evasión de paredes" src="https://github.com/user-attachments/assets/a85d9833-007a-4713-af70-09ceb90fd4a5" />
</p>

### 10.8 D* Lite

**Archivo:** `src/d_star_lite.py`

D* Lite mantiene los valores `g` y `rhs` de cada celda y una cola de prioridad. Al detectar un obstáculo, `update_obstacle` cambia el coste de la celda, actualiza vértices cercanos y vuelve a calcular los vértices inconsistentes. En la simulación ROS, calcula la ruta inicial y, ante cada cambio, repara el trayecto desde la posición actual del robot en vez de volver a ejecutar una búsqueda completa. Las celdas libres tienen coste unitario y las ocupadas son intransitables.

El método `get_path()` reconstruye una ruta desde la posición actual hasta el objetivo siguiendo el vecino con menor coste. Si el obstáculo deja el mapa sin una ruta válida, el nodo revierte el cambio y conserva la ruta anterior.

### 10.9 Visión artificial y obstáculos dinámicos simulados

**Archivo:** `simulation/vision_detector.py`

Este nodo complementa la navegación con percepción artificial mediante un publisher ROS que simula el sensor frontal de percepción del vehículo. En este prototipo se representa como cámara y publica una imagen BGR sintética de 640 × 480 en `/camera/image_processed`; puede entenderse como una primera aproximación al módulo de percepción de una plataforma cámara/LiDAR, pero no requiere ni emula físicamente esos sensores. Cuando la ruta tiene más de ocho waypoints, cada 3 a 8 segundos selecciona un punto de 4 a 7 waypoints por delante del robot y genera allí un objeto naranja simulado, que representa un obstáculo dinámico en el escenario.

OpenCV convierte cada imagen de BGR a HSV, segmenta el intervalo de color naranja, busca contornos y considera una detección cuando el área supera 500 píxeles. La imagen se anota y se publica en `/camera/image_processed`; por cada objeto detectado, se envía una sola vez su posición de mundo como `geometry_msgs/Point` por `/detected_obstacles`. La posición se deriva del waypoint seleccionado, de modo que el nodo informa al mapa dónde debe aplicar el bloqueo detectado.

El mapa convierte esa posición a coordenadas de cuadrícula y actualiza D* Lite. En un ejercicio de respuesta a emergencias, esta secuencia permite representar una calle bloqueada por un vehículo, escombros u otro incidente: la unidad móvil detecta el obstáculo, se marca como no transitable y se calcula un desvío si existe una alternativa. La visualización del cono de campo de visión aproxima el área observada por el sensor; no es una simulación física de LiDAR ni una nube de puntos. El procesamiento actual se realiza sobre imágenes sintéticas.

<p align="center">
    <img width="250" height="248" alt="Detección de obstáculo simulado" src="https://github.com/user-attachments/assets/7a28fa6e-fcf9-4d28-96a8-5099536c0ccb" />
</p>

El publisher también dibuja el campo de visión (FOV) como un cono de 60 grados y 3.5 metros, visible en RViz. El cono cambia de color según el estado de detección. Cuando se incorpora el obstáculo al mapa, RViz lo representa mediante un modelo Tesla en formato STL: es un marcador visual de la posición bloqueada, no una clasificación del vehículo por marca.

<p align="center">
    <img width="200" height="200" alt="Campo de visión y modelo visual del obstáculo" src="https://github.com/user-attachments/assets/3911ba3d-279e-4c7e-9605-1c7f7c4e1b8d" />
</p>

### 10.10 Seguimiento de ruta

**Archivo:** `simulation/autopilot_follower.py`

El seguidor aplica un controlador proporcional:

- calcula distancia al siguiente waypoint,
- calcula el ángulo objetivo,
- limita la velocidad angular a `±3.5`,
- gira en el sitio si la diferencia angular supera 0.4 rad,
- limita la velocidad lineal a `0.85`.

## 11. Flujo de ejecución e integración con ROS

La simulación integra el entorno, el mapa, el planificador, el sensor simulado y el controlador mediante nodos y topics ROS. Los nodos son procesos con tareas específicas; los topics son canales tipados que conectan publishers con suscriptores por nombre y tipo de mensaje. Esta arquitectura de comunicación no es un algoritmo adicional de búsqueda de caminos.

```mermaid
flowchart TD
    START([Inicio de la simulación]) --> DOCKER[Docker: ROS Noetic y dependencias]
    DOCKER --> LAUNCH[simulation.launch]
    LAUNCH --> ROBOT[TurtleBot3 en simulación fake]
    ROBOT --> ODOM[odom]
    MAP[stocasticMapROS.py: genera mapa 50 × 50] --> HASH[Spatial hashing y semilla]
    HASH --> KRUSKAL[Kruskal y corredores transitables]
    KRUSKAL --> GRID[stochastic_map: OccupancyGrid]
    GRID --> DSTAR[D* Lite: ruta inicial]
    DSTAR --> PATH[planned_path]
    ODOM --> FOLLOWER[Seguidor de waypoints]
    PATH --> FOLLOWER
    FOLLOWER --> CMD[cmd_vel]
    CMD --> ROBOT
    PATH --> VISION[Publisher de cámara simulada]
    ODOM --> VISION
    VISION --> CV[HSV y detección de contornos]
    CV --> DETECT[detected_obstacles]
    DETECT --> UPDATE[Conversión a celda y actualización del mapa]
    UPDATE --> REPLAN[D* Lite: reparación incremental]
    REPLAN --> PATH
    GRID --> RVIZ[RViz: mapa, ruta y marcadores]
    PATH --> RVIZ
    UPDATE --> RVIZ
    GRID --> CONNECTIVITY[ConnectivityAnalyzer: BFS y componentes conexas]
    UPDATE --> CONNECTIVITY
    CONNECTIVITY --> ISOLATED[isolated_zones_3d: zonas aisladas]
    ISOLATED --> RVIZ
```

### Topics principales

| Topic | Tipo de mensaje | Función |
|---|---|---|
| `/stochastic_map` | `nav_msgs/OccupancyGrid` | Mapa 2D; celdas libres publicadas como `0` y ocupadas como `100`. |
| `/maze_walls_3d` | `visualization_msgs/Marker` | Marcador `CUBE_LIST` con las posiciones 3D de las celdas ocupadas. |
| `/dynamic_obstacles_3d` | `visualization_msgs/MarkerArray` | Marcadores 3D de los obstáculos dinámicos incorporados al mapa. |
| `/isolated_zones_3d` | `visualization_msgs/Marker` | Marcador `CUBE_LIST` translúcido con celdas transitables sin acceso desde las ubicaciones configuradas para los hospitales. |
| `/planned_path` | `nav_msgs/Path` | Waypoints de la ruta calculada o reparada, en el marco `map`. |
| `/detected_obstacles` | `geometry_msgs/Point` | Posición de mundo de un obstáculo detectado por la visión simulada. |
| `/camera/image_processed` | `sensor_msgs/Image` | Imagen sintética anotada tras el procesamiento de visión. |
| `/fov_cone` | `visualization_msgs/Marker` | Cono de campo de visión y estado de detección para RViz. |
| `/odom` | `nav_msgs/Odometry` | Posición y orientación del TurtleBot3 para el seguidor y el detector. |
| `/cmd_vel` | `geometry_msgs/Twist` | Velocidades lineal y angular enviadas al robot. |
| `/tf_static` | `tf2_msgs/TFMessage` | Transformación estática entre los marcos `map` y `odom`. |

Los publishers del mapa, los marcadores de paredes, las zonas aisladas y la ruta usan mensajes *latched*: RViz u otro suscriptor que se conecte después puede recibir el último valor publicado. En `simulation/maze_sim.rviz`, las vistas de mapa, marcadores y ruta se suscriben a los topics correspondientes.

### Lanzamiento y construcción

La imagen definida en `dockerfile` instala ROS Noetic y las dependencias de TurtleBot3, clona `turtlebot3_simulations` y compila ese paquete con `catkin_make`. `run_sim.sh` construye la imagen si hace falta, monta el repositorio en `/workspace`, configura el acceso gráfico y ejecuta `roslaunch /workspace/simulation/simulation.launch`.

El launch inicia la descripción del robot generada con `xacro`, el nodo fake de TurtleBot3, `robot_state_publisher`, el nodo del mapa, el seguidor, el detector de visión y RViz. El modelo predeterminado es `burger`. Las entradas del launch usan `turtlebot3_fake` como paquete ROS y ejecutan los scripts Python desde el directorio montado mediante `launch-prefix`; el repositorio no define un paquete Catkin propio (`package.xml`/`CMakeLists.txt`). El workspace Catkin construido en Docker corresponde a la dependencia de simulación de TurtleBot3.

## 12. Análisis de complejidad Big-O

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
- La búsqueda de componentes conexas también recorre cada vértice y arista como máximo una vez en total: `O(V + E)` temporal y `O(V)` espacial.
- La detección de zonas aisladas ejecuta una BFS por hospital configurado: `O(H(V + E) + V)` temporal y `O(V)` espacial, donde `H` es el número de ubicaciones. En la configuración actual `H = 3`.

### DFS de exploración

- Temporal: `O(V + E)` en el peor caso.
- Espacial: `O(V)` para la pila y el conjunto de visitados.
- El recorrido está implementado en `ConnectivityAnalyzer`, pero no se utiliza actualmente para generar el marcador de zonas aisladas.

### Dijkstra para asignación de incidentes

- Temporal por par estación-incidente: `O((V + E) log V)` con cola de prioridad binaria.
- Se ejecuta una búsqueda por cada par, para un total de `O(S × I × (V + E) log V)`, donde `S` es el número de estaciones e `I` el de incidentes.
- La matriz de costes requiere `O(S × I)` espacio; la caché de rutas puede requerir hasta `O(S × I × V)` en el peor caso.

### Emparejamiento bipartito y algoritmo húngaro

- La verificación bipartita por BFS cuesta `O(V + E)` temporal y `O(V)` espacial.
- El emparejamiento mediante DFS con caminos aumentantes cuesta `O(S × E)` temporal y `O(S + I + E)` espacial, donde `S` e `I` son las cantidades de estaciones e incidentes y `E` las aristas de alcanzabilidad.
- La asignación húngara cuesta `O(S² × I)` para `S ≤ I`; la implementación actual requiere esa relación entre filas (estaciones) y columnas (incidentes).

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

## 13. Casos de prueba y resultados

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

Las pruebas automatizadas se encuentran en `test/`. Los directorios `tests/` y `data/` también contienen archivos README de apoyo; los mapas de prueba se generan en ejecución y no se distribuye un conjunto de datos geográficos.

## 14. Interpretación de los resultados

El sistema puede encontrar rutas válidas en cuadrículas pequeñas y evita obstáculos mediante A* y D* Lite. Los casos de prueba permiten comprobar que:

- El punto inicial y el objetivo se conservan.
- Ningún movimiento salta dos celdas.
- Ninguna ruta atraviesa una celda ocupada.
- Cuando no existe solución, el algoritmo no devuelve una ruta falsa.

En el escenario de ciudad abstracta, los resultados representan el desplazamiento de una unidad móvil hacia un destino. A* permite comparar rutas con penalización por cercanía a las paredes; D* Lite responde a un bloqueo detectado y actualiza el camino sin descartar el estado de búsqueda anterior. El publisher de cámara simulado cierra el ciclo entre percepción, actualización del mapa, replanteamiento y control del vehículo.

Así, una emergencia o un cierre vial se puede representar como un obstáculo dinámico en el corredor previsto: si existe una alternativa, el sistema publica una nueva ruta y el TurtleBot3 continúa siguiéndola. La cuadrícula y las imágenes son sintéticas, por lo que los resultados sirven para observar el comportamiento algorítmico y no como estimaciones de tiempos de viaje en una ciudad real.

## 15. Propuestas de mejora para la problemática

### Extensiones del prototipo

- Reorganizar el mapa como una estructura de grafo reutilizable.
- Hacer que densidad y dureza sean parámetros externos configurables.
- Permitir establecer semilla para obtener resultados reproducibles.
- Agregar pruebas unitarias de Kruskal, spatial hashing y replanificación.
- Agregar `requirements.txt` o `pyproject.toml`.
- Mostrar métricas como distancia recorrida, celdas exploradas y tiempo de ejecución.

### Escenarios urbanos de emergencia

- Sustituir o complementar la cuadrícula sintética con una representación de calles y zonas basada en datos urbanos.
- Incorporar distintos tipos de incidentes y cierres, y comparar cómo afectan la conectividad y las rutas disponibles.
- Evaluar rutas con costos asociados a distancia, tiempo estimado, seguridad o prioridad del evento.
- Ampliar el sensor simulado para trabajar con imágenes de cámara o nubes de puntos LiDAR y contrastar la percepción con la imagen sintética actual.
- Registrar métricas de llegada, longitud de ruta y frecuencia de replanteamiento en escenarios repetibles.

## 16. Conclusiones

El proyecto integra generación de mapas estocásticos, Kruskal y disjoint-set para crear corredores, BFS para medir conectividad y detectar zonas aisladas, A* como método de búsqueda, D* Lite para planificación y reparación de rutas, y un módulo independiente con Dijkstra y emparejamiento bipartito para explorar la asignación de estaciones a incidentes. ROS conecta los componentes de navegación con el mapa, la odometría, los comandos de movimiento y la visualización en RViz; el módulo de asignación aún no se integra al flujo ROS.

El publisher de cámara simulado aporta el complemento de visión artificial: crea una imagen, detecta un objeto por segmentación de color y envía su posición al mapa. La actualización incremental convierte esa detección en un bloqueo y permite representar cómo una unidad móvil puede reaccionar ante una vía afectada por una emergencia y continuar por una ruta alternativa. En conjunto, la simulación ofrece un entorno reproducible para estudiar navegación y toma de ruta en una ciudad abstracta.

El mapa y la percepción son sintéticos; esa abstracción mantiene el experimento controlado y permite extenderlo hacia datos urbanos o sensores reales cuando se requiera.

## 17. Bibliografía y fuentes de datos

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

- El mapa de ciudad abstracta se genera sintéticamente mediante `Map.generate_map()`.
- La imagen usada para la detección también se genera de manera sintética en `simulation/vision_detector.py`.
- El modelo STL `roadster.stl` representa visualmente en RViz la ubicación de un obstáculo dinámico.

## 18. Recursos tecnológicos

- Python 3.
- ROS Noetic.
- RViz.
- TurtleBot3 Fake Node.
- Docker.
- NumPy.
- OpenCV.
- pytest.

## 19. Cómo ejecutar el proyecto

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
