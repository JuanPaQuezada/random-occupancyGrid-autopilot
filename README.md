# Random Occupancy Grid Autopilot

Un sistema de navegación autónoma basado en ROS Noetic que genera una cuadrícula estocástica con obstáculos, encuentra rutas con A* y D* Lite y permite replantear el recorrido cuando aparecen obstáculos dinámicos.

## Tecnologías utilizadas

- Python 3
- ROS Noetic
- RViz
- Docker
- NumPy
- OpenCV
- pytest

## Integrantes

Pendiente.

## Organización del repositorio

```text
/src/       Generación del mapa y algoritmos de navegación
/simulation/Nodos ROS, configuración de lanzamiento y modelo visual
/test/      Pruebas y scripts manuales
/docs/      Documentación del proyecto
```

## Requisitos

- Docker
- Linux con sesión gráfica X11
- Acceso a Internet para construir inicialmente la imagen

## Instalación y ejecución

```bash
chmod +x run_sim.sh
./run_sim.sh
```

Para construir explícitamente la imagen Docker:

```bash
docker build -t stochastic-maze-autopilot:noetic .
./run_sim.sh
```

## Pruebas

```bash
python3 -m pytest test/test_algorithms.py -v
```

## Documentación

Consulta `docs/documentacion.md` para conocer el modelo del sistema, los algoritmos, su complejidad, las pruebas y las limitaciones conocidas.
