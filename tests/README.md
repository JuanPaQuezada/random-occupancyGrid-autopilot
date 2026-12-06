# Carpeta de pruebas

Las pruebas actuales se encuentran en `test/`:

- `test/test_algorithms.py`: casos compartidos de A* y D* Lite.
- `test/test_pathfinding.py`: ejemplo manual de generación y ruta.
- `test/generatorMaze_terminal.py`: impresión de un mapa en terminal.
- `test/test_moreHardnessRate_Maze.py`: ejemplo con mayor densidad.

Ejecutar las pruebas automatizadas:

```bash
python3 -m pytest test/test_algorithms.py -v
```
