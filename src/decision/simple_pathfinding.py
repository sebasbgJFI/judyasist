# src/decision/simple_pathfinding.py
import numpy as np
import heapq
import sys
import os
from typing import List, Tuple, Optional

# Agregar el directorio simulation al path
current_dir = os.path.dirname(os.path.abspath(__file__))
src_dir = os.path.dirname(current_dir)
sys.path.insert(0, src_dir)

# Imports de nuestros módulos
from simulation.environment import House2DEnvironment
from simulation.robot_sim import JudyAsistRobot

class AStarPathfinder:
    """
    Implementación básica del algoritmo A* para navegación
    """
    
    def __init__(self, environment):
        self.env = environment
        self.grid_size = 10  # Resolución de la grilla
        self.grid_width = environment.width // self.grid_size
        self.grid_height = environment.height // self.grid_size
        
    def world_to_grid(self, x: int, y: int) -> Tuple[int, int]:
        """Convertir coordenadas del mundo a grilla"""
        return (x // self.grid_size, y // self.grid_size)
    
    def grid_to_world(self, gx: int, gy: int) -> Tuple[int, int]:
        """Convertir coordenadas de grilla al mundo"""
        return (gx * self.grid_size + self.grid_size//2, 
                gy * self.grid_size + self.grid_size//2)
    
    def is_valid_grid_cell(self, gx: int, gy: int) -> bool:
        """Verificar si una celda de la grilla es válida"""
        if gx < 0 or gx >= self.grid_width or gy < 0 or gy >= self.grid_height:
            return False
        
        # Convertir a coordenadas del mundo y verificar colisión
        wx, wy = self.grid_to_world(gx, gy)
        return not self.env.is_collision(wx, wy, size=self.env.robot_size)
    
    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Distancia Manhattan como heurística"""
        return abs(a[0] - b[0]) + abs(a[1] - b[1])
    
    def find_path(self, start_pos: Tuple[int, int], goal_pos: Tuple[int, int]) -> Optional[List[Tuple[int, int]]]:
        """
        Encontrar ruta usando A*
        Retorna lista de puntos en coordenadas del mundo
        """
        start_grid = self.world_to_grid(*start_pos)
        goal_grid = self.world_to_grid(*goal_pos)
        
        if not self.is_valid_grid_cell(*start_grid) or not self.is_valid_grid_cell(*goal_grid):
            return None
        
        # A* algorithm
        heap = [(0, start_grid)]
        came_from = {}
        cost_so_far = {start_grid: 0}
        
        while heap:
            current_cost, current = heapq.heappop(heap)
            
            if current == goal_grid:
                # Reconstruir ruta
                path = []
                while current in came_from:
                    wx, wy = self.grid_to_world(*current)
                    path.append((wx, wy))
                    current = came_from[current]
                
                # Agregar punto inicial
                wx, wy = self.grid_to_world(*start_grid)
                path.append((wx, wy))
                
                return path[::-1]  # Reversar para ir de inicio a fin
            
            # Explorar vecinos
            for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1), 
                          (-1, -1), (-1, 1), (1, -1), (1, 1)]:
                next_cell = (current[0] + dx, current[1] + dy)
                
                if not self.is_valid_grid_cell(*next_cell):
                    continue
                
                # Costo de movimiento (diagonal cuesta más)
                move_cost = 1.414 if dx != 0 and dy != 0 else 1.0
                new_cost = cost_so_far[current] + move_cost
                
                if next_cell not in cost_so_far or new_cost < cost_so_far[next_cell]:
                    cost_so_far[next_cell] = new_cost
                    priority = new_cost + self.heuristic(next_cell, goal_grid)
                    heapq.heappush(heap, (priority, next_cell))
                    came_from[next_cell] = current
        
        return None  # No se encontró ruta

# Ejemplo de uso y testing
def test_simulation():
    """Función para testing rápido"""
    print("🧪 Testing JudyAsist Simulation Components...")
    
    # Test environment
    env = House2DEnvironment(400, 300)
    print(f"✅ Environment created: {env.width}x{env.height}")
    
    # Test robot
    robot = JudyAsistRobot(env)
    print(f"✅ Robot created at position: {robot.position}")
    
    # Test sensors
    readings = robot.get_sensor_readings()
    print(f"✅ Sensor readings: {len(readings['proximity_sensors'])} proximity sensors")
    print(f"✅ Objects detected: {len(readings['camera_objects'])}")
    
    # Test pathfinding
    pathfinder = AStarPathfinder(env)
    path = pathfinder.find_path((100, 100), (300, 200))
    if path:
        print(f"✅ A* pathfinding: Found path with {len(path)} points")
    else:
        print("⚠️ A* pathfinding: No path found")
    
    print("🎉 All components tested successfully!")

if __name__ == "__main__":
    # Permitir ejecutar testing directamente
    if len(sys.argv) > 1 and sys.argv[1] == "test":
        test_simulation()
    else:
        print("Para testing: python src/decision/simple_pathfinding.py test")