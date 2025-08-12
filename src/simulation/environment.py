import pygame
import numpy as np
import random
from typing import List, Tuple, Optional

class House2DEnvironment:
    """
    Simulación 2D simple de un hogar para JudyAsist
    Incluye obstáculos, objetivos y el robot
    """
    
    def __init__(self, width=800, height=600):
        self.width = width
        self.height = height
        self.obstacles = []
        self.furniture = []
        self.goal_position = None
        self.robot_position = [100, 100]
        self.robot_size = 20
        
        # Colores para la visualización
        self.colors = {
            'background': (240, 240, 240),
            'wall': (100, 100, 100),
            'furniture': (139, 69, 19),  # Café para muebles
            'robot': (0, 100, 255),      # Azul para robot
            'goal': (0, 255, 0),         # Verde para objetivo
            'person': (255, 100, 100),   # Rosa para personas
            'path': (200, 200, 255)      # Azul claro para ruta
        }
        
        self._setup_house_layout()
        
    def _setup_house_layout(self):
        """Crear layout básico de casa con habitaciones"""
        # Paredes exteriores
        self.obstacles.extend([
            {'type': 'wall', 'rect': (0, 0, self.width, 10)},           # Pared superior
            {'type': 'wall', 'rect': (0, self.height-10, self.width, 10)}, # Pared inferior
            {'type': 'wall', 'rect': (0, 0, 10, self.height)},          # Pared izquierda
            {'type': 'wall', 'rect': (self.width-10, 0, 10, self.height)}   # Pared derecha
        ])
        
        # Muebles típicos
        self.furniture = [
            {'type': 'sofa', 'rect': (150, 200, 120, 60), 'name': 'sofá'},
            {'type': 'table', 'rect': (200, 300, 80, 80), 'name': 'mesa'},
            {'type': 'chair', 'rect': (180, 350, 40, 40), 'name': 'silla'},
            {'type': 'chair', 'rect': (240, 350, 40, 40), 'name': 'silla'},
            {'type': 'bed', 'rect': (500, 100, 100, 150), 'name': 'cama'},
            {'type': 'dresser', 'rect': (500, 300, 80, 40), 'name': 'cómoda'},
            {'type': 'door', 'rect': (300, 0, 60, 10), 'name': 'puerta'}
        ]
        
        # Personas ocasionales (opcional)
        self.people = []
        if random.random() < 0.3:  # 30% chance de que haya una persona
            self.people.append({
                'type': 'person',
                'rect': (random.randint(100, self.width-100), 
                        random.randint(100, self.height-100), 30, 50),
                'name': 'persona'
            })
    
    def get_obstacles(self) -> List[dict]:
        """Obtener todos los obstáculos (paredes + muebles + personas)"""
        return self.obstacles + self.furniture + self.people
    
    def is_collision(self, x: int, y: int, size: int = None) -> bool:
        """Verificar si hay colisión en la posición dada"""
        if size is None:
            size = self.robot_size
            
        robot_rect = pygame.Rect(x - size//2, y - size//2, size, size)
        
        for obstacle in self.get_obstacles():
            obs_rect = pygame.Rect(obstacle['rect'])
            if robot_rect.colliderect(obs_rect):
                return True
        return False
    
    def set_goal(self, x: int, y: int):
        """Establecer posición objetivo"""
        if not self.is_collision(x, y):
            self.goal_position = [x, y]
            return True
        return False
    
    def get_state_vector(self) -> np.ndarray:
        """
        Obtener representación vectorial del estado actual
        Para usar con algoritmos de ML
        """
        state = []
        
        # Posición del robot (normalizada)
        state.extend([
            self.robot_position[0] / self.width,
            self.robot_position[1] / self.height
        ])
        
        # Posición del objetivo (si existe)
        if self.goal_position:
            state.extend([
                self.goal_position[0] / self.width,
                self.goal_position[1] / self.height
            ])
        else:
            state.extend([0, 0])
        
        # Sensores de proximidad (8 direcciones)
        sensor_angles = np.linspace(0, 2*np.pi, 8, endpoint=False)
        sensor_range = 50
        
        for angle in sensor_angles:
            dx = np.cos(angle) * sensor_range
            dy = np.sin(angle) * sensor_range
            
            # Verificar colisión en esta dirección
            sensor_x = int(self.robot_position[0] + dx)
            sensor_y = int(self.robot_position[1] + dy)
            
            if self.is_collision(sensor_x, sensor_y, size=5):
                state.append(0.0)  # Obstáculo cerca
            else:
                state.append(1.0)  # Camino libre
        
        return np.array(state, dtype=np.float32)