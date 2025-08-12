import pygame
import numpy as np
from .environment import House2DEnvironment
import random

class JudyAsistRobot:
    """
    Simulación del robot JudyAsist
    Maneja movimiento, sensores y estados
    """
    
    def __init__(self, environment: House2DEnvironment):
        self.env = environment
        self.position = list(environment.robot_position)
        self.orientation = 0.0  # Radianes
        self.speed = 2.0  # pixels por frame
        self.angular_speed = 0.1  # radianes por frame
        self.size = environment.robot_size
        
        # Historia de posiciones para visualizar ruta
        self.path_history = [self.position.copy()]
        self.max_path_length = 100
        
        # Estados del robot
        self.is_moving = False
        self.current_action = None
        
    def update_position(self, action: str) -> bool:
        """
        Actualizar posición basada en acción
        Acciones: 'forward', 'backward', 'turn_left', 'turn_right', 'stop'
        """
        new_x, new_y = self.position[0], self.position[1]
        new_orientation = self.orientation
        
        if action == 'forward':
            new_x += self.speed * np.cos(self.orientation)
            new_y += self.speed * np.sin(self.orientation)
            self.is_moving = True
        elif action == 'backward':
            new_x -= self.speed * np.cos(self.orientation)
            new_y -= self.speed * np.sin(self.orientation)
            self.is_moving = True
        elif action == 'turn_left':
            new_orientation -= self.angular_speed
            self.is_moving = False
        elif action == 'turn_right':
            new_orientation += self.angular_speed
            self.is_moving = False
        elif action == 'stop':
            self.is_moving = False
        
        # Verificar colisiones
        if not self.env.is_collision(int(new_x), int(new_y), self.size):
            self.position = [new_x, new_y]
            self.orientation = new_orientation
            self.env.robot_position = self.position
            
            # Actualizar historia de ruta
            if self.is_moving:
                self.path_history.append(self.position.copy())
                if len(self.path_history) > self.max_path_length:
                    self.path_history.pop(0)
            
            self.current_action = action
            return True
        else:
            # Colisión detectada - detener robot
            self.is_moving = False
            self.current_action = 'collision'
            return False
    
    def get_sensor_readings(self) -> dict:
        """
        Simular lecturas de sensores
        """
        readings = {
            'position': self.position.copy(),
            'orientation': self.orientation,
            'proximity_sensors': [],
            'camera_objects': []
        }
        
        # Sensores de proximidad (8 direcciones)
        sensor_angles = np.linspace(0, 2*np.pi, 8, endpoint=False)
        sensor_range = 60
        
        for i, angle in enumerate(sensor_angles):
            absolute_angle = self.orientation + angle
            for distance in range(5, sensor_range, 5):
                dx = distance * np.cos(absolute_angle)
                dy = distance * np.sin(absolute_angle)
                
                check_x = int(self.position[0] + dx)
                check_y = int(self.position[1] + dy)
                
                if self.env.is_collision(check_x, check_y, size=5):
                    readings['proximity_sensors'].append({
                        'sensor_id': i,
                        'angle': angle,
                        'distance': distance,
                        'obstacle_detected': True
                    })
                    break
            else:
                readings['proximity_sensors'].append({
                    'sensor_id': i,
                    'angle': angle,
                    'distance': sensor_range,
                    'obstacle_detected': False
                })
        
        # Simular detección de objetos por cámara
        camera_range = 100
        for furniture in self.env.furniture:
            fx, fy = furniture['rect'][0] + furniture['rect'][2]//2, furniture['rect'][1] + furniture['rect'][3]//2
            distance = np.sqrt((self.position[0] - fx)**2 + (self.position[1] - fy)**2)
            
            if distance < camera_range:
                # Calcular ángulo relativo
                angle_to_object = np.arctan2(fy - self.position[1], fx - self.position[0])
                relative_angle = angle_to_object - self.orientation
                
                # Normalizar ángulo
                while relative_angle > np.pi:
                    relative_angle -= 2*np.pi
                while relative_angle < -np.pi:
                    relative_angle += 2*np.pi
                
                # Solo detectar objetos en el campo de visión frontal (±90°)
                if abs(relative_angle) < np.pi/2:
                    readings['camera_objects'].append({
                        'type': furniture['type'],
                        'name': furniture['name'],
                        'distance': distance,
                        'relative_angle': relative_angle,
                        'confidence': 0.85 + random.random() * 0.1  # Simular confianza del ML
                    })
        
        return readings