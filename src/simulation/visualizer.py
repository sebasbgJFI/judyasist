import pygame
import numpy as np
from .environment import House2DEnvironment
from .robot_sim import JudyAsistRobot

class SimulationVisualizer:
    """
    Visualizador para la simulación de JudyAsist
    """
    
    def __init__(self, environment: House2DEnvironment, robot: JudyAsistRobot):
        pygame.init()
        self.env = environment
        self.robot = robot
        self.screen = pygame.display.set_mode((environment.width, environment.height))
        pygame.display.set_caption("JudyAsist - Simulación de Navegación")
        
        # Fuentes para texto
        self.font_small = pygame.font.Font(None, 24)
        self.font_medium = pygame.font.Font(None, 36)
        
        # Control de FPS
        self.clock = pygame.time.Clock()
        self.fps = 60
        
    def draw_environment(self):
        """Dibujar el entorno completo"""
        # Fondo
        self.screen.fill(self.env.colors['background'])
        
        # Dibujar obstáculos (paredes)
        for obstacle in self.env.obstacles:
            pygame.draw.rect(self.screen, self.env.colors['wall'], obstacle['rect'])
        
        # Dibujar muebles
        for furniture in self.env.furniture:
            color = self.env.colors.get(furniture['type'], self.env.colors['furniture'])
            pygame.draw.rect(self.screen, color, furniture['rect'])
            
            # Etiqueta del mueble
            label = self.font_small.render(furniture['name'], True, (0, 0, 0))
            label_rect = label.get_rect()
            label_rect.center = (
                furniture['rect'][0] + furniture['rect'][2]//2,
                furniture['rect'][1] + furniture['rect'][3]//2
            )
            self.screen.blit(label, label_rect)
        
        # Dibujar personas
        for person in self.env.people:
            pygame.draw.ellipse(self.screen, self.env.colors['person'], person['rect'])
            
            # Etiqueta
            label = self.font_small.render(person['name'], True, (0, 0, 0))
            label_rect = label.get_rect()
            label_rect.center = (
                person['rect'][0] + person['rect'][2]//2,
                person['rect'][1] + person['rect'][3]//2 + 30
            )
            self.screen.blit(label, label_rect)
    
    def draw_robot(self):
        """Dibujar el robot y su información"""
        # Cuerpo del robot (círculo)
        pygame.draw.circle(
            self.screen,
            self.env.colors['robot'],
            (int(self.robot.position[0]), int(self.robot.position[1])),
            self.robot.size // 2
        )
        
        # Dirección del robot (línea)
        end_x = self.robot.position[0] + 25 * np.cos(self.robot.orientation)
        end_y = self.robot.position[1] + 25 * np.sin(self.robot.orientation)
        pygame.draw.line(
            self.screen,
            (255, 255, 255),
            self.robot.position,
            (end_x, end_y),
            3
        )
        
        # Historia de ruta
        if len(self.robot.path_history) > 1:
            for i in range(1, len(self.robot.path_history)):
                alpha = int(255 * (i / len(self.robot.path_history)))
                color = (*self.env.colors['path'], alpha)
                
                # pygame no soporta alpha en draw.line, usar puntos
                pygame.draw.circle(
                    self.screen,
                    self.env.colors['path'],
                    (int(self.robot.path_history[i][0]), int(self.robot.path_history[i][1])),
                    2
                )
    
    def draw_sensors(self):
        """Dibujar información de sensores"""
        sensor_readings = self.robot.get_sensor_readings()
        
        # Sensores de proximidad
        for sensor in sensor_readings['proximity_sensors']:
            angle = self.robot.orientation + sensor['angle']
            end_x = self.robot.position[0] + sensor['distance'] * np.cos(angle)
            end_y = self.robot.position[1] + sensor['distance'] * np.sin(angle)
            
            color = (255, 0, 0) if sensor['obstacle_detected'] else (0, 255, 0)
            pygame.draw.line(
                self.screen,
                color,
                self.robot.position,
                (end_x, end_y),
                1
            )
    
    def draw_goal(self):
        """Dibujar objetivo si existe"""
        if self.env.goal_position:
            pygame.draw.circle(
                self.screen,
                self.env.colors['goal'],
                self.env.goal_position,
                15
            )
            
            # Etiqueta
            label = self.font_small.render("OBJETIVO", True, (0, 0, 0))
            label_rect = label.get_rect()
            label_rect.center = (self.env.goal_position[0], self.env.goal_position[1] - 25)
            self.screen.blit(label, label_rect)
    
    def draw_ui(self):
        """Dibujar interfaz de usuario"""
        # Estado del robot
        status_text = f"Estado: {self.robot.current_action or 'parado'}"
        status_surface = self.font_medium.render(status_text, True, (0, 0, 0))
        self.screen.blit(status_surface, (10, 10))
        
        # Posición
        pos_text = f"Posición: ({int(self.robot.position[0])}, {int(self.robot.position[1])})"
        pos_surface = self.font_small.render(pos_text, True, (0, 0, 0))
        self.screen.blit(pos_surface, (10, 50))
        
        # Orientación
        angle_deg = int(np.degrees(self.robot.orientation) % 360)
        angle_text = f"Orientación: {angle_deg}°"
        angle_surface = self.font_small.render(angle_text, True, (0, 0, 0))
        self.screen.blit(angle_surface, (10, 75))
        
        # Objetos detectados
        sensor_readings = self.robot.get_sensor_readings()
        if sensor_readings['camera_objects']:
            obj_text = "Objetos detectados:"
            obj_surface = self.font_small.render(obj_text, True, (0, 0, 0))
            self.screen.blit(obj_surface, (10, 110))
            
            for i, obj in enumerate(sensor_readings['camera_objects'][:3]):  # Máximo 3
                obj_info = f"  • {obj['name']} ({obj['distance']:.0f}px)"
                obj_surface = self.font_small.render(obj_info, True, (0, 100, 0))
                self.screen.blit(obj_surface, (10, 135 + i * 20))
        
        # Controles
        controls = [
            "Controles:",
            "WASD - Mover robot",
            "Click - Establecer objetivo",
            "R - Reiniciar posición",
            "ESC - Salir"
        ]
        
        for i, control in enumerate(controls):
            color = (50, 50, 50) if i == 0 else (100, 100, 100)
            control_surface = self.font_small.render(control, True, color)
            self.screen.blit(control_surface, (self.env.width - 200, 10 + i * 25))
    
    def render(self):
        """Renderizar frame completo"""
        self.draw_environment()
        self.draw_goal()
        self.draw_sensors()
        self.draw_robot()
        self.draw_ui()
        
        pygame.display.flip()
        self.clock.tick(self.fps)