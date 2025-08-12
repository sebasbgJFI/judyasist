# scripts/run_simulation.py - VERSIÓN CORREGIDA
import pygame
import sys
import os
import numpy as np
import random

# Agregar el directorio src al path
current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
src_dir = os.path.join(parent_dir, 'src')
sys.path.insert(0, src_dir)

# Importar nuestros módulos (sin 'src.')
from src.simulation.environment import House2DEnvironment
from src.simulation.robot_sim import JudyAsistRobot
from src.simulation.visualizer import SimulationVisualizer

class JudyAsistSimulation:
    """
    Clase principal para ejecutar la simulación de JudyAsist
    """
    
    def __init__(self):
        # Crear entorno y robot
        self.environment = House2DEnvironment(width=1000, height=700)
        self.robot = JudyAsistRobot(self.environment)
        self.visualizer = SimulationVisualizer(self.environment, self.robot)
        
        # Modo automático o manual
        self.auto_mode = False
        self.auto_timer = 0
        
        # Estadísticas
        self.collision_count = 0
        self.goals_reached = 0
        self.total_distance = 0.0
        self.last_position = self.robot.position.copy()
        
        print("🤖 JudyAsist Simulation Started!")
        print("Use WASD para controlar el robot")
        print("Click para establecer objetivos")
        print("Presiona 'A' para modo automático")
        
    def handle_events(self):
        """Manejar eventos de pygame"""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False
            
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return False
                elif event.key == pygame.K_r:
                    self.reset_robot()
                elif event.key == pygame.K_a:
                    self.auto_mode = not self.auto_mode
                    print(f"Modo automático: {'ON' if self.auto_mode else 'OFF'}")
                elif event.key == pygame.K_g:
                    self.set_random_goal()
            
            if event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1:  # Click izquierdo
                    mouse_x, mouse_y = pygame.mouse.get_pos()
                    if self.environment.set_goal(mouse_x, mouse_y):
                        print(f"Objetivo establecido en: ({mouse_x}, {mouse_y})")
                    else:
                        print("No se puede establecer objetivo en esa posición")
        
        return True
    
    def handle_manual_control(self):
        """Manejar control manual del robot"""
        if not self.auto_mode:
            keys = pygame.key.get_pressed()
            
            if keys[pygame.K_w] or keys[pygame.K_UP]:
                success = self.robot.update_position('forward')
                if not success:
                    self.collision_count += 1
            elif keys[pygame.K_s] or keys[pygame.K_DOWN]:
                success = self.robot.update_position('backward')
                if not success:
                    self.collision_count += 1
            elif keys[pygame.K_a] or keys[pygame.K_LEFT]:
                self.robot.update_position('turn_left')
            elif keys[pygame.K_d] or keys[pygame.K_RIGHT]:
                self.robot.update_position('turn_right')
            else:
                self.robot.update_position('stop')
    
    def handle_auto_mode(self):
        """Manejar modo automático simple"""
        if self.auto_mode:
            self.auto_timer += 1
            
            # Cambiar acción cada 30 frames (0.5 segundos a 60 FPS)
            if self.auto_timer % 30 == 0:
                # Leer sensores
                sensors = self.robot.get_sensor_readings()
                
                # Estrategia simple: evitar obstáculos frontales
                front_sensors = sensors['proximity_sensors'][0:3]  # Sensores frontales
                obstacle_ahead = any(s['obstacle_detected'] and s['distance'] < 40 
                                   for s in front_sensors)
                
                if obstacle_ahead:
                    # Girar si hay obstáculo
                    action = random.choice(['turn_left', 'turn_right'])
                else:
                    # Moverse hacia adelante si no hay obstáculos
                    action = 'forward'
                
                # Si hay objetivo, intentar moverse hacia él
                if self.environment.goal_position:
                    goal_x, goal_y = self.environment.goal_position
                    robot_x, robot_y = self.robot.position
                    
                    # Calcular dirección hacia objetivo
                    angle_to_goal = np.arctan2(goal_y - robot_y, goal_x - robot_x)
                    angle_diff = angle_to_goal - self.robot.orientation
                    
                    # Normalizar diferencia de ángulo
                    while angle_diff > np.pi:
                        angle_diff -= 2*np.pi
                    while angle_diff < -np.pi:
                        angle_diff += 2*np.pi
                    
                    # Si no hay obstáculo y estamos desalineados, girar hacia objetivo
                    if not obstacle_ahead and abs(angle_diff) > 0.2:
                        action = 'turn_left' if angle_diff > 0 else 'turn_right'
                
                success = self.robot.update_position(action)
                if not success:
                    self.collision_count += 1
    
    def check_goal_reached(self):
        """Verificar si se alcanzó el objetivo"""
        if self.environment.goal_position:
            distance = np.sqrt(
                (self.robot.position[0] - self.environment.goal_position[0])**2 +
                (self.robot.position[1] - self.environment.goal_position[1])**2
            )
            
            if distance < 30:  # Radio de tolerancia
                print("🎯 ¡Objetivo alcanzado!")
                self.goals_reached += 1
                self.environment.goal_position = None
                # Establecer nuevo objetivo automáticamente en modo auto
                if self.auto_mode:
                    pygame.time.wait(500)  # Pausa breve
                    self.set_random_goal()
    
    def update_statistics(self):
        """Actualizar estadísticas de movimiento"""
        current_pos = self.robot.position
        distance_moved = np.sqrt(
            (current_pos[0] - self.last_position[0])**2 +
            (current_pos[1] - self.last_position[1])**2
        )
        self.total_distance += distance_moved
        self.last_position = current_pos.copy()
    
    def reset_robot(self):
        """Reiniciar posición del robot"""
        self.robot.position = [100, 100]
        self.robot.orientation = 0.0
        self.robot.path_history = [self.robot.position.copy()]
        self.environment.robot_position = self.robot.position
        print("🔄 Robot reiniciado")
    
    def set_random_goal(self):
        """Establecer objetivo aleatorio válido"""
        attempts = 0
        while attempts < 50:
            x = random.randint(50, self.environment.width - 50)
            y = random.randint(50, self.environment.height - 50)
            
            if self.environment.set_goal(x, y):
                print(f"🎯 Objetivo aleatorio establecido en: ({x}, {y})")
                return
            attempts += 1
        
        print("❌ No se pudo establecer objetivo aleatorio")
    
    def run(self):
        """Bucle principal de la simulación"""
        running = True
        
        # Establecer objetivo inicial
        self.set_random_goal()
        
        while running:
            # Manejar eventos
            running = self.handle_events()
            if not running:
                break
            
            # Control del robot
            self.handle_manual_control()
            self.handle_auto_mode()
            
            # Verificar objetivo
            self.check_goal_reached()
            
            # Actualizar estadísticas
            self.update_statistics()
            
            # Renderizar
            self.visualizer.render()
        
        self.cleanup()
    
    def cleanup(self):
        """Limpiar recursos al salir"""
        print(f"\n🏁 Simulación terminada!")
        print(f"📈 Estadísticas finales:")
        print(f"   Total de colisiones: {self.collision_count}")
        print(f"   Objetivos alcanzados: {self.goals_reached}")
        print(f"   Distancia total: {self.total_distance:.1f}px")
        
        pygame.quit()

# Punto de entrada principal
if __name__ == "__main__":
    print("🚀 Iniciando JudyAsist Simulation...")
    print("=" * 50)
    
    try:
        simulation = JudyAsistSimulation()
        simulation.run()
    except KeyboardInterrupt:
        print("\n⏹️ Simulación interrumpida por el usuario")
    except Exception as e:
        print(f"❌ Error durante la simulación: {e}")
        import traceback
        traceback.print_exc()
    finally:
        pygame.quit()
        sys.exit()