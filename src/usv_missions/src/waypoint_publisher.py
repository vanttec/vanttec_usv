#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

class WaypointPublisher(Node):

    def __init__(self):
        super().__init__('waypoint_publisher')
        self.declare_parameter('usar_trayectoria', False)
        self.declare_parameter('intervalo', 1.0)

        intervalo = self.get_parameter('intervalo').value
        usar_trayectoria = self.get_parameter('usar_trayectoria').value


        self.declare_parameter('coordenadas_x', [0.0])
        self.declare_parameter('coordenadas_y', [0.0])

        self.coordenadas_x = self.get_parameter('coordenadas_x').value
        self.coordenadas_y = self.get_parameter('coordenadas_y').value

        if usar_trayectoria == False:
            self.coordenadas_x = []
            self.coordenadas_y = []
    

        elif len(self.coordenadas_x) != len(self.coordenadas_y):
            print("Error: Las listas deben tener el mismo tamaño.")
            self.coordenadas_x = []
            self.coordenadas_y = []

        else:
            print("Coordenadas del YAML correctas.")

    
        self.indice = 0

        self.publisher_ = self.create_publisher(PoseStamped, 'usv/planning/goal', 10)

        self.subscription = self.create_subscription(
            PoseStamped,
            'waypoints_manuales',
            self.recibir_waypoints,
            10
            )

        self.timer = self.create_timer(intervalo, self.enviar_waypoint)

    def enviar_mensaje(self, xi, yj):
        mensaje = PoseStamped()
        mensaje.pose.position.x=xi
        mensaje.pose.position.y=yj

        self.publisher_.publish(mensaje)


    def recibir_waypoints(self, mensaje):
        if self.indice >= len(self.coordenadas_x):
             x=mensaje.pose.position.x
             y=mensaje.pose.position.y
             self.enviar_mensaje(x,y)
        else:
            print("Espera a que termine la trayectoria.")


    def enviar_waypoint(self):
        if self.indice < len(self.coordenadas_x):
            x = self.coordenadas_x[self.indice]
            y = self.coordenadas_y[self.indice]

            self.enviar_mensaje(x, y)
            self.indice += 1

        else:
            self.timer.cancel()
            print("Trayectoria completa")


def main(args=None):
    rclpy.init(args=args)

    nodo = WaypointPublisher()

    rclpy.spin(nodo)

    nodo.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
