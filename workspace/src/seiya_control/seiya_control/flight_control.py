#!/usr/bin/env python3
# LEIA COM ATENÇÃO:
#   É esperado que o drone tenha passado por todas as verificações de pre-arm
#   (Calibração, Bateria, GPS...) antes de executar o script.

import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data # Telemetria de posição

from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import CommandCode
from mavros_msgs.srv import CommandBool, CommandHome, CommandTOL, SetMode, CommandLong
from std_srvs.srv import SetBool

# Pega as conversões matemáticas
from seiya_control.geometry_utils import (
    quaternion_to_yaw, yaw_to_quaternion, wrap_angle,
)


class FlightControl(Node):
    def __init__(self):
        super().__init__('flight_control')

        self.declare_parameter('altitude', 1.7)
        self.altitude_ = self.get_parameter('altitude').value

        # Última pose conhecida (ENU)
        self.x = self.y = self.z = self.yaw = 0.0
        self.has_pose = False

        # Alvo atual de posição: (x, y, z, yaw_rad) ou None (= não publica setpoint)
        self.target: Optional[tuple] = None

        # Clients
        self.arming_client_ = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client_ = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client_ = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.command_client_ = self.create_client(CommandLong, '/mavros/cmd/command')
        self.set_home_client_ = self.create_client(CommandHome, '/mavros/cmd/set_home')

        # Pose atual (único callback de pose do sistema)
        self.create_subscription(
            PoseStamped, '/mavros/local_position/pose',
            self.pose_callback, qos_profile_sensor_data,
        )

        # Setpoint a 20 Hz (Roda apenas quando self.target != None)
        self.setpoint_pub_ = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10
        )
        self.create_timer(0.05, self._publish_setpoint)

        # Utilizado para acionar o GPIO do Gancho
        self.gpio_client_ = self.create_client( 
            SetBool, '/gpio_controller/set_gpio'
        )

        self.get_logger().info('Esperando serviços do MAVROS...')
        self.wait_for_services()
        self.get_logger().info('MAVROS pronto!')

    # -------------------- Serviços e Macros --------------------
    def wait_for_services(self):
        """Espera serviços do MAVROS estarem ativos"""
        for client in (self.arming_client_, self.set_mode_client_,
                       self.takeoff_client_, self.command_client_,
                       self.set_home_client_):
            while not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info('Esperando serviços...')

    def wait(self, seconds: float):
        """Utilizar ao invés do time.sleep()."""
        end = time.monotonic() + seconds
        # Chama uma única execução durante certo intervalo
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _call(self, client, request, name: str):
        """Chama um serviço e devolve a resposta."""
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            self.get_logger().error(f'Falha no serviço: {name}')
            return None
        return future.result()

    def set_gpio(self, value: bool) -> bool:
        """Utilizado para setar o GPIO em nível ALTO ou BAIXO (value)"""
        request = SetBool.Request()
        request.data = value
        response = self._call(self.gpio_client_, request, 'set_gpio')
        if response is not None and response.success:
            self.get_logger().info(f'GPIO setado para {value}: {response.message}')
            return True
        self.get_logger().info('Falha ao setar GPIO.')
        return False

    # -------------------------- Pose --------------------------- 
    def pose_callback(self, msg: PoseStamped):
        """Pega as coordenadas atuais de cada eixo."""
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.z = msg.pose.position.z
        self.yaw = quaternion_to_yaw(msg.pose.orientation)
        self.has_pose = True

    def wait_for_pose(self, timeout: float = 5.0) -> bool:
        """Aguarda receber coordenadas para movimentar."""
        end = time.monotonic() + timeout
        while not self.has_pose and time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.has_pose:
            self.get_logger().error('Sem pose do MAVROS (/mavros/local_position/pose).')
        return self.has_pose

    def _publish_setpoint(self):
        """Publica os setpoints"""
        if self.target is None:
            return
        tx, ty, tz, tyaw = self.target
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = tx, ty, tz

        (msg.pose.orientation.x,
         msg.pose.orientation.y,
         msg.pose.orientation.z, 
         msg.pose.orientation.w) = yaw_to_quaternion(tyaw)
         
        self.setpoint_pub_.publish(msg)

    def stop_setpoints(self):
        """Para de publicar setpoints (necessário antes de LAND/RTL)."""
        self.target = None

    # ------------------------ Navegação -------------------------
    def goto(self, x: Optional[float] = None, y: Optional[float] = None,
             z: Optional[float] = None, yaw: Optional[float] = None,
             tolerance: float = 0.20, yaw_tolerance: float = 5.0,
             timeout: float = 30.0) -> bool:
        """
        Vai até o alvo.
        Obs.: Eixos omitidos (None) mantêm o valor que o drone tinha NO MOMENTO da chamada. 
        x, y, z em metros; yaw em graus.
        Bloqueia até chegar ou estourar o timeout.
        """
        if not self.wait_for_pose():
            return False

        # Define novas coordenadas alvo caso tenha mudança
        tx = self.x if x is None else float(x)
        ty = self.y if y is None else float(y)
        tz = self.z if z is None else float(z)
        tyaw = self.yaw if yaw is None else math.radians(float(yaw))
        self.target = (tx, ty, tz, tyaw)

        self.get_logger().info(
            f'Indo para X={tx:.2f} Y={ty:.2f} Z={tz:.2f} Yaw={math.degrees(tyaw):.1f}°'
        )

        yaw_tol = math.radians(yaw_tolerance) # Tolerância de rotação
        end = time.monotonic() + timeout # Tempo de execução
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            dist = math.dist((self.x, self.y, self.z), (tx, ty, tz)) # Retorna a distância
            yaw_err = abs(wrap_angle(tyaw - self.yaw)) # Retorna o erro obtido de yaw
            if dist < tolerance and yaw_err < yaw_tol:
                self.get_logger().info(
                    f'Alvo alcançado (erro pos: {dist:.2f} m | yaw: {math.degrees(yaw_err):.1f}°)'
                )
                return True  # Target segue ativo

        self.get_logger().info('Timeout ao ir para o alvo.')
        return False

    def wait_altitude(self, altitude: float, tolerance: float = 0.3,
                      timeout: float = 20.0) -> bool:
        """Espera atingir a altitude após o takeoff."""
        end = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if abs(self.z - altitude) < tolerance:
                return True
        return False

    # -------------------- Comandos Ardupilot -------------------- 
    def arm(self) -> bool:
        return self._arm(True)

    def disarm(self) -> bool:
        return self._arm(False)

    def _arm(self, value: bool) -> bool:
        request = CommandBool.Request()
        request.value = value
        response = self._call(self.arming_client_, request, 'arming')

        if value:
            cmd_label = 'armar'
        else:
            cmd_label = 'desarmar'

        if response is not None and response.success:
            self.get_logger().info(f'Sucesso ao {cmd_label}!')
            return True
        if response is not None:
            self.get_logger().info(f'Falha ao {cmd_label}.')
        return False

    def set_mode(self, mode: str) -> bool:
        """Modos: STABILIZE, GUIDED, RTL, LAND..."""
        request = SetMode.Request()
        request.custom_mode = mode
        response = self._call(self.set_mode_client_, request, 'set_mode')
        if response is not None and response.mode_sent:
            self.get_logger().info(f'Modo de voo setado para: {mode}')
            return True
        self.get_logger().info(f'Falha ao setar modo de voo para: {mode}')
        return False

    def takeoff(self, altitude: float) -> bool:
        request = CommandTOL.Request()
        request.min_pitch = 0.0
        request.yaw = 0.0
        # Posição atual
        request.latitude = 0.0   
        request.longitude = 0.0
        request.altitude = altitude
        response = self._call(self.takeoff_client_, request, 'takeoff')
        if response is not None and response.success:
            self.get_logger().info(f'Takeoff acionado, altura: {altitude} m')
            return True
        self.get_logger().info('Falha ao acionar Takeoff.')
        return False

    def land_by_command(self) -> bool:
        """Pouso via MAV_CMD_NAV_LAND."""
        self.stop_setpoints()  # Para o serviço de setpoints

        request = CommandLong.Request()
        request.broadcast = False
        request.command = CommandCode.NAV_LAND
        request.confirmation = 0
        # params 1 ao 7 do CommandLong ficam em 0.0 (Padrão do sistema)

        response = self._call(self.command_client_, request, 'NAV_LAND') # Chama o LAND via código 21
        if response is not None and response.success:
            self.get_logger().info(f'Pouso acionado (result={response.result})')
            return True
        self.get_logger().info('Falha ao acionar pouso.')
        return False

    def set_home_current(self) -> bool:
        request = CommandHome.Request()
        request.current_gps = True
        response = self._call(self.set_home_client_, request, 'set_home')
        if response is not None and response.success:
            self.get_logger().info('Home setada como local atual.')
            return True
        self.get_logger().info('Falha ao setar home.')
        return False

def main(args=None):
    rclpy.init(args=args)
    fc = None
    try:
        fc = FlightControl()
        log = fc.get_logger()
        log.info('=== Missão Teste: Sequência de Voo Básica ===')
        fc.wait(2)

        if not fc.set_home_current():
            log.info('Falha ao definir home, continuando de qualquer forma...')
        fc.wait(2)

        if not fc.set_mode('GUIDED'):
            log.error('Falha ao definir GUIDED. Encerrando...')
            return
        fc.wait(2)

        if not fc.arm():
            log.error('Falha ao armar. Encerrando...')
            return
        fc.wait(2)

        if not fc.takeoff(fc.altitude_):
            log.error('Falha no Takeoff. Encerrando...')
            return
        fc.wait_altitude(fc.altitude_)

        # Exemplos: só X e Y; só yaw; só Z
        fc.goto(yaw=180.0)
        fc.goto(yaw=-180.0)
        fc.wait(3)
        fc.goto(z=3.0)
        fc.wait(3)
        fc.goto(x=1.0, y=1.0)
        fc.wait(3)
        fc.set_gpio(True)
        fc.wait(3)
        if not fc.land_by_command():
            log.error('Falha no pouso. Encerrando...')
            return
        fc.wait(2)
        log.info('=== Missão Concluída ===')

    except KeyboardInterrupt:
        if fc:
            fc.get_logger().info('Voo interrompido pelo usuário')
    except Exception as e:
        if fc:
            fc.get_logger().error(f'Ocorreu um erro: {e}')
    finally:
        if fc:
            fc.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
