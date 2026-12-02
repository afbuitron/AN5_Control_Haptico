import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from frhal_msgs.srv import ROSCmdInterface
import xmlrpc.client
import http.client
import socket
import threading
import time
import math


# Conexion HTTP con timeout de CONEXION corto y reintento, separado del timeout
# de RESPUESTA. El servidor XML-RPC del controlador cierra la conexion tras cada
# llamada, asi que cada lectura y cada ServoJ abren un TCP nuevo. Si se pierde el
# SYN o el SYN-ACK, Linux no lo reenvia hasta 1 s despues: con un unico timeout
# de 0.5 s la llamada fallaba entera y el robot quedaba ~0.54 s sin ServoJ
# (medido 2026-11-13: un corte de 537-540 ms cada 6.8-9 s, y justo despues el
# "bache" al recuperar). En la LAN el saludo TCP tarda < 1 ms: si no responde en
# connect_timeout se abandona ese intento y se abre otro en el acto.
class _FastConnectHTTPConnection(http.client.HTTPConnection):
    def __init__(self, host, connect_timeout, read_timeout, attempts):
        super().__init__(host, timeout=read_timeout)
        self._connect_timeout = connect_timeout
        self._attempts = max(1, attempts)

    def connect(self):
        last = None
        for _ in range(self._attempts):
            try:
                self.sock = socket.create_connection(
                    (self.host, self.port), self._connect_timeout)
                break
            except TimeoutError as e:  # SYN/SYN-ACK perdido: reintentar ya
                last = e
        else:
            raise last
        self.sock.settimeout(self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


# Transporte XML-RPC con timeouts: sin ellos, una llamada colgada al controlador
# congelaba para siempre el hilo que la hizo.
class _TimeoutTransport(xmlrpc.client.Transport):
    def __init__(self, timeout, connect_timeout=0.1, connect_attempts=3):
        super().__init__()
        self._timeout = timeout
        self._connect_timeout = min(connect_timeout, timeout)
        self._connect_attempts = connect_attempts

    def make_connection(self, host):
        if self._connection and host == self._connection[0]:
            return self._connection[1]
        chost, self._extra_headers, _x509 = self.get_host_info(host)
        self._connection = host, _FastConnectHTTPConnection(
            chost, self._connect_timeout, self._timeout, self._connect_attempts)
        return self._connection[1]


# Limites articulares mecanicos (grados), del URDF (mismos que Fr5DhTable en Unity).
JOINT_MIN_DEG = (-175.0, -265.0, -162.0, -265.0, -175.0, -175.0)
JOINT_MAX_DEG = (175.0, 85.0, 162.0, 85.0, 175.0, 175.0)


# Clase que representa el Robot FRC
class FRCRobot:
    # Constructor de la clase. Cada hilo debe usar SU PROPIA instancia:
    # xmlrpc.client.ServerProxy no es seguro entre hilos.
    # timeout corto: una consulta sin respuesta se descarta pronto y se reintenta,
    # en vez de congelar la posicion 1 s (huecos de 1.0/1.5 s medidos).
    def __init__(self, ip, timeout=0.4, slow_timeout=2.0, connect_timeout=0.1, connect_attempts=3,
                 fast_timeout=None, fast_retries=3):
        # Dirección del servidor XML-RPC
        self.server_url = f"http://{ip}:20003/RPC2"
        # Llamadas frecuentes (ServoJ y lectura articular): timeout de RESPUESTA
        # corto y reintento inmediato por una conexion NUEVA. Medido 2026-11-13:
        # cada ~700 llamadas el servidor XML-RPC del controlador deja colgada UNA
        # conexion (>0.5 s), pero una conexion nueva responde en 2-5 ms. Antes se
        # esperaba 0.5 s -> robot 0.51 s sin ServoJ y "bache" al recuperar.
        # Normal: p50 2 ms, p99 4.3 ms. None = sin modo rapido (comportamiento previo).
        self._fast_retries = max(1, fast_retries)
        self.fast_client = None
        if fast_timeout:
            self.fast_client = xmlrpc.client.ServerProxy(
                self.server_url, allow_none=True,
                transport=_TimeoutTransport(fast_timeout, min(connect_timeout, fast_timeout),
                                            connect_attempts))
        self.fast_retries_used = 0  # reintentos que resolvieron un bloqueo (diagnostico)
        # Cliente XML-RPC para comunicarse con el robot (lecturas y ServoJ)
        self.client = xmlrpc.client.ServerProxy(
            self.server_url, allow_none=True,
            transport=_TimeoutTransport(timeout, connect_timeout, connect_attempts))
        # Cliente aparte, con timeout largo, para los comandos que cambian de modo
        # (ServoMoveStart/End, StopMotion, DragTeachSwitch): tardan mas de 150 ms
        # y cortarlos a medias dejaba al controlador en un estado intermedio
        # (error 14 al reintentar).
        self.slow_client = xmlrpc.client.ServerProxy(
            self.server_url, allow_none=True,
            transport=_TimeoutTransport(slow_timeout, connect_timeout, max(5, connect_attempts)))

    # Método para obtener las posiciones de las articulaciones
    def get_joint_positions(self):
        try:
            # Solicita las posiciones articulares al servidor
            joint_pos = self._fast_call('GetActualJointPosDegree', 1)
            # La respuesta es [codigo_error, j1..j6]. Antes no se revisaba el
            # codigo: una respuesta con error (o incompleta) se tomaba como la
            # posicion real -> "error de seguimiento 143 deg" en modo espejo.
            if (not isinstance(joint_pos, (list, tuple)) or len(joint_pos) < 7
                    or int(joint_pos[0]) != 0):
                print(f"Lectura articular descartada: {joint_pos!r}")
                return None
            joints = [float(v) for v in joint_pos[1:7]]
            if any(v != v or abs(v) > 360.0 for v in joints):  # NaN o fuera de rango
                print(f"Lectura articular descartada (valores invalidos): {joints!r}")
                return None
            # Seis ceros exactos = respuesta vacia del controlador (lo que se vio
            # en el incidente del 2026-11-05: el modelo de Unity "plano"), no una
            # postura real: el robot nunca queda con los seis ejes en 0.000.
            if all(abs(v) < 1e-6 for v in joints):
                print("Lectura articular descartada: seis ceros exactos")
                return None
            # Redondea las posiciones a dos decimales
            return [round(pos, 2) for pos in joints]
        except Exception as e:
            print(f"Error obteniendo posiciones de las articulaciones: {e}")
            return None

    # Llamada con reintento por conexion nueva (mismos argumentos: si el
    # controlador ejecutara tarde la llamada abandonada, seria identica).
    def _fast_call(self, method, *args):
        if self.fast_client is None:
            return getattr(self.client, method)(*args)
        last = None
        for attempt in range(self._fast_retries):
            try:
                result = getattr(self.fast_client, method)(*args)
                if attempt:
                    self.fast_retries_used += 1
                return result
            except (TimeoutError, OSError, http.client.HTTPException) as e:
                last = e  # el transporte ya cerro esa conexion; la siguiente es nueva
        raise last

    # --- Modo servo (ServoJ), firmas XML-RPC del SDK oficial para robot v3.7.x ---
    def servo_move_start(self):
        return int(self.slow_client.ServoMoveStart())

    def servo_move_end(self):
        return int(self.slow_client.ServoMoveEnd())

    def servo_j(self, joints_deg, cmd_t):
        # ServoJ(joint_pos[6] deg, axisPos[4] mm, acc, vel, cmdT s, filterT s, gain)
        return int(self._fast_call('ServoJ', [float(v) for v in joints_deg], [0.0, 0.0, 0.0, 0.0],
                                   0.0, 0.0, float(cmd_t), 0.0, 0.0))

    def stop_motion(self):
        return int(self.slow_client.StopMotion())

    def drag_teach_switch(self, state):
        return int(self.slow_client.DragTeachSwitch(int(state)))

    # Método para obtener la posición cartesiana
    def get_cartesian_position(self):
        try:
            # Solicita la posición cartesiana al servidor
            cart_pos = self._fast_call('GetActualTCPPose', 1)
            # Redondea la posición a dos decimales y la retorna en un diccionario
            return {
                'x': round(cart_pos[1], 2),
                'y': round(cart_pos[2], 2),
                'z': round(cart_pos[3], 2),
                'rx': round(cart_pos[4], 2),
                'ry': round(cart_pos[5], 2),
                'rz': round(cart_pos[6], 2)
            }
        except Exception as e:
            print(f"Error obteniendo posición cartesiana: {e}")
            return None


# Clase que publica la información del Robot a través de ROS2
#
# Cambio de latencia (jog en vivo desde Unity): antes la lectura XML-RPC se
# hacia DENTRO de un timer del executor (dos llamadas sincronas cada 20 ms mas
# un log INFO por mensaje). Esas llamadas tardan mas que 20 ms, asi que el timer
# quedaba siempre atrasado: la posicion salia a ~4-9 Hz (medido: media 116 ms,
# picos de 1 s) y el callback de /api_command esperaba en cola detras de ellas,
# retrasando cada comando de Unity. Ahora:
#   - La lectura corre en un hilo propio (con su propio cliente XML-RPC) y
#     publica en cuanto obtiene cada dato; las articulaciones se leen en todos
#     los ciclos y la cartesiana cada `cartesian_every` ciclos.
#   - El executor solo atiende /api_command, asi que cada comando se reenvia al
#     servicio del driver en cuanto llega.
#   - Sin log por mensaje publicado (solo un resumen de frecuencia cada 10 s).
class RobotPublisher(Node):
    # Constructor de la clase
    def __init__(self):
        super().__init__('robot_publisher')

        self.declare_parameter('robot_ip', '192.168.58.2')
        # Periodo objetivo de lectura (s). Si el controlador tarda mas, se lee
        # tan rapido como responda.
        self.declare_parameter('poll_period', 0.02)
        # Leer la pose cartesiana 1 de cada N ciclos (las articulaciones, que
        # son las que mueven el modelo y la seguridad del jog, en todos).
        self.declare_parameter('cartesian_every', 2)
        # --- Modo espejo (ServoJ): Unity transmite la postura del robot simulado
        # por 'servo_target' y este nodo hace que el real la siga en continuo.
        # Velocidad maxima por eje con la que el robot persigue al simulado. Unity
        # limita el simulado a 10 deg/s en Espejo (mirrorMaxJointSpeedDegPerSec);
        # 15 deg/s deja margen para que el real no se quede atras.
        self.declare_parameter('servo_max_speed_deg_s', 15.0)
        # Aceleracion maxima por eje (deg/s^2) del setpoint de ServoJ. Sin este
        # limite cada cambio de objetivo era un escalon de velocidad -> vibracion.
        # Unity acelera el simulado a 40 deg/s^2 en Espejo.
        self.declare_parameter('servo_max_accel_deg_s2', 80.0)
        # Periodo objetivo del bucle de ServoJ (s). Con XML-RPC desde Python un
        # ciclo (ServoJ + lectura 1 de cada N) no baja de forma estable de ~10 ms;
        # pedir 8 ms hacia que el bucle llegara tarde de forma irregular.
        self.declare_parameter('servo_cmd_t', 0.012)
        # cmdT que se ENVIA en cada ServoJ = periodo REAL medido del bucle (media
        # movil), acotado a este rango (Fairino admite 0.001..0.016). Antes cmdT
        # era 8 ms fijo con el bucle a 10-20 ms: el robot recorria el paso en 8 ms
        # y quedaba parado hasta el siguiente -> marcha a tirones / vibracion.
        # Filtro de primer orden (s) sobre el objetivo que llega de Unity: llega
        # en escalones cada 20 ms (50 Hz) y sin filtrar el setpoint se detenia en
        # cada escalon (marcha-parada a 50 Hz). 0 lo desactiva.
        self.declare_parameter('servo_target_filter_s', 0.04)
        # Recuperacion tras un corte: el setpoint no puede ir mas rapido que la
        # velocidad actual del objetivo + este margen (deg/s por eje). Antes, tras
        # un corte de 0.5 s el setpoint "esprintaba" hasta 15 deg/s para alcanzar
        # al objetivo (punta a 60-74 mm/s en vez de 15): el "bache". Con el
        # margen el retraso se recupera poco a poco y sin tiron. Validado
        # reproduciendo la pasada grabada (paso_centro): con 0.5 el pico tras un
        # corte de 0.54 s es 23 mm/s, igual que sin corte (25); con 3.0 era 57.
        self.declare_parameter('servo_catchup_extra_deg_s', 0.5)
        # Timeout de CONEXION TCP de cada llamada (s) e intentos (ver
        # _FastConnectHTTPConnection). La respuesta conserva servo_call_timeout_s.
        self.declare_parameter('servo_connect_timeout_s', 0.1)
        self.declare_parameter('servo_connect_attempts', 3)
        # Timeout de RESPUESTA (s) de ServoJ y de la lectura articular, y
        # reintentos por conexion nueva (ver FRCRobot._fast_call). 0 = desactivado.
        self.declare_parameter('fast_rpc_timeout_s', 0.05)
        self.declare_parameter('fast_rpc_retries', 3)
        self.declare_parameter('servo_cmd_t_min', 0.008)
        self.declare_parameter('servo_cmd_t_max', 0.016)
        # Sin objetivos nuevos de Unity durante este tiempo -> se sale del modo servo.
        # 0.5 s tolera un tiron puntual del Editor de Unity sin cerrar el modo
        # servo (cerrarlo y reabrirlo bloquea la lectura ~1-2 s: "robot inactivo").
        self.declare_parameter('servo_watchdog_s', 0.5)
        # Si el robot medido se separa mas que esto del setpoint -> parada y FAULT.
        self.declare_parameter('servo_max_follow_error_deg', 5.0)
        # Timeout de cada lectura / ServoJ (s). NO bajarlo mucho: con 0.15 s cada
        # timeout cerraba la conexion y abria otra, el servidor XML-RPC del
        # controlador se saturaba de conexiones medio cerradas (FIN-WAIT-1) y
        # respondia cada vez peor (medido 2026-11-05: p90 ~1 s, posicion a 4 Hz).
        # 0.5 s deja margen a respuestas lentas puntuales; el bloqueo de 1 s por
        # SYN perdido al reconectar lo absorbe servo_max_comm_gap_s.
        self.declare_parameter('servo_call_timeout_s', 0.5)
        # Fallos de comunicacion de ServoJ seguidos que se toleran sin salir del
        # modo servo: solo se para si no hay NINGUN ServoJ aceptado durante este
        # tiempo. Antes un unico timeout paraba el robot (frenazo -> temblor).
        self.declare_parameter('servo_max_comm_gap_s', 1.5)
        # En modo servo la posicion se lee 1 de cada N ciclos: leerla en todos
        # duplicaba las llamadas y el ServoJ salia a 17-88 Hz irregulares (cada
        # ServoJ se interpola en cmdT y el robot quedaba esperando -> tirones).
        self.declare_parameter('servo_feedback_every', 3)
        robot_ip = str(self.get_parameter('robot_ip').value)
        self._poll_period = float(self.get_parameter('poll_period').value)
        self._cartesian_every = max(1, int(self.get_parameter('cartesian_every').value))
        self._servo_max_speed = float(self.get_parameter('servo_max_speed_deg_s').value)
        self._servo_cmd_t = float(self.get_parameter('servo_cmd_t').value)
        self._servo_max_accel = float(self.get_parameter('servo_max_accel_deg_s2').value)
        self._servo_target_filter = float(self.get_parameter('servo_target_filter_s').value)
        self._servo_catchup_extra = float(self.get_parameter('servo_catchup_extra_deg_s').value)
        self._connect_timeout = float(self.get_parameter('servo_connect_timeout_s').value)
        self._connect_attempts = int(self.get_parameter('servo_connect_attempts').value)
        self._fast_rpc_timeout = float(self.get_parameter('fast_rpc_timeout_s').value)
        self._fast_rpc_retries = int(self.get_parameter('fast_rpc_retries').value)
        self._servo_cmd_t_min = float(self.get_parameter('servo_cmd_t_min').value)
        self._servo_cmd_t_max = float(self.get_parameter('servo_cmd_t_max').value)
        self._servo_watchdog = float(self.get_parameter('servo_watchdog_s').value)
        self._servo_max_follow = float(self.get_parameter('servo_max_follow_error_deg').value)
        self._servo_call_timeout = float(self.get_parameter('servo_call_timeout_s').value)
        self._servo_max_gap = float(self.get_parameter('servo_max_comm_gap_s').value)
        self._servo_feedback_every = max(1, int(self.get_parameter('servo_feedback_every').value))

        self._servo_lock = threading.Lock()
        self._servo_enabled = False      # pedido por Unity (servo_enable)
        self._servo_target = None        # ultima postura del simulado (deg)
        self._servo_target_time = 0.0
        self._servo_active = False       # ServoMoveStart enviado
        self._servo_fault = None         # texto del fallo; se limpia con enable 0 -> 1
        self._servo_cmd = None           # setpoint enviado en el ultimo ServoJ (deg)
        self._servo_vel = [0.0] * 6      # velocidad del setpoint por eje (deg/s)
        self._servo_target_f = None      # objetivo de Unity filtrado (deg)
        self._servo_target_vel = [0.0] * 6  # velocidad estimada del objetivo (deg/s)
        self._servo_period_ema = None    # periodo real medido del bucle de ServoJ (s)
        self._servo_last_ok = 0.0        # ultimo ServoJ aceptado (monotonic)
        self._servo_comm_failures = 0    # fallos de comunicacion desde el ultimo OK
        self._servo_comm_failures_total = 0
        self._servo_cycle_count = 0
        self._servo_follow_strikes = 0   # lecturas seguidas por encima del limite

        self.joint_publisher_ = self.create_publisher(String, 'current_joint_position', 10)
        self.cartesian_publisher_ = self.create_publisher(String, 'current_cartesian_position', 10)

        # Servidor TCP (clientes externos, p.ej. MATLAB): su propio cliente XML-RPC.
        self.tcp_server = TCPServer(FRCRobot(robot_ip))
        self.tcp_server_thread = threading.Thread(target=self.tcp_server.start_server, daemon=True)
        self.tcp_server_thread.start()

        # Cliente para el servicio de comandos ROSCmdInterface
        self.client = self.create_client(ROSCmdInterface, '/FR_ROS_API_service')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Servicio no disponible, esperando nuevamente...')

        self.subscription = self.create_subscription(
            String, 'api_command', self.listener_callback, 10)

        self.servo_status_publisher_ = self.create_publisher(String, 'servo_status', 10)
        self.create_subscription(String, 'servo_target', self._on_servo_target, 10)
        self.create_subscription(String, 'servo_enable', self._on_servo_enable, 10)

        # Hilo de lectura del robot (su propio cliente XML-RPC).
        self._running = True
        self._poll_robot = FRCRobot(robot_ip, timeout=self._servo_call_timeout,
                                    connect_timeout=self._connect_timeout,
                                    connect_attempts=self._connect_attempts,
                                    fast_timeout=self._fast_rpc_timeout or None,
                                    fast_retries=self._fast_rpc_retries)
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    # ------------------------------------------------------------------
    # Modo espejo: callbacks (hilo del executor) -> estado compartido
    # ------------------------------------------------------------------
    def _on_servo_target(self, msg):
        try:
            values = [float(v) for v in msg.data.split(',')]
        except ValueError:
            return
        if len(values) != 6 or any(v != v for v in values):  # 6 valores, sin NaN
            return
        with self._servo_lock:
            self._servo_target = values
            self._servo_target_time = time.monotonic()

    def _on_servo_enable(self, msg):
        enable = msg.data.strip() in ('1', 'true', 'True', 'on')
        with self._servo_lock:
            if enable and not self._servo_enabled:
                self._servo_fault = None  # re-habilitar limpia un FAULT previo
                self._servo_target = None
            self._servo_enabled = enable
        self.get_logger().info(f'Modo espejo {"solicitado" if enable else "desactivado"} por Unity')

    def _publish_servo_status(self, text):
        msg = String()
        msg.data = text
        self.servo_status_publisher_.publish(msg)

    def _publish_joints(self, joint_positions):
        msg = String()
        msg.data = ','.join(map(str, joint_positions))
        self.joint_publisher_.publish(msg)

    def _servo_end(self, reason, fault=False):
        try:
            self._poll_robot.servo_move_end()
            if fault:
                self._poll_robot.stop_motion()
        except Exception as e:
            self.get_logger().error(f'Error al salir del modo servo: {e}')
        self._servo_active = False
        self._servo_cmd = None
        if fault:
            with self._servo_lock:
                self._servo_fault = reason
            self.get_logger().error(f'Modo espejo detenido: {reason}')
            self._publish_servo_status('FAULT:' + reason)
        else:
            self.get_logger().info(f'Modo espejo en espera: {reason}')
            self._publish_servo_status('IDLE:' + reason)

    # Un ciclo de modo servo. Devuelve la posicion medida (o None).
    def _servo_cycle(self, target, target_age, dt):
        robot = self._poll_robot

        if not self._servo_active:
            # El punto de partida del ServoJ sale de esta lectura: si fuera
            # erronea, el primer ServoJ mandaria al robot a saltar hacia ella.
            # Se exigen dos lecturas validas y coherentes (< 0.5 deg).
            measured = robot.get_joint_positions()
            if measured is None:
                return None
            again = robot.get_joint_positions()
            if again is None or max(abs(a - b) for a, b in zip(measured, again)) > 0.5:
                self.get_logger().warn(
                    f'Lecturas incoherentes al iniciar el espejo ({measured} vs {again}); se reintenta')
                return None
            measured = again
            try:
                robot.drag_teach_switch(0)
                err = robot.servo_move_start()
                if err != 0:
                    # Visto: error 14 al reintentar justo despues de una parada
                    # (el controlador seguia en modo servo). Se cierra el modo
                    # servo anterior y se reintenta una vez.
                    self.get_logger().warn(
                        f'ServoMoveStart devolvio error {err}; cerrando modo servo previo y reintentando')
                    robot.servo_move_end()
                    time.sleep(0.1)
                    err = robot.servo_move_start()
            except Exception as e:
                self._servo_end(f'COMM ServoMoveStart fallo: {e}', fault=True)
                return measured
            if err != 0:
                self._servo_end(f'ServoMoveStart devolvio error {err}', fault=True)
                return measured
            self._servo_active = True
            self._servo_cmd = list(measured)  # arrancar exactamente donde esta el robot
            self._servo_vel = [0.0] * 6
            self._servo_period_ema = None
            self._servo_target_f = list(measured)
            self._servo_target_vel = [0.0] * 6
            self._servo_last_ok = time.monotonic()
            self._servo_comm_failures = 0
            self._servo_cycle_count = 0
            self._servo_follow_strikes = 0
            self.get_logger().info('Modo espejo ACTIVO (ServoJ)')
            self._publish_servo_status('ACTIVE')
            return measured

        if target_age > self._servo_watchdog:
            self._servo_end(f'sin objetivos de Unity durante {target_age:.2f} s')
            return None

        # cmdT = periodo real del bucle (media movil), dentro del rango admitido.
        # Asi el robot tarda en recorrer cada paso justo lo que tarda en llegar
        # el siguiente ServoJ: ni se para entre pasos ni se le acumulan.
        sample = min(max(dt, self._servo_cmd_t_min), 0.05)
        if self._servo_period_ema is None:
            self._servo_period_ema = self._servo_cmd_t
        self._servo_period_ema += 0.1 * (sample - self._servo_period_ema)
        cmd_t = min(max(self._servo_period_ema, self._servo_cmd_t_min), self._servo_cmd_t_max)

        # Avanzar el setpoint hacia el objetivo con velocidad Y aceleracion
        # limitadas por eje (perfil que frena justo en el objetivo, sin sobrepaso).
        # Se integra con cmd_t (el tiempo en que el robot ejecutara este paso), no
        # con dt: un ciclo atrasado ya no produce un paso mas grande (pico de
        # velocidad); como mucho el movimiento es un poco mas lento.
        if self._servo_target_f is None:
            self._servo_target_f = list(self._servo_cmd)
        prev_tf = list(self._servo_target_f)
        if self._servo_target_filter > 0.0:
            alpha = 1.0 - math.exp(-min(dt, 0.05) / self._servo_target_filter)
            tf = self._servo_target_f
            for i in range(6):
                tf[i] += (target[i] - tf[i]) * alpha
            target = tf
        else:
            self._servo_target_f = list(target)
        # Velocidad del objetivo (filtrada ~0.1 s): fija el techo de recuperacion.
        h = min(max(dt, 1e-3), 0.05)
        beta = 1.0 - math.exp(-h / 0.1)
        tv = self._servo_target_vel
        for i in range(6):
            tv[i] += ((target[i] - prev_tf[i]) / h - tv[i]) * beta
        prev_cmd = list(self._servo_cmd)
        cmd = self._servo_cmd
        vel = self._servo_vel
        vmax = self._servo_max_speed
        amax = self._servo_max_accel
        for i in range(6):
            e = target[i] - cmd[i]
            v_stop = math.copysign(math.sqrt(2.0 * amax * abs(e)), e)
            vlim = min(vmax, abs(tv[i]) + self._servo_catchup_extra)
            v_des = max(-vlim, min(vlim, v_stop))
            v = vel[i] + max(-amax * cmd_t, min(amax * cmd_t, v_des - vel[i]))
            nxt = cmd[i] + v * cmd_t
            if (target[i] - nxt) * e <= 0.0 and abs(e) < abs(v * cmd_t) + 1e-3:
                nxt = target[i]  # llego (o lo pasaria): fijar y detener el eje
                v = 0.0
            cmd[i] = max(JOINT_MIN_DEG[i], min(JOINT_MAX_DEG[i], nxt))
            vel[i] = v

        try:
            err = robot.servo_j(cmd, cmd_t)
        except Exception as e:
            # Fallo de COMUNICACION (timeout, conexion cerrada): no se sale del
            # modo servo. El controlador mantiene el ultimo setpoint y el ciclo
            # siguiente reconecta y continua desde el setpoint anterior.
            self._servo_cmd = prev_cmd
            self._servo_vel = [0.0] * 6  # tras un hueco se reanuda desde reposo
            self._servo_comm_failures += 1
            self._servo_comm_failures_total += 1
            gap = time.monotonic() - self._servo_last_ok
            if gap > self._servo_max_gap:
                self._servo_end(
                    f'COMM sin respuesta del controlador durante {gap:.2f} s ({e})', fault=True)
            return None
        if err != 0:
            # El controlador RECHAZO el ServoJ: eso si es un error real.
            self._servo_end(f'ServoJ devolvio error {err}', fault=True)
            return None
        if self._servo_comm_failures:
            self.get_logger().warn(
                f'ServoJ recuperado tras {self._servo_comm_failures} fallo(s) de comunicacion '
                f'({time.monotonic() - self._servo_last_ok:.2f} s sin respuesta)')
            self._servo_comm_failures = 0
        self._servo_last_ok = time.monotonic()

        self._servo_cycle_count += 1
        if self._servo_cycle_count % self._servo_feedback_every != 0:
            return None
        measured = robot.get_joint_positions()
        if measured is not None:
            errs = [abs(cmd[i] - measured[i]) for i in range(6)]
            follow = max(errs)
            if follow > self._servo_max_follow:
                # Un error real persiste; una lectura suelta corrupta no. Se exige
                # que se repita en 2 lecturas seguidas (~50 ms) antes de parar.
                self._servo_follow_strikes += 1
                joint = errs.index(follow) + 1
                if self._servo_follow_strikes >= 2:
                    self._servo_end(
                        f'error de seguimiento {follow:.1f} deg en J{joint} > '
                        f'{self._servo_max_follow:.1f} deg (setpoint={[round(v, 2) for v in cmd]}, '
                        f'medido={measured})', fault=True)
                else:
                    self.get_logger().warn(
                        f'Lectura con error de seguimiento {follow:.1f} deg en J{joint} '
                        f'(setpoint={[round(v, 2) for v in cmd]}, medido={measured}); '
                        'se ignora si no se repite')
                    measured = None  # no publicar una lectura dudosa a Unity
            else:
                self._servo_follow_strikes = 0
        return measured

    # Lee el robot por XML-RPC y publica, fuera del executor de ROS2. En modo
    # espejo, el mismo hilo (y el mismo cliente XML-RPC) intercala ServoJ y la
    # lectura de posicion: un solo cliente para no saturar al controlador.
    def _poll_loop(self):
        cycle = 0
        published = 0
        servo_cycles = 0
        window_start = time.monotonic()
        last_cycle = time.monotonic()
        consecutive_failures = 0
        while self._running and rclpy.ok():
            t0 = time.monotonic()
            dt = t0 - last_cycle
            last_cycle = t0

            with self._servo_lock:
                enabled = self._servo_enabled and self._servo_fault is None
                target = list(self._servo_target) if self._servo_target else None
                target_age = t0 - self._servo_target_time

            servo_mode = enabled and target is not None and (
                self._servo_active or target_age <= self._servo_watchdog)

            if servo_mode:
                joint_positions = self._servo_cycle(target, target_age, dt)
                servo_cycles += 1
                period = self._servo_cmd_t
            else:
                if self._servo_active:
                    self._servo_end('desactivado desde Unity')
                joint_positions = self._poll_robot.get_joint_positions()
                period = self._poll_period

            if joint_positions:
                self._publish_joints(joint_positions)
                published += 1

            # En modo servo la pose cartesiana se lee 1 de cada 8 ciclos (~10 Hz):
            # la necesitan trial_logger (metricas de las pruebas) y registrar_marca.
            # Antes 1 de cada 24 (~3 Hz). Con el reintento rapido de _fast_call no
            # afecta al ritmo del ServoJ.
            cart_every = self._cartesian_every * (4 if servo_mode else 1)
            if cycle % cart_every == 0:
                cart = self._poll_robot.get_cartesian_position()
                if cart:
                    msg = String()
                    msg.data = ','.join(map(str, [
                        cart['x'], cart['y'], cart['z'],
                        cart['rx'], cart['ry'], cart['rz']]))
                    self.cartesian_publisher_.publish(msg)
            cycle += 1

            now = time.monotonic()
            if now - window_start >= 10.0:
                span = now - window_start
                text = f'Posicion articular publicada a {published / span:.1f} Hz'
                if servo_cycles:
                    text += f' | ServoJ a {servo_cycles / span:.1f} Hz'
                    if self._servo_period_ema:
                        text += f' (cmdT {self._servo_period_ema * 1000:.1f} ms)'
                if self._poll_robot.fast_retries_used:
                    text += f' | {self._poll_robot.fast_retries_used} bloqueo(s) del controlador resueltos con reintento'
                    self._poll_robot.fast_retries_used = 0
                    if self._servo_comm_failures_total:
                        text += f' | {self._servo_comm_failures_total} fallo(s) de red tolerados'
                        self._servo_comm_failures_total = 0
                self.get_logger().info(text)
                published = 0
                servo_cycles = 0
                window_start = now

            if joint_positions is None and not servo_mode:
                # Un fallo aislado (consulta perdida) se reintenta enseguida; solo
                # si el controlador no responde de forma seguida se espera mas,
                # para no saturar la red.
                consecutive_failures += 1
                time.sleep(0.02 if consecutive_failures < 5 else 0.5)
            else:
                consecutive_failures = 0
                remaining = period - (time.monotonic() - t0)
                if remaining > 0:
                    time.sleep(remaining)

    # Función que se ejecuta cuando se recibe un mensaje en el tópico 'api_command'
    def listener_callback(self, msg):
        command = msg.data
        self.get_logger().debug(f'Comando recibido: "{command}"')
        self.send_request(command)

    # Envía la solicitud al servicio ROSCmdInterface
    def send_request(self, command):
        req = ROSCmdInterface.Request()
        req.cmd_str = command
        future = self.client.call_async(req)
        future.add_done_callback(lambda f, c=command: self.service_response_callback(f, c))

    # Función que maneja la respuesta del servicio
    def service_response_callback(self, future, command):
        try:
            response = future.result()
            # El driver responde "0" cuando el comando falla.
            if response.cmd_res == '0':
                self.get_logger().warn(f'El driver rechazo el comando "{command}"')
        except Exception as e:
            self.get_logger().error(f'Falla en la llamada al servicio: {e}')

    def destroy_node(self):
        self._running = False
        if self._servo_active:
            try:
                self._poll_robot.servo_move_end()
            except Exception:
                pass
        super().destroy_node()


# Clase que implementa un servidor TCP para enviar datos del robot
class TCPServer:
    # Constructor de la clase
    def __init__(self, robot, host='0.0.0.0', port=20003):
        self.robot = robot
        self.host = host
        self.port = port

    # Inicia el servidor TCP
    def start_server(self):
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            server_socket.bind((self.host, self.port))
        except OSError as e:
            print(f"Servidor TCP no iniciado en {self.host}:{self.port}: {e}")
            return
        server_socket.listen(1)
        print(f"Servidor TCP escuchando en {self.host}:{self.port}")

        while True:
            client_socket, addr = server_socket.accept()
            print(f"Conexión aceptada de {addr}")
            threading.Thread(target=self.handle_client, args=(client_socket,), daemon=True).start()

    # Maneja la comunicación con el cliente conectado
    def handle_client(self, client_socket):
        with client_socket:
            while True:
                try:
                    joint_positions = self.robot.get_joint_positions()
                    cartesian_position = self.robot.get_cartesian_position()

                    if joint_positions:
                        joint_data = ','.join(map(str, joint_positions))
                        client_socket.sendall(f"Joint Positions: {joint_data}\n".encode('utf-8'))

                    if cartesian_position:
                        cart_data = ','.join(map(str, [
                            cartesian_position['x'],
                            cartesian_position['y'],
                            cartesian_position['z'],
                            cartesian_position['rx'],
                            cartesian_position['ry'],
                            cartesian_position['rz']
                        ]))
                        client_socket.sendall(f"Cartesian Position: {cart_data}\n".encode('utf-8'))

                    time.sleep(0.02)

                except Exception as e:
                    print(f"Error manejando cliente TCP: {e}")
                    break


# Función principal que inicia el nodo de ROS2
def main(args=None):
    rclpy.init(args=args)
    robot_publisher = RobotPublisher()
    try:
        rclpy.spin(robot_publisher)
    except KeyboardInterrupt:
        pass
    finally:
        robot_publisher.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# Punto de entrada del script
if __name__ == '__main__':
    main()
