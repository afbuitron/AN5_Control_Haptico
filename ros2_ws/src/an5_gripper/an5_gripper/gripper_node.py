"""gripper_node: pinza Hitbot EFG-FS del AN5 en ROS 2 (Fase 3, control de la pinza).

La pinza (versión E/S digital) cuelga de una salida digital del controlador
Fairino: señal activa = ABRE, sin señal = CIERRA. El nodo la gobierna por
Modbus TCP contra el esclavo del controlador (puerto 502), con el mismo
protocolo que usaba HitbotGripperController en Unity: FC05 para escribir el
coil, FC01 para leerlo, conexión persistente con latido.

Interfaz:
  /gripper/command  std_msgs/Bool     (sub) true = cerrar, false = abrir (lo usa Unity)
  /gripper/closed   std_msgs/Bool     (pub) estado real leído del controlador (latido + cambios)
  /gripper/status   std_msgs/String   (pub, 1 Hz) OK | SIN_CONEXION | DESCONOCIDO
  /gripper/set      std_srvs/SetBool  (srv) data = cerrar; responde cuando el controlador confirma
  /gripper/toggle   std_srvs/Trigger  (srv) alterna

Toda la E/S Modbus va en un hilo propio: los callbacks de ROS solo encolan la
orden (manda la última si llegan varias seguidas), así nunca se bloquea el
executor.
"""

import socket
import struct
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


class ModbusCoilClient:
    """Cliente Modbus TCP mínimo (FC01/FC05) con conexión persistente."""

    def __init__(self, ip, port, unit_id, timeout_s):
        self.ip = ip
        self.port = port
        self.unit_id = unit_id
        self.timeout_s = timeout_s
        self._sock = None
        self._tid = 0

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None

    def _connect(self):
        s = socket.create_connection((self.ip, self.port), timeout=self.timeout_s)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.settimeout(self.timeout_s)
        self._sock = s

    def _recv_exact(self, n):
        buf = b''
        while len(buf) < n:
            chunk = self._sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError('conexión cerrada por el controlador')
            buf += chunk
        return buf

    def _transact(self, pdu):
        try:
            if self._sock is None:
                self._connect()
            self._tid = (self._tid + 1) & 0xFFFF
            frame = struct.pack('>HHHB', self._tid, 0, len(pdu) + 1, self.unit_id) + pdu
            self._sock.sendall(frame)
            header = self._recv_exact(7)
            tid, _proto, length, _unit = struct.unpack('>HHHB', header)
            if length < 2 or length > 260:
                raise ValueError('longitud MBAP inválida')
            body = self._recv_exact(length - 1)
            if tid != self._tid:
                raise ValueError('transacción desfasada')
            if body[0] & 0x80:
                code = body[1] if len(body) > 1 else -1
                raise ValueError(f'excepción Modbus {code}' + (' (dirección no válida)' if code == 2 else ''))
            return body
        except Exception:
            self.close()
            raise

    def write_coil(self, address, value):
        pdu = struct.pack('>BHH', 0x05, address, 0xFF00 if value else 0x0000)
        resp = self._transact(pdu)
        if resp[:5] != pdu:
            raise ValueError('respuesta inesperada a FC05')

    def read_coil(self, address):
        resp = self._transact(struct.pack('>BHH', 0x01, address, 1))
        if len(resp) < 3 or resp[1] < 1:
            raise ValueError('respuesta inesperada a FC01')
        return bool(resp[2] & 0x01)


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_node')
        p = self.declare_parameter
        self.robot_ip = p('robot_ip', '192.168.58.2').value
        self.coil = int(p('coil_address', 316).value)
        self.active_opens = bool(p('active_signal_opens', True).value)
        self.keepalive_s = float(p('keepalive_s', 1.0).value)
        self.retry_window_s = float(p('send_retry_window_s', 1.0).value)
        self.min_toggle_s = float(p('min_toggle_interval_s', 0.2).value)
        self.client = ModbusCoilClient(self.robot_ip, int(p('modbus_port', 502).value),
                                       int(p('unit_id', 1).value), float(p('timeout_s', 0.3).value))

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._request = None            # último estado pedido (True = cerrar)
        self._request_done = {}         # id -> (evento, resultado)
        self._request_id = 0
        self._closed = None             # estado real conocido (None = desconocido)
        self._connected = False
        self._last_toggle = 0.0

        self.pub_closed = self.create_publisher(Bool, '/gripper/closed', 10)
        self.pub_status = self.create_publisher(String, '/gripper/status', 10)
        self.create_subscription(Bool, '/gripper/command', self._on_command, 10)
        # Los servicios esperan la confirmación del controlador: grupo reentrante
        # + executor multihilo para no bloquear tópicos ni temporizadores.
        cbg = ReentrantCallbackGroup()
        self.create_service(SetBool, '/gripper/set', self._srv_set, callback_group=cbg)
        self.create_service(Trigger, '/gripper/toggle', self._srv_toggle, callback_group=cbg)
        self.create_timer(1.0, self._publish_status)

        self._running = True
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()
        self.get_logger().info(
            f'Pinza Hitbot por Modbus {self.robot_ip}:{self.client.port}, coil {self.coil} '
            f'({"activa=abre" if self.active_opens else "activa=cierra"})')

    # ---------------------------------------------------------------- órdenes
    def _coil_value(self, closed):
        return (not closed) if self.active_opens else closed

    def _enqueue(self, closed):
        with self._lock:
            self._request = closed
            self._request_id += 1
            rid = self._request_id
            ev = threading.Event()
            self._request_done[rid] = [ev, None]
        self._wake.set()
        return rid, ev

    def _on_command(self, msg):
        self.get_logger().info(f'Orden por tópico: {"CERRAR" if msg.data else "ABRIR"}')
        self._enqueue(bool(msg.data))

    def _wait_result(self, rid, ev):
        ev.wait(self.retry_window_s + 1.0)
        with self._lock:
            entry = self._request_done.pop(rid, [ev, None])
        return entry[1]

    def _srv_set(self, req, res):
        rid, ev = self._enqueue(bool(req.data))
        err = self._wait_result(rid, ev)
        res.success = err is None
        res.message = ('pinza ' + ('cerrada' if req.data else 'abierta')) if err is None else str(err)
        return res

    def _srv_toggle(self, req, res):
        now = time.monotonic()
        if now - self._last_toggle < self.min_toggle_s:
            res.success = False
            res.message = 'demasiado seguido (antirrebote)'
            return res
        self._last_toggle = now
        target = True if self._closed is None else not self._closed
        rid, ev = self._enqueue(target)
        err = self._wait_result(rid, ev)
        res.success = err is None
        res.message = ('pinza ' + ('cerrada' if target else 'abierta')) if err is None else str(err)
        return res

    # ---------------------------------------------------------------- estado
    def _set_state(self, closed):
        changed = closed != self._closed
        self._closed = closed
        msg = Bool()
        msg.data = closed
        self.pub_closed.publish(msg)
        if changed:
            self.get_logger().info(f'Pinza {"CERRADA" if closed else "ABIERTA"}')

    def _publish_status(self):
        s = String()
        if not self._connected:
            s.data = 'SIN_CONEXION'
        elif self._closed is None:
            s.data = 'DESCONOCIDO'
        else:
            s.data = 'OK'
        self.pub_status.publish(s)

    # ---------------------------------------------------------------- hilo Modbus
    def _loop(self):
        last_io = 0.0
        while self._running and rclpy.ok():
            self._wake.wait(max(0.1, self.keepalive_s * 0.5))
            self._wake.clear()
            with self._lock:
                closed, rid = self._request, self._request_id
                self._request = None

            if closed is not None:
                err = self._send(closed)
                last_io = time.monotonic()
                with self._lock:
                    # Todas las peticiones hasta rid quedan resueltas con este envío.
                    for k in list(self._request_done):
                        if k <= rid and self._request_done[k][1] is None:
                            self._request_done[k][1] = err
                            self._request_done[k][0].set()
                if err is None:
                    self._set_state(closed)
                else:
                    self.get_logger().warning(f'No se pudo {"cerrar" if closed else "abrir"} la pinza: {err}')
                continue

            if time.monotonic() - last_io >= self.keepalive_s:
                last_io = time.monotonic()
                try:
                    coil = self.client.read_coil(self.coil)
                    self._connected = True
                    self._set_state((not coil) if self.active_opens else coil)
                except Exception as e:  # noqa: BLE001
                    if self._connected:
                        self.get_logger().warning(f'Pinza: sin respuesta del controlador ({e})')
                    self._connected = False

    def _send(self, closed):
        value = self._coil_value(closed)
        t0 = time.monotonic()
        attempt = 0
        while True:
            attempt += 1
            try:
                self.client.write_coil(self.coil, value)
                self._connected = True
                ms = (time.monotonic() - t0) * 1000
                self.get_logger().info(f'OK {"cerrar" if closed else "abrir"} en {ms:.0f} ms'
                                       + (f' ({attempt} intentos)' if attempt > 1 else ''))
                return None
            except Exception as e:  # noqa: BLE001
                self._connected = False
                if time.monotonic() - t0 > self.retry_window_s or not self._running:
                    return f'{e} tras {attempt} intentos'
                with self._lock:
                    if self._request is not None:   # llegó otra orden: manda la nueva
                        return 'reemplazada por una orden más reciente'
                time.sleep(min(0.05 * attempt, 0.25))

    def destroy_node(self):
        self._running = False
        self._wake.set()
        self._worker.join(timeout=1.0)
        self.client.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
