"""Modo REAL del AN5/FR5.

Agrupa en un solo launch los tres procesos que hoy se corrian a mano en
terminales separadas (no existia ningun launch file para esto en el
workspace -- fr_ros2 y code no tienen carpeta launch/). No se modifica
ningun archivo de fr_ros2 ni de code: este launch solo ejecuta, sin cambios,
los mismos ejecutables/nodos que ya existian.

Levanta:
  - fr_ros2 / ros2_cmd_server (C++): el driver real. Se conecta por TCP a
    192.168.58.2 (IP hardcodeada en fr_ros2/src/ROS_API.cpp y
    state_feedback.cpp) y hace exit(0) si no logra conectar al arrancar.
    Se lanza con respawn=True, asi que el launch lo reintenta cada 5 s
    hasta que el controlador este accesible (y lo relanza si el proceso
    muere en runtime). El driver ademas reconecta solo sus sockets TCP si
    el controlador cierra la conexion durante la operacion.
  - rosbridge_websocket (puerto 9090), igual que en modo sim.
  - code / publisher_subscriber: igual que en modo sim.
  - an5_falcon / falcon_node: Falcon en ROS 2 (falcon_enabled:=false lo omite).
  - an5_gripper / gripper_node: pinza Hitbot por Modbus (gripper_enabled:=false).
  - an5_trials / trial_logger: registro de pruebas, solo escucha (trials_enabled:=false).

fr_ros2_para.yaml (src/fr_ros2/fr_ros2_para.yaml) NO esta instalado en el
share/ de fr_ros2 (su CMakeLists.txt no lo copia), asi que no se puede
referenciar de forma portable via ament_index. Sus valores por defecto ya
estan hardcodeados en ROS_API.cpp (declare_parameter) y coinciden con el
yaml, asi que el nodo funciona igual sin pasarlo explicitamente. Si
necesitas overridear parametros, pasa fr_ros2_params_file:=/ruta/al/yaml.

NO correr junto con sim.launch.py (choque de /FR_ROS_API_service y de
publishers en nonrt_state_data).
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


ROBOT_IP = '192.168.58.2'


def _network_preflight(context, *args, **kwargs):
    """Revisa la red hacia el controlador al lanzar (solo avisa, no bloquea).

    - Si 192.168.58.2 no responde, el driver no podra conectar (lo reintenta
      cada 5 s por respawn): se avisa con la causa mas probable.
    - Si algun adaptador USB-Ethernet Realtek (r8152) tiene EEE activo, se
      avisa: provoca cortes de 0.4-12 s ("ROBOT INACTIVO" en Unity). Lo deja
      apagado de forma permanente scripts/configurar_red_robot.sh.
    """
    import os
    import subprocess

    msgs = []
    for iface in sorted(os.listdir('/sys/class/net')):
        drv = os.path.realpath(f'/sys/class/net/{iface}/device/driver')
        if os.path.basename(drv) != 'r8152':
            continue
        try:
            out = subprocess.run(['ethtool', '--show-eee', iface], capture_output=True,
                                 text=True, timeout=2).stdout
        except Exception:
            continue
        if 'EEE status: enabled' in out:
            msgs.append(
                f'[RED AN5] AVISO: EEE ACTIVO en {iface}: causa cortes de 0.4-12 s con el '
                f'robot. Ejecuta una vez: sudo bash '
                f'scripts/configurar_red_robot.sh')
        else:
            msgs.append(f'[RED AN5] EEE desactivado en {iface}: OK.')

    try:
        route = subprocess.run(['ip', 'route', 'get', ROBOT_IP], capture_output=True,
                               text=True, timeout=2).stdout.strip().splitlines()
        route = route[0] if route else '?'
        ok = subprocess.run(['ping', '-c', '1', '-W', '1', ROBOT_IP],
                            capture_output=True, timeout=3).returncode == 0
    except Exception:
        route, ok = '?', False
    if ok:
        msgs.append(f'[RED AN5] Controlador {ROBOT_IP} responde ({route}).')
    else:
        msgs.append(
            f'[RED AN5] AVISO: el controlador {ROBOT_IP} NO responde (ruta: {route}). '
            f'El driver reintentara cada 5 s. Si la ruta sale por la Wi-Fi (wlp4s0), el '
            f'perfil "Robot AN5" no esta activo en el adaptador: ejecuta una vez '
            f'sudo bash scripts/configurar_red_robot.sh')
    return [LogInfo(msg=m) for m in msgs]


def _make_ros2_cmd_server_node(context, *args, **kwargs):
    params_file = LaunchConfiguration('fr_ros2_params_file').perform(context)
    parameters = [params_file] if params_file else []
    # MoveJ_blendT: con suavizado (>0, el default de fabrica es 500 ms) el
    # controlador retiene un MoveJ hasta conocer el siguiente para empalmarlos
    # -- en el jog en vivo de Unity eso se ve como "mando un paso, no se mueve;
    # mando otro y hace los dos". -1 = cada MoveJ va a su punto sin esperar al
    # siguiente. Va despues del yaml, asi que este argumento tiene prioridad.
    parameters.append({
        'MoveJ_blendT': float(LaunchConfiguration('movej_blend_t').perform(context)),
    })
    return [Node(
        package='fr_ros2',
        executable='ros2_cmd_server',
        name='FR_ROS_API_node',
        output='screen',
        parameters=parameters,
        # El driver hace exit(0) si no logra conectar al controlador al
        # arrancar; con respawn el launch lo reintenta solo (tanto al inicio
        # como si el proceso muere en runtime) en vez de quedar muerto.
        respawn=True,
        respawn_delay=5.0,
    )]


def generate_launch_description():
    fr_ros2_params_file = DeclareLaunchArgument(
        'fr_ros2_params_file', default_value='',
        description=(
            'Opcional: ruta absoluta a un yaml de parametros para '
            'ros2_cmd_server (p.ej. src/fr_ros2/fr_ros2_para.yaml). No '
            'esta instalado en share/fr_ros2, por eso no hay un default '
            'automatico. Si se deja vacio, se usan los defaults '
            'hardcodeados en ROS_API.cpp (coinciden con el yaml de '
            'fabrica).'))

    movej_blend_t = DeclareLaunchArgument(
        'movej_blend_t', default_value='-1.0',
        description=(
            'Suavizado de MoveJ en ms (parametro MoveJ_blendT del driver). '
            '-1 = sin suavizado: cada MoveJ se ejecuta en cuanto llega (jog en '
            'vivo desde Unity). 0..500 = suavizado; el controlador puede '
            'retener el ultimo MoveJ hasta recibir el siguiente.'))
    rosbridge_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rosbridge_server'),
                'launch', 'rosbridge_websocket_launch.xml',
            ])
        ),
    )

    publisher_subscriber_node = Node(
        package='code',
        executable='publisher_subscriber',
        name='robot_publisher',
        output='screen',
    )

    # --- Nodos de la teleoperacion con el Falcon (Fases 2-4) -----------------
    # falcon_node: adquisicion del Falcon en ROS 2. Si Unity tiene el Falcon
    # abierto en modo Nativo, el nodo espera (ESPERANDO_DISPOSITIVO); en modo Auto
    # Unity lo libera al ver el nodo vivo.
    falcon_enabled = DeclareLaunchArgument(
        'falcon_enabled', default_value='true',
        description='Lanza an5_falcon/falcon_node (adquisicion del Falcon en ROS 2).')
    gripper_enabled = DeclareLaunchArgument(
        'gripper_enabled', default_value='true',
        description='Lanza an5_gripper/gripper_node (pinza Hitbot por Modbus).')
    trials_enabled = DeclareLaunchArgument(
        'trials_enabled', default_value='true',
        description='Lanza an5_trials/trial_logger (registro pasivo de las pruebas).')

    falcon_node = Node(
        package='an5_falcon', executable='falcon_node', name='falcon_node', output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('an5_falcon'), 'config', 'falcon_params.yaml'])],
        condition=IfCondition(LaunchConfiguration('falcon_enabled')),
        respawn=True, respawn_delay=3.0,
    )
    gripper_node = Node(
        package='an5_gripper', executable='gripper_node', name='gripper_node', output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('an5_gripper'), 'config', 'gripper_params.yaml'])],
        condition=IfCondition(LaunchConfiguration('gripper_enabled')),
        respawn=True, respawn_delay=3.0,
    )
    trial_logger_node = Node(
        package='an5_trials', executable='trial_logger', name='trial_logger', output='screen',
        condition=IfCondition(LaunchConfiguration('trials_enabled')),
    )

    return LaunchDescription([
        fr_ros2_params_file,
        movej_blend_t,
        falcon_enabled,
        gripper_enabled,
        trials_enabled,
        OpaqueFunction(function=_network_preflight),
        rosbridge_launch,
        OpaqueFunction(function=_make_ros2_cmd_server_node),
        publisher_subscriber_node,
        falcon_node,
        gripper_node,
        trial_logger_node,
    ])
