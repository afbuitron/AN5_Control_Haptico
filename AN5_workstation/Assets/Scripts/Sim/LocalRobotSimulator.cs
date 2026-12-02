using System.Collections.Generic;
using System.Globalization;
using System.Text.RegularExpressions;
using UnityEngine;

/// Robot simulado 100% local para el modo Simulacion (RobotMode.IsSimulation):
/// reemplaza al par rosbridge + an5_mock_sim/mock_cmd_server.py sin ROS de por
/// medio. Ros2CommandSender le entrega cada comando en vez de publicarlo en
/// /api_command, y este componente le inyecta el estado resultante a los mismos
/// suscriptores que en modo real reciben current_joint_position,
/// current_cartesian_position, setpoint_cartesian_position y nonrt_state_data --
/// asi todos los paneles (sliders, cola, trayectorias, graficos) funcionan
/// sin cambios y sin saber en que modo estan.
///
/// Port de mock_cmd_server.py: misma gramatica de comandos (JNTPoint, CARTPoint,
/// MoveJ/MoveL, SplineStart/SplinePTP/SplineEnd, StopMotion y el mismo conjunto de
/// comandos aceptados como no-op), misma interpolacion articular (duracion segun el
/// joint mas lento a speed%, acotada a [0.2s, 8s]; ease in/out con empalme continuo
/// entre segmentos de una cadena de SplinePTP) y la misma pose inicial que
/// sim.launch.py. Dos diferencias deliberadas:
///   - Los puntos CART se resuelven con FR5AnalyticIK (IK local de la app) en vez del
///     solver numerico del mock.
///   - La pose cartesiana publicada sale de LocalForwardKinematics (cadena DH), la
///     misma que usa FR5AnalyticIK -- el mock usaba la cadena del URDF, que difiere
///     unos cm en el ultimo eslabon; con DH un punto de trayectoria cargado en
///     cartesianas se ve exactamente en la posicion pedida.
public class LocalRobotSimulator : MonoBehaviour
{
    public static LocalRobotSimulator Instance { get; private set; }

    [Tooltip("Pose articular inicial (grados). Ajustada a la posición real del robot.")]
    public float[] initialJointsDeg = { -89.76f, -76.38f, 108.07f, -119.16f, -88.74f, -69.72f };

    [Tooltip("Frecuencia de publicacion del estado hacia los suscriptores (Hz), como joint_states_rate_hz del mock.")]
    public float publishRateHz = 50f;

    [Tooltip("Solo en Simulación pura (no en Espejo, donde el real debe poder seguirlo): multiplica la " +
             "velocidad de los movimientos y del jog en vivo del robot simulado. 1 = como antes, " +
             "igual que el robot real; mayor = animación más ágil.")]
    [Range(1f, 3f)]
    public float simSpeedMultiplier = 1.5f;

    float SpeedMul => RobotMode.IsMirror ? 1f : Mathf.Max(1f, simSpeedMultiplier);

    const float MinMoveDuration = 0.2f;
    const float MaxMoveDuration = 8f;

    [Tooltip("Modo Espejo: velocidad máxima por eje (deg/s) del robot simulado, que el real " +
             "sigue por ServoJ. Debe quedar por debajo de servo_max_speed_deg_s del nodo " +
             "(15 deg/s) dividido por 1.5, porque la curva suavizada de MoveJ alcanza 1.5 " +
             "veces la velocidad media.")]
    public float mirrorMaxJointSpeedDegPerSec = 10f;

    [Header("Jog en vivo continuo (sliders, Falcon, Xbox)")]
    [Tooltip("Aceleración máxima por eje (deg/s²) del seguimiento continuo en Simulación.")]
    public float streamAccelDegPerSec2 = 120f;
    [Tooltip("Aceleración máxima por eje (deg/s²) del seguimiento continuo en Espejo. Debe " +
             "quedar por debajo de servo_max_accel_deg_s2 del nodo (80) para que el real no se atrase.")]
    public float mirrorStreamAccelDegPerSec2 = 40f;

    // Seguimiento continuo: en vez de un MoveJ por cada paso del jog (cada uno
    // acelera y frena hasta 0 -> velocidad en diente de sierra a 10 Hz, que el
    // robot real copiaba por ServoJ como vibración), el simulado persigue el
    // último objetivo con velocidad y aceleración limitadas por eje.
    float[] _streamTarget;
    readonly float[] _streamVel = new float[6];
    float _streamSpeedPct = 10f;
    bool _streamActive;

    // En Espejo un movimiento puede durar mucho más que 8 s a 3 deg/s; este tope
    // solo evita duraciones absurdas.
    const float MirrorMaxMoveDuration = 600f;

    // Velocidad maxima por joint (deg/s): JOINT_LIMITS[i][2] del mock (3.15/3.20 rad/s).
    static readonly float[] MaxJointSpeedDegPerSec =
        { 180.48f, 180.48f, 180.48f, 183.35f, 183.35f, 183.35f };

    static readonly HashSet<string> NoOpCommands = new HashSet<string>
    {
        "DragTeachSwitch", "RobotEnable", "SetSpeed", "Mode", "SetToolCoord",
        "SetToolList", "SetExToolCoord", "SetExToolList", "SetWObjCoord",
        "SetWObjList", "SetLoadWeight", "SetLoadCoord", "SetRobotInstallPos",
        "SetRobotInstallAngle", "SetAnticollision", "SetCollisionStrategy",
        "SetLimitPositive", "SetLimitNegative", "ResetAllError",
        "FrictionCompensationOnOff", "SetFrictionValue_level",
        "SetFrictionValue_wall", "SetFrictionValue_ceiling",
        "SetFrictionValue_freedom", "ActGripper", "MoveGripper", "SetDO",
        "SetToolDO", "SetAO", "SetToolAO", "StartJOG", "StopJOG", "ImmStopJOG",
        "MoveC", "Circle", "ServoJTStart", "ServoJT", "ServoJTEnd",
        "NewSplineStart", "NewSplinePoint", "NewSplineEnd",
        "PointsOffsetEnable", "PointsOffsetDisable", "ProgramRun",
    };

    static readonly Regex CommandRegex = new Regex(@"^([A-Za-z_]+)\((.*)\)$");
    static readonly Regex PointRefRegex = new Regex(@"^(JNT|CART)(\d+)$");

    // --- Estado de movimiento (grados), igual que el mock ---
    float[] _currentJnt = new float[6];
    float[] _moveFrom = new float[6];
    float[] _moveTarget = new float[6];
    bool _moveActive;
    float _moveStart;
    float _moveDuration;
    bool _moveEaseIn = true;
    bool _moveEaseOut = true;
    bool _splineChainActive;

    readonly List<float[]> _jntPoints = new List<float[]>();
    readonly List<float[]> _cartPoints = new List<float[]>();
    readonly List<(float[] targetDeg, float speedPct)> _splineQueue = new List<(float[], float)>();

    bool _initialized;
    float _nextPublishTime;

    JointPositionSubscriber _jointSub;
    CartesianPositionSubscriber _cartSub;
    SetpointCartesianPositionSubscriber _setpointSub;
    RobotMotionDoneSubscriber _motionDoneSub;
    MGD_Subscriber _fkSub;
    InverseKinematicsSubscriber _ikSub;

    void Awake()
    {
        Instance = this;
    }

    void OnEnable()
    {
        RobotMode.Changed += OnModeChanged;
    }

    void OnDisable()
    {
        RobotMode.Changed -= OnModeChanged;
    }

    void OnDestroy()
    {
        if (Instance == this) Instance = null;
    }

    // Cambio de modo (RobotMode solo notifica cambios reales).
    //  - Hacia Ejec. Real: el simulador se detiene y NO publica nada; el estado de
    //    los suscriptores pasa a venir solo de ROS (antes se inyectaba una vez el
    //    estado simulado tambien al entrar en modo real).
    //  - Hacia Simulacion: el robot simulado arranca donde estaba el real (ultima
    //    posicion recibida, si existe), para que el cambio de modo no haga saltar el
    //    modelo. La publicacion inmediata llega a ControlArticular por el evento
    //    normal OnJointPositionsUpdated, que actualiza sliders y modelo.
    void OnModeChanged(bool simulation)
    {
        if (!simulation)
        {
            StopMotion();
            return;
        }

        ResolveSubscribers();
        float[] start = null;
        if (_jointSub != null && _jointSub.HasReceivedPositions)
            start = _jointSub.GetLastKnownPositions();
        if (start == null || start.Length != 6)
            start = _initialized ? (float[])_currentJnt.Clone() : (float[])initialJointsDeg.Clone();

        _initialized = true;
        ResetTo(start);
        Publish();
        _nextPublishTime = Time.time + 1f / Mathf.Max(1f, publishRateHz);
    }

    void ResetTo(float[] jointsDeg)
    {
        StopStreaming();
        _currentJnt = (float[])jointsDeg.Clone();
        _moveFrom = (float[])jointsDeg.Clone();
        _moveTarget = (float[])jointsDeg.Clone();
        _moveActive = false;
        _splineChainActive = false;
        _splineQueue.Clear();
    }

    /// <summary>
    /// Sincroniza la postura articular aceptada por los controles manuales.
    /// Cancela movimientos anteriores para evitar que una trayectoria pendiente
    /// sobrescriba la nueva postura.
    /// </summary>
    public bool TrySynchronizeManualPose(float[] jointsDeg)
    {
        if (jointsDeg == null || jointsDeg.Length != 6)
            return false;

        for (int i = 0; i < jointsDeg.Length; i++)
        {
            if (float.IsNaN(jointsDeg[i]) || float.IsInfinity(jointsDeg[i]))
                return false;
        }

        _initialized = true;
        ResetTo(jointsDeg);
        _nextPublishTime = 0f;
        return true;
    }

    /// Jog en vivo: fija el objetivo que el simulado persigue en continuo (con
    /// velocidad = speedPct del máximo, acotada en Espejo, y aceleración limitada).
    /// Llamar cada vez que cambie el objetivo; no hace falta ningún MoveJ.
    public bool StreamJointTarget(float[] targetDeg, float speedPct)
    {
        if (targetDeg == null || targetDeg.Length != 6) return false;
        var clamped = new float[6];
        for (int i = 0; i < 6; i++)
        {
            if (float.IsNaN(targetDeg[i]) || float.IsInfinity(targetDeg[i])) return false;
            clamped[i] = Mathf.Clamp(targetDeg[i], Fr5DhTable.JointMinDeg[i], Fr5DhTable.JointMaxDeg[i]);
        }

        if (!_initialized)
        {
            _initialized = true;
            ResetTo(initialJointsDeg);
        }

        if (!_streamActive)
        {
            // Un movimiento discreto en curso se abandona; se arranca desde
            // reposo en la postura actual.
            _moveActive = false;
            _splineChainActive = false;
            _splineQueue.Clear();
            _moveTarget = (float[])_currentJnt.Clone();
            System.Array.Clear(_streamVel, 0, 6);
            _streamActive = true;
        }
        _streamTarget = clamped;
        _streamSpeedPct = Mathf.Clamp(speedPct, 1f, 100f);
        return true;
    }

    void StopStreaming()
    {
        _streamActive = false;
        _streamTarget = null;
        System.Array.Clear(_streamVel, 0, 6);
    }

    bool StreamMoving
    {
        get
        {
            if (!_streamActive || _streamTarget == null) return false;
            for (int i = 0; i < 6; i++)
                if (Mathf.Abs(_streamVel[i]) > 1e-4f || Mathf.Abs(_streamTarget[i] - _currentJnt[i]) > 1e-3f)
                    return true;
            return false;
        }
    }

    // Perfil de velocidad SINCRONIZADO: las 6 articulaciones van en línea recta
    // (en espacio articular) hacia el objetivo y llegan a la vez. La velocidad
    // escalar es la máxima que aún permite frenar justo en el objetivo
    // (sqrt(2·a·E), E = mayor error), acotada para que NINGUNA articulación pase
    // su vmax; y el cambio de velocidad se escala en común con la aceleración
    // máxima. Antes cada eje se limitaba por separado: en el modo orientación del
    // Falcon la muñeca pedía 16-19 deg/s con tope 10, se quedaba atrás mientras
    // el resto seguía, y la punta (que debe quedar anclada) se desviaba y volvía
    // -> sobresaltos. Ahora, saturada, todo va más lento pero por el mismo camino.
    void TickStream(float dt)
    {
        if (!_streamActive || _streamTarget == null || dt <= 0f) return;
        bool mirror = RobotMode.IsMirror;
        float accel = Mathf.Max(1f, mirror ? mirrorStreamAccelDegPerSec2 : streamAccelDegPerSec2 * SpeedMul);

        var err = new float[6];
        float maxErr = 0f;
        for (int i = 0; i < 6; i++)
        {
            err[i] = _streamTarget[i] - _currentJnt[i];
            maxErr = Mathf.Max(maxErr, Mathf.Abs(err[i]));
        }

        // Velocidad deseada por eje: dirección = err/E, magnitud común.
        var vDes = new float[6];
        if (maxErr > 1e-4f)
        {
            float speed = Mathf.Sqrt(2f * accel * maxErr); // la del eje con mayor error
            for (int i = 0; i < 6; i++)
            {
                float share = Mathf.Abs(err[i]) / maxErr;
                if (share < 1e-6f) continue;
                float vmax = MaxJointSpeedDegPerSec[i] * (_streamSpeedPct / 100f) * SpeedMul;
                if (mirror) vmax = Mathf.Min(vmax, Mathf.Max(0.1f, mirrorMaxJointSpeedDegPerSec));
                speed = Mathf.Min(speed, vmax / share);
            }
            for (int i = 0; i < 6; i++)
                vDes[i] = err[i] / maxErr * speed;
        }

        // Aceleración: el cambio de velocidad se escala en común.
        float maxDv = 0f;
        for (int i = 0; i < 6; i++)
            maxDv = Mathf.Max(maxDv, Mathf.Abs(vDes[i] - _streamVel[i]));
        float k = maxDv > accel * dt ? accel * dt / maxDv : 1f;

        for (int i = 0; i < 6; i++)
        {
            float v = _streamVel[i] + (vDes[i] - _streamVel[i]) * k;
            float next = _currentJnt[i] + v * dt;
            // Llegó (o lo pasaría): fijar en el objetivo y detener el eje.
            if ((_streamTarget[i] - next) * err[i] <= 0f && Mathf.Abs(err[i]) < Mathf.Abs(v * dt) + 1e-3f)
            {
                next = _streamTarget[i];
                v = 0f;
            }
            _currentJnt[i] = next;
            _streamVel[i] = v;
        }
    }

    void Update()
    {
        // En Espejo el simulado tambien corre: es el "maestro" que el robot real
        // sigue por ServoJ (RealMirrorController transmite su postura).
        if (!RobotMode.CommandsGoToLocalSim) return;

        if (!_initialized)
        {
            _initialized = true;
            ResetTo(initialJointsDeg);
        }

        Tick();

        if (Time.time >= _nextPublishTime)
        {
            _nextPublishTime = Time.time + 1f / Mathf.Max(1f, publishRateHz);
            Publish();
        }
    }

    // ------------------------------------------------------------------ //
    //  Comandos (/api_command)
    // ------------------------------------------------------------------ //
    public bool ProcessCommand(string cmd)
    {
        if (string.IsNullOrEmpty(cmd)) return false;
        var m = CommandRegex.Match(cmd.Trim());
        if (!m.Success)
        {
            Debug.LogWarning($"[LocalRobotSimulator] Formato de comando invalido: '{cmd}'");
            return false;
        }

        string func = m.Groups[1].Value;
        string para = m.Groups[2].Value;

        // Cualquier movimiento discreto (o Stop) termina el jog continuo.
        if (func == "MoveJ" || func == "MoveL" || func == "SplineStart" ||
            func == "SplinePTP" || func == "StopMotion")
            StopStreaming();

        switch (func)
        {
            case "JNTPoint":    return DefinePoint(_jntPoints, para, "JNTPoint");
            case "CARTPoint":   return DefinePoint(_cartPoints, para, "CARTPoint");
            case "MoveJ":
            case "MoveL":       return Move(para, func);
            case "SplineStart": _splineQueue.Clear(); return true;
            case "SplinePTP":   return SplinePtp(para);
            case "SplineEnd":   return true; // Tick() arranca la cola sola
            case "StopMotion":  StopMotion(); return true;
            case "GET":         return true;
        }

        if (NoOpCommands.Contains(func)) return true;

        Debug.LogWarning($"[LocalRobotSimulator] Comando no reconocido: '{func}'");
        return false;
    }

    bool DefinePoint(List<float[]> points, string para, string name)
    {
        var parts = para.Split(',');
        if (parts.Length != 7)
        {
            Debug.LogWarning($"[LocalRobotSimulator] {name} requiere 7 parametros, se recibieron {parts.Length}.");
            return false;
        }
        if (!int.TryParse(parts[0], NumberStyles.Integer, CultureInfo.InvariantCulture, out int idx))
            return false;
        var values = new float[6];
        for (int i = 0; i < 6; i++)
            if (!float.TryParse(parts[i + 1], NumberStyles.Float, CultureInfo.InvariantCulture, out values[i]))
                return false;

        if (idx <= 0 || idx > points.Count + 1)
        {
            Debug.LogWarning($"[LocalRobotSimulator] {name}: indice {idx} fuera de rango.");
            return false;
        }
        if (idx <= points.Count) points[idx - 1] = values;
        else points.Add(values);
        return true;
    }

    // Resuelve "JNT<n>" / "CART<n>" a un objetivo articular (grados). Los CART se
    // resuelven con IK local partiendo de seedDeg.
    bool ResolvePointRef(string head, float[] seedDeg, string context, out float[] targetDeg)
    {
        targetDeg = null;
        var m = PointRefRegex.Match(head);
        if (!m.Success)
        {
            Debug.LogWarning($"[LocalRobotSimulator] {context}: punto invalido '{head}'.");
            return false;
        }
        bool isCart = m.Groups[1].Value == "CART";
        int idx = int.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture);
        var points = isCart ? _cartPoints : _jntPoints;
        if (idx <= 0 || idx > points.Count)
        {
            Debug.LogWarning($"[LocalRobotSimulator] {context}: indice {head} fuera de rango.");
            return false;
        }

        float[] p = points[idx - 1];
        if (!isCart)
        {
            targetDeg = (float[])p.Clone();
            return true;
        }

        var result = FR5AnalyticIK.Solve(p[0], p[1], p[2], p[3], p[4], p[5], seedDeg);
        if (!result.Success)
        {
            Debug.LogWarning($"[LocalRobotSimulator] {context}({head}): {result.FailureReason}; no se mueve.");
            return false;
        }
        targetDeg = result.JointsDeg;
        return true;
    }

    static float ParseSpeed(string s)
    {
        return float.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out float v) ? v : 50f;
    }

    bool Move(string para, string func)
    {
        var parts = para.Split(',');
        if (parts.Length < 2)
        {
            Debug.LogWarning($"[LocalRobotSimulator] {func}: se esperaba \"JNT<idx>,speed\".");
            return false;
        }
        if (!ResolvePointRef(parts[0], _currentJnt, func, out float[] target)) return false;
        // Si llega un MoveJ nuevo con otro aun en curso (jog en vivo desde los
        // sliders: pasos pequenos y frecuentes), se empalma sin volver a acelerar
        // desde cero, como ya se hace entre segmentos de SplinePTP.
        bool continuing = _moveActive || _splineChainActive;
        StartMoveTo(target, ParseSpeed(parts[1]), !continuing, true);
        return true;
    }

    bool SplinePtp(string para)
    {
        var parts = para.Split(',');
        if (parts.Length < 2)
        {
            Debug.LogWarning("[LocalRobotSimulator] SplinePTP: se esperaba \"JNT<idx>,speed\".");
            return false;
        }
        // Igual que el mock: los CART se resuelven desde el ultimo punto ya
        // encolado, para que toda la cadena quede en una misma rama del brazo.
        // Se guarda una COPIA del objetivo: Unity reusa JNTPoint(1..5) por lote.
        float[] seed = _splineQueue.Count > 0 ? _splineQueue[_splineQueue.Count - 1].targetDeg : _currentJnt;
        if (!ResolvePointRef(parts[0], seed, "SplinePTP", out float[] target)) return false;
        _splineQueue.Add((target, ParseSpeed(parts[1])));
        return true;
    }

    void StopMotion()
    {
        _moveTarget = (float[])_currentJnt.Clone();
        _moveActive = false;
        _splineChainActive = false;
        _splineQueue.Clear();
    }

    void StartMoveTo(float[] targetDeg, float speedPct, bool easeIn, bool easeOut)
    {
        var clamped = new float[6];
        for (int i = 0; i < 6; i++)
            clamped[i] = Mathf.Clamp(targetDeg[i], Fr5DhTable.JointMinDeg[i], Fr5DhTable.JointMaxDeg[i]);

        _moveFrom = (float[])_currentJnt.Clone();
        _moveTarget = clamped;
        _moveStart = Time.time;
        _moveDuration = EstimateDuration(_currentJnt, clamped, speedPct);
        _moveEaseIn = easeIn;
        _moveEaseOut = easeOut;
        _moveActive = true;
        _splineChainActive = !easeOut;
    }

    float EstimateDuration(float[] from, float[] to, float speedPct)
    {
        speedPct = Mathf.Clamp(speedPct, 1f, 100f);
        bool mirror = RobotMode.IsMirror;
        float worst = 0f;
        for (int i = 0; i < 6; i++)
        {
            float vmax = MaxJointSpeedDegPerSec[i] * (speedPct / 100f) * SpeedMul;
            // Espejo: nunca más rápido que mirrorMaxJointSpeedDegPerSec, para que
            // el robot real (limitado en el nodo) pueda seguir al simulado.
            if (mirror) vmax = Mathf.Min(vmax, Mathf.Max(0.1f, mirrorMaxJointSpeedDegPerSec));
            if (vmax <= 1e-6f) continue;
            worst = Mathf.Max(worst, Mathf.Abs(to[i] - from[i]) / vmax);
        }
        return Mathf.Clamp(worst, MinMoveDuration, mirror ? MirrorMaxMoveDuration : MaxMoveDuration);
    }

    // Mismo esquema que mock._tick_joint_states: avanza el movimiento activo y,
    // cuando termina, arranca el siguiente punto de la cola de spline.
    void Tick()
    {
        if (_streamActive)
        {
            TickStream(Time.deltaTime);
            return;
        }

        if (_moveActive)
        {
            float t = _moveDuration <= 0f ? 1f : Mathf.Min(1f, (Time.time - _moveStart) / _moveDuration);
            float eased;
            if (_moveEaseIn && _moveEaseOut) eased = t * t * (3f - 2f * t);
            else if (_moveEaseIn)            eased = t * t;
            else if (_moveEaseOut)           eased = 1f - (1f - t) * (1f - t);
            else                             eased = t;

            for (int i = 0; i < 6; i++)
                _currentJnt[i] = _moveFrom[i] + (_moveTarget[i] - _moveFrom[i]) * eased;

            if (t >= 1f) _moveActive = false;
        }

        if (!_moveActive && _splineQueue.Count > 0)
        {
            var next = _splineQueue[0];
            _splineQueue.RemoveAt(0);
            bool easeIn = !_splineChainActive;
            bool easeOut = _splineQueue.Count == 0;
            StartMoveTo(next.targetDeg, next.speedPct, easeIn, easeOut);
        }
    }

    // ------------------------------------------------------------------ //
    //  Estado hacia los suscriptores (lo que en modo real llega por ROS)
    // ------------------------------------------------------------------ //
    void ResolveSubscribers()
    {
        if (_jointSub == null)      _jointSub      = FindAnyObjectByType<JointPositionSubscriber>(FindObjectsInactive.Include);
        if (_cartSub == null)       _cartSub       = FindAnyObjectByType<CartesianPositionSubscriber>(FindObjectsInactive.Include);
        if (_setpointSub == null)   _setpointSub   = FindAnyObjectByType<SetpointCartesianPositionSubscriber>(FindObjectsInactive.Include);
        if (_motionDoneSub == null) _motionDoneSub = FindAnyObjectByType<RobotMotionDoneSubscriber>(FindObjectsInactive.Include);
        if (_fkSub == null)         _fkSub         = FindAnyObjectByType<MGD_Subscriber>(FindObjectsInactive.Include);
        if (_ikSub == null)         _ikSub         = FindAnyObjectByType<InverseKinematicsSubscriber>(FindObjectsInactive.Include);
    }

    void Publish()
    {
        // En Espejo los suscriptores muestran el robot REAL (llega por ROS); el
        // estado simulado no se inyecta para no mezclar las dos fuentes.
        if (!RobotMode.IsSimulation) return;
        ResolveSubscribers();

        float[] setpoint = _moveActive ? _moveTarget : _currentJnt;

        _jointSub?.InjectLocal(Csv(_currentJnt));
        _cartSub?.InjectLocal(Csv(LocalForwardKinematics.CartesianFromJointsDeg(_currentJnt)));
        _setpointSub?.InjectLocal(Csv(LocalForwardKinematics.CartesianFromJointsDeg(setpoint)));
        _motionDoneSub?.InjectLocalMotionDone(!_moveActive && _splineQueue.Count == 0 && !StreamMoving);
    }

    static string Csv(float[] v)
    {
        var sb = new System.Text.StringBuilder();
        for (int i = 0; i < v.Length; i++)
        {
            if (i > 0) sb.Append(',');
            sb.Append(v[i].ToString("F2", CultureInfo.InvariantCulture));
        }
        return sb.ToString();
    }

    // ------------------------------------------------------------------ //
    //  Topicos de cinematica (input_joint_position / input_cartesian_position)
    //  -- en modo real los atienden MGD_Node y MATLAB; aca se resuelven local
    //  y se entregan a los mismos suscriptores de respuesta.
    // ------------------------------------------------------------------ //
    public void ProcessTopic(string topic, string data, string directaTopic, string inversaTopic)
    {
        string t = topic.TrimStart('/');
        ResolveSubscribers();

        if (t == directaTopic.TrimStart('/'))
        {
            if (!TryParse6(data, out float[] joints)) return;
            _fkSub?.InjectLocal(Csv(LocalForwardKinematics.CartesianFromJointsDeg(joints)));
            return;
        }

        if (t == inversaTopic.TrimStart('/'))
        {
            if (!TryParse6(data, out float[] cart)) return;
            var result = FR5AnalyticIK.Solve(cart[0], cart[1], cart[2], cart[3], cart[4], cart[5], _currentJnt);
            _ikSub?.InjectLocal(result.Success ? Csv(result.JointsDeg) : "ERROR:" + result.FailureReason);
            return;
        }

        Debug.Log($"[LocalRobotSimulator] Topico '{topic}' sin equivalente local, ignorado: {data}");
    }

    static bool TryParse6(string data, out float[] values)
    {
        values = new float[6];
        var parts = data.Split(',');
        if (parts.Length != 6) return false;
        for (int i = 0; i < 6; i++)
            if (!float.TryParse(parts[i], NumberStyles.Float, CultureInfo.InvariantCulture, out values[i]))
                return false;
        return true;
    }

    // Para inspeccion/pruebas.
    public float[] CurrentJointsDeg => (float[])_currentJnt.Clone();
    public bool IsMoving => _moveActive || _splineQueue.Count > 0 || StreamMoving;
}
