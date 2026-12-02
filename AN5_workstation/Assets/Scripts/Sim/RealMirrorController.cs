using System.Globalization;
using UnityEngine;
using UnityEngine.InputSystem;
using RosSharp.RosBridgeClient;
using StringMsg = RosSharp.RosBridgeClient.MessageTypes.Std.String;

/// Modo ESPEJO (solo en Ejec. Real): el robot simulado local es el "maestro"
/// -- sliders, Falcon, Xbox y trayectorias lo mueven igual que en Simulacion --
/// y el robot real lo sigue en continuo. Este componente transmite la postura
/// articular del simulado a 'servo_target' (publishRateHz) y
/// code/publisher_subscriber.py la convierte en ServoJ cada 8 ms, con velocidad
/// limitada, watchdog y limite de error de seguimiento.
///
/// Activar/desactivar: tecla F8 (toggleKey), casilla mirrorEnabled del
/// Inspector, o EnableMirror()/DisableMirror() desde un boton de UI.
/// Se apaga solo al pasar a Simulacion, al pulsar Stop o si el nodo informa
/// un FAULT por 'servo_status'.
public class RealMirrorController : MonoBehaviour
{
    public static RealMirrorController Instance { get; private set; }

    [Tooltip("Estado pedido del modo espejo (también se puede cambiar con la tecla).")]
    public bool mirrorEnabled = false;

    [Tooltip("Tecla para activar/desactivar el modo espejo.")]
    public Key toggleKey = Key.F8;

    [Tooltip("Frecuencia de envío de la postura del simulado al robot real (Hz).")]
    public float publishRateHz = 50f;

    [Tooltip("Antigüedad máxima (s) de la posición real para poder activar el espejo.")]
    public float feedbackMaxAgeSeconds = 1f;

    [Header("Recuperación automática")]
    [Tooltip("Si el nodo para el espejo por un corte de COMUNICACIÓN con el controlador, " +
             "reactivarlo solo (resincronizando el simulado con la postura real). " +
             "Los errores de seguimiento o rechazos del controlador NO se recuperan solos.")]
    public bool autoRecoverCommFaults = true;
    [Tooltip("Espera antes de reactivar (s).")]
    public float autoRecoverDelaySeconds = 1.0f;
    [Tooltip("Máximo de reactivaciones automáticas por minuto; superado, queda desactivado.")]
    public int maxAutoRecoveriesPerMinute = 5;

    public const string TargetTopic = "servo_target";
    public const string EnableTopic = "servo_enable";
    public const string StatusTopic = "servo_status";

    Ros2CommandSender _sender;
    JointPositionSubscriber _jps;
    RosConnector _rosConnector;
    RosSocket _statusSocket;
    string _statusSubId;
    readonly object _statusLock = new object();
    string _pendingStatus;
    float _nextPublishTime;
    string _lastStatus = "";
    float _recoverAt = -1f;
    readonly System.Collections.Generic.Queue<float> _recoveries = new System.Collections.Generic.Queue<float>();

    // Se crea solo al cargar la escena, para no tener que editar AN5_sim/XR_quest.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Bootstrap()
    {
        if (FindAnyObjectByType<RealMirrorController>(FindObjectsInactive.Include) == null)
            new GameObject("RealMirrorController").AddComponent<RealMirrorController>();
    }

    void Awake() { Instance = this; }

    void OnEnable()
    {
        RobotMode.Changed += OnRobotModeChanged;
    }

    void OnDisable()
    {
        RobotMode.Changed -= OnRobotModeChanged;
        if (RobotMode.IsMirror) DisableMirror("componente desactivado");
    }

    void OnDestroy()
    {
        if (Instance == this) Instance = null;
    }

    void OnApplicationQuit()
    {
        if (RobotMode.IsMirror) DisableMirror("cierre de la aplicación");
    }

    void OnRobotModeChanged(bool simulation)
    {
        if (simulation && (mirrorEnabled || RobotMode.IsMirror))
            DisableMirror("se cambió a Simulación");
    }

    void ResolveRefs()
    {
        if (_sender == null) _sender = FindAnyObjectByType<Ros2CommandSender>(FindObjectsInactive.Include);
        if (_jps == null) _jps = FindAnyObjectByType<JointPositionSubscriber>(FindObjectsInactive.Include);
        if (_rosConnector == null) _rosConnector = FindAnyObjectByType<RosConnector>(FindObjectsInactive.Include);
    }

    void Update()
    {
        var kb = Keyboard.current;
        if (kb != null && kb[toggleKey].wasPressedThisFrame)
        {
            mirrorEnabled = !mirrorEnabled;
            _recoverAt = -1f; // la decisión del usuario cancela una reactivación pendiente
        }

        if (mirrorEnabled && !RobotMode.IsMirror) EnableMirror();
        else if (!mirrorEnabled && RobotMode.IsMirror) DisableMirror("desactivado por el usuario");

        EnsureStatusSubscription();
        HandleStatus();
        TryAutoRecover();

        if (!RobotMode.IsMirror) return;

        if (Time.unscaledTime < _nextPublishTime) return;
        _nextPublishTime = Time.unscaledTime + 1f / Mathf.Max(1f, publishRateHz);

        var sim = LocalRobotSimulator.Instance;
        if (sim == null || _sender == null) return;
        float[] q = SafeMirrorTarget(sim.CurrentJointsDeg);
        if (q == null) return;
        var sb = new System.Text.StringBuilder(64);
        for (int i = 0; i < 6; i++)
        {
            if (i > 0) sb.Append(',');
            sb.Append(q[i].ToString("F3", CultureInfo.InvariantCulture));
        }
        if (!_sender.PublishToRos(TargetTopic, sb.ToString()))
            DisableMirror("se perdió la conexión con ROS");
    }

    // Última postura enviada al real que pasó la caja de seguridad.
    float[] _lastSafeTarget;
    float _nextUnsafeLogTime;

    // Caja de seguridad aplicada AL ROBOT REAL: en Espejo cualquier fuente (Falcon,
    // Xbox, sliders, trayectorias, cola de coordenadas) mueve el simulado, y no
    // todas pasan por ControlArticular. Aquí se valida la transición desde la
    // posición MEDIDA del real hasta la postura simulada; si la punta saldría de
    // la caja, el real se queda en la última postura segura (se sigue publicando
    // para que el watchdog del nodo no lo saque del modo servo).
    float[] SafeMirrorTarget(float[] simPose)
    {
        if (simPose == null || simPose.Length != 6) return _lastSafeTarget;
        float[] measured = _jps != null && _jps.HasFreshData(feedbackMaxAgeSeconds)
            ? _jps.GetLastKnownPositions() : null;
        if (measured == null) return _lastSafeTarget; // sin realimentación: no avanzar

        if (ToolWorkspaceSafety.IsSafeTransition(measured, simPose, out string reason))
        {
            _lastSafeTarget = (float[])simPose.Clone();
            return _lastSafeTarget;
        }

        if (Time.unscaledTime >= _nextUnsafeLogTime)
        {
            _nextUnsafeLogTime = Time.unscaledTime + 1f;
            Debug.LogWarning("[ESPEJO SEGURIDAD] El robot real se detiene en la última postura segura: " + reason);
        }
        return _lastSafeTarget ?? (float[])measured.Clone();
    }

    /// Activa el espejo: exige Ejec. Real, conexión ROS y posición real reciente.
    /// El simulado arranca exactamente en la postura real medida, así el robot
    /// real no salta al empezar.
    public bool EnableMirror()
    {
        ResolveRefs();
        string reason = null;
        if (RobotMode.IsSimulation) reason = "solo disponible en Ejec. Real";
        else if (_sender == null) reason = "no hay Ros2CommandSender";
        else if (_jps == null || !_jps.HasFreshData(feedbackMaxAgeSeconds))
            reason = "no hay posición reciente del robot real";
        else if (LocalRobotSimulator.Instance == null) reason = "no hay LocalRobotSimulator";

        float[] measured = reason == null ? _jps.GetLastKnownPositions() : null;
        if (reason == null && !LocalRobotSimulator.Instance.TrySynchronizeManualPose(measured))
            reason = "no se pudo sincronizar el simulado con el robot real";
        if (reason == null && !_sender.PublishToRos(EnableTopic, "1"))
            reason = "ROS no está conectado";

        if (reason != null)
        {
            mirrorEnabled = false;
            Debug.LogWarning("[ESPEJO] No se activó: " + reason + ".");
            return false;
        }

        RobotMode.SetMirror(true);
        _lastSafeTarget = (float[])measured.Clone();
        _nextPublishTime = 0f;
        Debug.Log("[ESPEJO] Activado: el robot real seguirá al simulado (F8 para desactivar).");
        return true;
    }

    public void DisableMirror(string why)
    {
        mirrorEnabled = false;
        ResolveRefs();
        _sender?.PublishToRos(EnableTopic, "0");
        if (RobotMode.IsMirror)
        {
            RobotMode.SetMirror(false);
            Debug.Log("[ESPEJO] Desactivado: " + why + ".");
        }
    }

    // Reactiva el espejo tras un corte de comunicación, con límite por minuto
    // para no quedar en un bucle de arranques si el enlace está realmente caído.
    void TryAutoRecover()
    {
        if (_recoverAt < 0f || Time.unscaledTime < _recoverAt) return;
        _recoverAt = -1f;
        if (RobotMode.IsSimulation || RobotMode.IsMirror) return;

        float now = Time.unscaledTime;
        while (_recoveries.Count > 0 && now - _recoveries.Peek() > 60f) _recoveries.Dequeue();
        if (_recoveries.Count >= maxAutoRecoveriesPerMinute)
        {
            Debug.LogWarning("[ESPEJO] Demasiados cortes de comunicación (" + _recoveries.Count +
                             " en 1 min): no se reactiva solo. Revisa el cable/adaptador y pulsa F8.");
            return;
        }
        _recoveries.Enqueue(now);
        _lastStatus = ""; // aceptar de nuevo los mismos estados del nodo
        Debug.Log("[ESPEJO] Reactivando automáticamente tras corte de comunicación...");
        mirrorEnabled = true;
        if (!EnableMirror())
            _recoverAt = now + 2f; // p.ej. aún no hay posición reciente: reintentar
    }

    // ---- servo_status (FAULT/IDLE/ACTIVE) desde publisher_subscriber ----
    void EnsureStatusSubscription()
    {
        ResolveRefs();
        RosSocket socket = _rosConnector != null ? _rosConnector.RosSocket : null;
        if (socket == null || socket == _statusSocket) return;
        try
        {
            _statusSubId = socket.Subscribe<StringMsg>(StatusTopic, OnStatus, 0);
            _statusSocket = socket;
        }
        catch (System.Exception e)
        {
            Debug.LogWarning("[ESPEJO] No se pudo suscribir a " + StatusTopic + ": " + e.Message);
            _statusSocket = socket; // no reintentar cada frame sobre el mismo socket
        }
    }

    // Hilo de red: solo se guarda el texto; se procesa en Update.
    void OnStatus(StringMsg msg)
    {
        lock (_statusLock) _pendingStatus = msg.data;
    }

    void HandleStatus()
    {
        string status;
        lock (_statusLock)
        {
            status = _pendingStatus;
            _pendingStatus = null;
        }
        if (status == null || status == _lastStatus) return;
        _lastStatus = status;

        if (status.StartsWith("FAULT"))
        {
            string reason = status.Substring(6);
            Debug.LogError("[ESPEJO] El nodo detuvo el robot: " + reason);
            DisableMirror("FAULT en el robot real");
            if (autoRecoverCommFaults && reason.StartsWith("COMM"))
                _recoverAt = Time.unscaledTime + Mathf.Max(0.2f, autoRecoverDelaySeconds);
        }

        else
        {
            Debug.Log("[ESPEJO] Estado del nodo: " + status);
        }
    }
}
