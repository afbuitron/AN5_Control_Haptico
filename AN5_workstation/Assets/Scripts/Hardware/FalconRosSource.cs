using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using UnityEngine;
using UnityEngine.InputSystem;
using RosSharp.RosBridgeClient;
using RosVector3 = RosSharp.RosBridgeClient.MessageTypes.Geometry.Vector3;
using RosUInt32 = RosSharp.RosBridgeClient.MessageTypes.Std.UInt32;
using RosBool = RosSharp.RosBridgeClient.MessageTypes.Std.Bool;
using RosString = RosSharp.RosBridgeClient.MessageTypes.Std.String;
using Debug = UnityEngine.Debug;

/// Falcon leído desde ROS 2 (nodo an5_falcon/falcon_node) en vez del plugin
/// nativo. Lo usa FalconCartesianController cuando su fuente es ROS2 (o Auto
/// con el nodo vivo). Los datos llegan por rosbridge en el hilo de red: aquí
/// solo se guardan (con bloqueo) y se exponen al hilo principal.
///
/// Tópicos: /falcon/position (Vector3, mm), /falcon/buttons (UInt32),
/// /falcon/status, /falcon/calibration, /falcon/calibration_status (String).
/// Publica: /falcon/force (Vector3, N), /falcon/center_hold (Bool),
/// /falcon/calibration_cmd (String: "iniciar"/"cancelar", tecla F10).
public class FalconRosSource : MonoBehaviour
{
    public static FalconRosSource Instance { get; private set; }

    [Tooltip("Tecla para iniciar/cancelar el asistente de calibración del nodo del Falcon.")]
    public Key calibrationKey = Key.F10;

    public struct CalibrationData
    {
        public bool valid;
        public Vector3 centerMm;
        public Vector3 axisMap;
        public int version;
        public string fecha;
    }

    const string TopicPosition = "/falcon/position";
    const string TopicButtons = "/falcon/buttons";
    const string TopicStatus = "/falcon/status";
    const string TopicCalibration = "/falcon/calibration";
    const string TopicCalibrationStatus = "/falcon/calibration_status";
    const string TopicForce = "/falcon/force";
    const string TopicCenterHold = "/falcon/center_hold";
    const string TopicCalibrationCmd = "/falcon/calibration_cmd";

    readonly RosLink _link = new RosLink("FALCON ROS");
    readonly Stopwatch _clock = Stopwatch.StartNew();
    readonly object _lock = new object();
    Vector3 _posMm;
    uint _mask;
    string _status = "";
    CalibrationData _calibration;
    double _posTime = -1, _statusTime = -1;
    readonly ConcurrentQueue<string> _calibMessages = new ConcurrentQueue<string>();

    Vector3 _lastForce;
    double _nextForceTime;
    int _holdSent = -1;     // -1 = nunca enviado
    double _nextHoldTime;
    string _lastLoggedStatus = "";

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Bootstrap()
    {
        if (FindAnyObjectByType<FalconRosSource>(FindObjectsInactive.Include) == null)
            new GameObject("FalconRosSource").AddComponent<FalconRosSource>();
    }

    void Awake()
    {
        Instance = this;
        _link.Register(Setup);
    }

    void OnDestroy()
    {
        if (Instance == this) Instance = null;
    }

    void Setup(RosSocket s)
    {
        s.Subscribe<RosVector3>(TopicPosition, m =>
        {
            lock (_lock)
            {
                _posMm = new Vector3((float)m.x, (float)m.y, (float)m.z);
                _posTime = _clock.Elapsed.TotalSeconds;
            }
        });
        s.Subscribe<RosUInt32>(TopicButtons, m => { lock (_lock) _mask = m.data & 0x0Fu; });
        s.Subscribe<RosString>(TopicStatus, m =>
        {
            lock (_lock)
            {
                _status = m.data ?? "";
                _statusTime = _clock.Elapsed.TotalSeconds;
            }
        });
        s.Subscribe<RosString>(TopicCalibration, m =>
        {
            if (TryParseCalibration(m.data, out CalibrationData c)) lock (_lock) _calibration = c;
        });
        s.Subscribe<RosString>(TopicCalibrationStatus, m => _calibMessages.Enqueue(m.data));
        s.Advertise<RosVector3>(TopicForce);
        s.Advertise<RosBool>(TopicCenterHold);
        s.Advertise<RosString>(TopicCalibrationCmd);
        _holdSent = -1; // reenviar el estado del centrado en el socket nuevo
    }

    void Update()
    {
        _link.Poll();
        while (_calibMessages.TryDequeue(out string msg))
            Debug.Log("[FALCON CALIBRACIÓN] " + msg);

        string status = Status;
        if (NodeAlive && status != _lastLoggedStatus)
        {
            _lastLoggedStatus = status;
            if (status == "SIN_DATOS")
                Debug.LogWarning("[FALCON ROS] El nodo informa que el Falcon no envía datos: revisa su fuente de alimentación.");
            else if (status == "ESPERANDO_DISPOSITIVO")
                Debug.Log("[FALCON ROS] El nodo del Falcon está esperando el dispositivo (se inicializa en ~10 s).");
            else
                Debug.Log("[FALCON ROS] Estado del nodo del Falcon: " + status);
        }

        if (calibrationKey != Key.None && Keyboard.current != null &&
            Keyboard.current[calibrationKey].wasPressedThisFrame)
        {
            bool cancel = Calibrating;
            if (_link.Publish(TopicCalibrationCmd, new RosString { data = cancel ? "cancelar" : "iniciar" }))
                Debug.Log("[FALCON CALIBRACIÓN] " + (cancel ? "Cancelando..." : "Iniciando asistente (instrucciones en esta consola)..."));
            else
                Debug.LogWarning("[FALCON CALIBRACIÓN] Sin conexión con ROS: la calibración la hace el nodo falcon_node (Ejec. Real).");
        }
    }

    // ---------------------------------------------------------------- estado
    double Now => _clock.Elapsed.TotalSeconds;

    /// true si el nodo del Falcon publicó su estado hace menos de 1.5 s.
    public bool NodeAlive
    {
        get { lock (_lock) return _statusTime >= 0 && Now - _statusTime < 1.5; }
    }

    public bool HasFreshPosition(float maxAgeSeconds)
    {
        lock (_lock) return _posTime >= 0 && Now - _posTime <= maxAgeSeconds;
    }

    public string Status { get { lock (_lock) return _status; } }
    public bool Calibrating => Status == "CALIBRANDO";
    public Vector3 PositionMm { get { lock (_lock) return _posMm; } }
    public uint ButtonMask { get { lock (_lock) return _mask; } }
    public CalibrationData Calibration { get { lock (_lock) return _calibration; } }

    // --------------------------------------------------------------- consignas
    /// Fuerza externa (N, ejes del Falcon). El nodo la anula si no llega en 250 ms,
    /// así que mientras no sea cero se reenvía a ~30 Hz.
    public void SetForce(Vector3 force)
    {
        bool zero = force.sqrMagnitude < 1e-6f;
        if (zero && _lastForce.sqrMagnitude < 1e-6f) return; // ya se envió cero
        if (!zero && force == _lastForce && Now < _nextForceTime) return;
        if (_link.Publish(TopicForce, new RosVector3 { x = force.x, y = force.y, z = force.z }))
        {
            _lastForce = force;
            _nextForceTime = Now + 0.033;
        }
    }

    /// Activa/desactiva el centrado del mango (lo aplica el nodo a 1 kHz). Se
    /// reenvía cada 2 s por si el nodo se reinició.
    public void SetCenterHold(bool enabled)
    {
        int v = enabled ? 1 : 0;
        if (v == _holdSent && Now < _nextHoldTime) return;
        if (_link.Publish(TopicCenterHold, new RosBool { data = enabled }))
        {
            _holdSent = v;
            _nextHoldTime = Now + 2.0;
        }
    }

    static bool TryParseCalibration(string text, out CalibrationData c)
    {
        c = new CalibrationData();
        if (string.IsNullOrEmpty(text)) return false;
        foreach (string part in text.Split(';'))
        {
            int eq = part.IndexOf('=');
            if (eq <= 0) continue;
            string key = part.Substring(0, eq), val = part.Substring(eq + 1);
            switch (key)
            {
                case "valid": c.valid = val == "1"; break;
                case "center_mm": c.centerMm = ParseVec(val); break;
                case "axis_map": c.axisMap = ParseVec(val); break;
                case "version": int.TryParse(val, out c.version); break;
                case "fecha": c.fecha = val; break;
            }
        }
        return true;
    }

    static Vector3 ParseVec(string csv)
    {
        string[] p = csv.Split(',');
        if (p.Length != 3) return Vector3.zero;
        float.TryParse(p[0], NumberStyles.Float, CultureInfo.InvariantCulture, out float x);
        float.TryParse(p[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float y);
        float.TryParse(p[2], NumberStyles.Float, CultureInfo.InvariantCulture, out float z);
        return new Vector3(x, y, z);
    }
}
