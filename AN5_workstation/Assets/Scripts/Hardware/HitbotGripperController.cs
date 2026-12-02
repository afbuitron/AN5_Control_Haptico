using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Net.Sockets;
using System.Threading;
using UnityEngine;
using UnityEngine.InputSystem;
using RosBool = RosSharp.RosBridgeClient.MessageTypes.Std.Bool;
using RosString = RosSharp.RosBridgeClient.MessageTypes.Std.String;

/// Pinza Hitbot EFG-FS (versión E/S digital, sin RS485) conectada a una salida
/// digital de herramienta del AN5 (Fairino FR5, controlador V3.7.x).
///
/// La pinza solo tiene dos estados: señal ACTIVA = abre, sin señal = cierra. La
/// velocidad la fija la propia pinza (por E/S no se puede regular ni detener a
/// mitad de recorrido).
///
/// Mando: cada pulsación del botón MINUS del Falcon (FalconButtonMode.Agarre)
/// alterna cerrar/abrir. También la tecla toggleKey, para probar sin Falcon.
///
/// Transporte: Modbus TCP directo al esclavo del controlador (puerto 502), solo
/// en el flanco del botón. Va por un hilo propio con conexión persistente, así
/// que no pasa por ROS ni por XML-RPC y no compite con el ServoJ del brazo ni
/// bloquea el Update de Unity.
///
/// Mapa del esclavo Modbus (manual Fairino 3.8, anexo 1; verificado en el AN5 el
/// 2026-11-05 leyendo el estado en tiempo real del puerto 20004):
///   coil 300..307 = DO0..DO7 de la caja de control
///   coil 316      = Tool DO0  (bit 0 del byte de DO de herramienta)
///   coil 317      = Tool DO1  (bit 1)
/// FC05 (Write Single Coil) con 0xFF00 = activa, 0x0000 = inactiva.
public class HitbotGripperController : MonoBehaviour
{
    public static HitbotGripperController Instance { get; private set; }

    public enum GripperTransport { Auto, ModbusDirecto, ROS2 }

    [Header("Transporte")]
    [Tooltip("Auto: usa el nodo ROS 2 an5_gripper/gripper_node si está vivo (lo lanza " +
             "real.launch.py) y, si no, Modbus directo desde Unity. ModbusDirecto: como antes. " +
             "ROS2: solo el nodo (/gripper/command, /gripper/closed).")]
    public GripperTransport transport = GripperTransport.Auto;

    [Header("Controlador AN5 (esclavo Modbus TCP)")]
    public string robotIp = "192.168.58.2";
    public int modbusPort = 502;
    public byte unitId = 1;

    [Tooltip("Coil de la salida donde está cableada la señal de la pinza. " +
             "316 = Tool DO0, 317 = Tool DO1, 300+n = DOn de la caja de control.")]
    public ushort coilAddress = 316;

    [Tooltip("EFG-FS: señal activa = ABRE, sin señal = CIERRA. Desmarcar si tu cableado es al revés.")]
    public bool activeSignalOpens = true;

    [Header("Mando")]
    [Tooltip("Tecla para alternar la pinza sin el Falcon (Key.None la desactiva).")]
    public Key toggleKey = Key.F9;

    [Tooltip("Tiempo mínimo entre dos conmutaciones (s); filtra rebotes del botón.")]
    [Min(0f)]
    public float minToggleInterval = 0.2f;

    [Tooltip("Timeout de conexión y de respuesta Modbus (ms).")]
    [Range(50, 2000)]
    public int timeoutMs = 300;

    [Tooltip("Lectura del coil cada N s en Ejec. Real: mantiene viva la conexión Modbus " +
             "(el controlador cierra las ociosas) y resincroniza el estado real de la pinza.")]
    [Range(0.2f, 10f)]
    public float keepAliveSeconds = 1.0f;

    [Tooltip("Tiempo total (s) que se reintenta un envío fallido antes de darlo por perdido.")]
    [Range(0.1f, 3f)]
    public float sendRetryWindowSeconds = 1.0f;

    public bool showDebug = true;

    /// true = cerrada, false = abierta, null = desconocido (aún no se leyó ni envió).
    public bool? IsClosed => _stateKnown ? _closed : (bool?)null;

    // Estado lógico (hilo principal).
    bool _closed;
    bool _stateKnown;
    float _lastToggleTime = -10f;

    // Hilo Modbus: solo importa el ÚLTIMO estado pedido (si llegan dos clics
    // seguidos mientras se envía el primero, se manda el más reciente).
    Thread _worker;
    volatile bool _running;
    readonly AutoResetEvent _wake = new AutoResetEvent(false);
    readonly object _reqLock = new object();
    bool _hasRequest;
    bool _requestClosed;
    bool _readInitialState;
    readonly ConcurrentQueue<string> _log = new ConcurrentQueue<string>();
    readonly ConcurrentQueue<bool> _initialState = new ConcurrentQueue<bool>();
    // Resultado de cada envío: (cerrar pedido, éxito).
    readonly ConcurrentQueue<KeyValuePair<bool, bool>> _sendResults = new ConcurrentQueue<KeyValuePair<bool, bool>>();
    // Lectura periódica del coil (estado real, ya traducido a "cerrada").
    readonly ConcurrentQueue<bool> _polledState = new ConcurrentQueue<bool>();
    volatile bool _realMode;
    volatile int _pendingSends; // envíos pedidos aún sin resultado
    TcpClient _client;
    NetworkStream _stream;
    ushort _transactionId;

    // ---- Transporte ROS 2 (nodo gripper_node) ----
    readonly RosLink _ros = new RosLink("PINZA ROS");
    readonly object _rosLock = new object();
    readonly System.Diagnostics.Stopwatch _rosClock = System.Diagnostics.Stopwatch.StartNew();
    double _rosStateTime = -1;
    bool _rosClosed;
    bool _rosStateNew;
    bool _usingRos;
    volatile bool _modbusSuspended; // el hilo Modbus no conecta mientras manda el nodo
    bool? _rosAwait;                // orden enviada por ROS aún sin confirmar
    float _rosAwaitUntil;

    bool RosNodeAlive
    {
        get { lock (_rosLock) return _rosStateTime >= 0 && _rosClock.Elapsed.TotalSeconds - _rosStateTime < 3.0; }
    }

    bool ShouldUseRos()
    {
        if (transport == GripperTransport.ModbusDirecto) return false;
        if (transport == GripperTransport.ROS2) return true;
        return RosNodeAlive;
    }

    // Se crea sola al cargar la escena, como RealMirrorController.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Bootstrap()
    {
        if (FindAnyObjectByType<HitbotGripperController>(FindObjectsInactive.Include) == null)
            new GameObject("HitbotGripperController").AddComponent<HitbotGripperController>();
    }

    void Awake()
    {
        Instance = this;
        _ros.Register(s =>
        {
            // El nodo publica /gripper/closed con cada latido (1 s) y en cada cambio.
            s.Subscribe<RosBool>("/gripper/closed", m =>
            {
                lock (_rosLock)
                {
                    _rosClosed = m.data;
                    _rosStateNew = true;
                    _rosStateTime = _rosClock.Elapsed.TotalSeconds;
                }
            });
            s.Advertise<RosBool>("/gripper/command");
        });
    }

    void OnEnable()
    {
        _running = true;
        _worker = new Thread(WorkerLoop) { IsBackground = true, Name = "HitbotGripperModbus" };
        _worker.Start();
        RobotMode.Changed += OnRobotModeChanged;
        if (!RobotMode.IsSimulation) RequestInitialRead();
    }

    void OnDisable()
    {
        RobotMode.Changed -= OnRobotModeChanged;
        _running = false;
        _wake.Set();
        if (_worker != null && _worker.IsAlive) _worker.Join(timeoutMs * 3);
        _worker = null;
        CloseSocket();
    }

    void OnDestroy()
    {
        if (Instance == this) Instance = null;
    }

    void OnRobotModeChanged(bool simulation)
    {
        // Al pasar a Ejec. Real se lee el coil para que la primera pulsación
        // alterne desde el estado real y no desde el que quedó en Simulación.
        if (!simulation)
        {
            _stateKnown = false;
            RequestInitialRead();
        }
    }

    void Update()
    {
        _realMode = !RobotMode.IsSimulation;
        _ros.Poll();
        bool useRos = ShouldUseRos();
        if (useRos != _usingRos)
        {
            _usingRos = useRos;
            _modbusSuspended = useRos;
            if (useRos) _wake.Set(); // el hilo cierra su conexión Modbus
            Debug.Log(useRos ? "[PINZA] Transporte: nodo ROS 2 (an5_gripper/gripper_node)."
                             : "[PINZA] Transporte: Modbus directo desde Unity.");
        }
        if (useRos) ConsumeRosState();

        while (_sendResults.TryDequeue(out var res))
        {
            if (res.Value) continue;
            // El envío no llegó: si nadie pidió otra cosa después, se vuelve al
            // estado anterior para que la próxima pulsación haga lo esperado.
            if (_stateKnown && _closed == res.Key && _pendingSends == 0)
            {
                _closed = !res.Key;
                Debug.LogWarning("[PINZA] La orden de " + (res.Key ? "CERRAR" : "ABRIR") +
                                 " no llegó al robot; el estado sigue " + (_closed ? "CERRADA" : "ABIERTA") +
                                 ". Pulsa de nuevo.");
            }
        }

        while (_polledState.TryDequeue(out bool polledClosed))
        {
            if (_pendingSends > 0) continue; // hay una orden en curso: manda la orden
            if (!_stateKnown || _closed != polledClosed)
            {
                if (_stateKnown && showDebug)
                    Debug.Log("[PINZA] Estado resincronizado con el robot: " + (polledClosed ? "CERRADA" : "ABIERTA"));
                _closed = polledClosed;
                _stateKnown = true;
            }
        }
        while (_log.TryDequeue(out string msg))
        {
            if (msg.StartsWith("!")) Debug.LogWarning(msg.Substring(1));
            else if (showDebug) Debug.Log(msg);
        }

        while (_initialState.TryDequeue(out bool closed))
        {
            if (_stateKnown) continue; // ya se pulsó antes de que llegara la lectura
            _closed = closed;
            _stateKnown = true;
            if (showDebug)
                Debug.Log("[PINZA] Estado inicial leído (coil " + coilAddress + "): " +
                          (closed ? "CERRADA" : "ABIERTA"));
        }

        if (toggleKey != Key.None && Keyboard.current != null &&
            Keyboard.current[toggleKey].wasPressedThisFrame)
        {
            Toggle("tecla " + toggleKey);
        }
    }

    // Estado real que publica el nodo. Mientras una orden está en curso se
    // ignoran lecturas que aún muestran el estado anterior.
    void ConsumeRosState()
    {
        bool closed, fresh;
        lock (_rosLock)
        {
            fresh = _rosStateNew;
            closed = _rosClosed;
            _rosStateNew = false;
        }
        if (_rosAwait.HasValue)
        {
            if (fresh && closed == _rosAwait.Value)
            {
                _rosAwait = null;
                if (showDebug) Debug.Log("[PINZA] Confirmado por el nodo: " + (closed ? "CERRADA" : "ABIERTA"));
            }
            else if (Time.unscaledTime > _rosAwaitUntil)
            {
                Debug.LogWarning("[PINZA] El nodo no confirmó la orden de " + (_rosAwait.Value ? "CERRAR" : "ABRIR") +
                                 "; el estado sigue " + (closed ? "CERRADA" : "ABIERTA") + ".");
                _rosAwait = null;
                _closed = closed;
                _stateKnown = true;
            }
            return;
        }
        if (!fresh) return;
        if (!_stateKnown || _closed != closed)
        {
            if (_stateKnown && showDebug)
                Debug.Log("[PINZA] Estado resincronizado (nodo ROS 2): " + (closed ? "CERRADA" : "ABIERTA"));
            _closed = closed;
            _stateKnown = true;
        }
    }

    // ---------------- API pública ----------------

    /// Alterna cerrar/abrir. Si el estado aún es desconocido, la primera
    /// pulsación CIERRA.
    public void Toggle(string source = "")
    {
        if (Time.unscaledTime - _lastToggleTime < minToggleInterval) return;
        _lastToggleTime = Time.unscaledTime;
        SetClosed(_stateKnown ? !_closed : true, source);
    }

    public void Close(string source = "") { SetClosed(true, source); }
    public void Open(string source = "") { SetClosed(false, source); }

    public void SetClosed(bool closed, string source = "")
    {
        _closed = closed;
        _stateKnown = true;
        string what = closed ? "CERRAR" : "ABRIR";
        string from = string.IsNullOrEmpty(source) ? "" : " (" + source + ")";

        if (RobotMode.IsSimulation)
        {
            // En Simulación no hay robot que reciba la orden.
            if (showDebug) Debug.Log("[PINZA] " + what + from + " [Simulación: no se envía al robot]");
            return;
        }

        if (_usingRos)
        {
            if (_ros.Publish("/gripper/command", new RosBool { data = closed }))
            {
                _rosAwait = closed;
                _rosAwaitUntil = Time.unscaledTime + 2f;
                if (showDebug) Debug.Log("[PINZA] " + what + from + " -> /gripper/command (ROS 2)");
            }
            else
            {
                _closed = !closed;
                Debug.LogWarning("[PINZA] Sin conexión con ROS: la orden de " + what + " no se envió.");
            }
            return;
        }

        if (showDebug) Debug.Log("[PINZA] " + what + from + " -> coil " + coilAddress +
                                 " = " + (CoilValueFor(closed) ? 1 : 0));
        lock (_reqLock)
        {
            _hasRequest = true;
            _requestClosed = closed;
            _pendingSends++;
        }
        _wake.Set();
    }

    // ---------------- Hilo Modbus ----------------

    bool CoilValueFor(bool closed) { return activeSignalOpens ? !closed : closed; }

    void RequestInitialRead()
    {
        lock (_reqLock) _readInitialState = true;
        _wake.Set();
    }

    void WorkerLoop()
    {
        DateTime lastTransaction = DateTime.MinValue;
        while (_running)
        {
            _wake.WaitOne(TimeSpan.FromSeconds(Mathf.Clamp(keepAliveSeconds, 0.2f, 10f) * 0.5f));
            if (!_running) break;

            if (_modbusSuspended)
            {
                // Manda el nodo ROS 2: no se mantiene una segunda conexión Modbus.
                CloseSocket();
                lock (_reqLock) { _hasRequest = false; _readInitialState = false; _pendingSends = 0; }
                continue;
            }

            bool doRead, doWrite, closed;
            lock (_reqLock)
            {
                doRead = _readInitialState;
                doWrite = _hasRequest;
                closed = _requestClosed;
                _readInitialState = false;
                _hasRequest = false;
            }

            if (doWrite)
            {
                bool value = CoilValueFor(closed);
                var t0 = DateTime.UtcNow;
                // Reintentos con conexión nueva durante sendRetryWindowSeconds: el
                // controlador puede haber cerrado la conexión o el enlace puede
                // tener un corte breve. Si mientras tanto llega otra orden, se
                // abandona esta y se envía la nueva.
                string err = null;
                int attempts = 0;
                bool superseded = false;
                while (true)
                {
                    attempts++;
                    err = WriteCoil(coilAddress, value);
                    if (err == null) break;
                    CloseSocket();
                    if ((DateTime.UtcNow - t0).TotalSeconds > sendRetryWindowSeconds || !_running) break;
                    Thread.Sleep(Math.Min(50 * attempts, 250));
                    lock (_reqLock) superseded = _hasRequest;
                    if (superseded) break;
                }
                lastTransaction = DateTime.UtcNow;
                double ms = (DateTime.UtcNow - t0).TotalMilliseconds;
                // Varias pulsaciones seguidas se agrupan en un solo envío (manda la última),
                // así que lo pendiente es solo si ya hay otra orden en cola.
                lock (_reqLock) _pendingSends = _hasRequest ? 1 : 0;
                if (superseded) continue;
                if (err == null)
                    _log.Enqueue("[PINZA] OK " + (closed ? "cerrar" : "abrir") + " en " + ms.ToString("F0") + " ms" +
                                 (attempts > 1 ? " (" + attempts + " intentos)" : ""));
                else
                    _log.Enqueue("![PINZA] No se pudo escribir el coil " + coilAddress + " en " +
                                 robotIp + ":" + modbusPort + " tras " + attempts + " intentos (" +
                                 ms.ToString("F0") + " ms): " + err);
                _sendResults.Enqueue(new KeyValuePair<bool, bool>(closed, err == null));
            }
            else if (doRead)
            {
                bool coil;
                string err = ReadCoil(coilAddress, out coil);
                if (err != null) { CloseSocket(); err = ReadCoil(coilAddress, out coil); }
                lastTransaction = DateTime.UtcNow;
                if (err == null)
                    _initialState.Enqueue(activeSignalOpens ? !coil : coil);
                else
                    _log.Enqueue("![PINZA] No se pudo leer el estado (coil " + coilAddress + "): " + err +
                                 ". La primera pulsación cerrará.");
            }
            else if (_realMode &&
                     (DateTime.UtcNow - lastTransaction).TotalSeconds >= keepAliveSeconds)
            {
                // Latido: mantiene la conexión abierta y trae el estado real.
                bool coil;
                string err = ReadCoil(coilAddress, out coil);
                lastTransaction = DateTime.UtcNow;
                if (err == null) _polledState.Enqueue(activeSignalOpens ? !coil : coil);
                // Si falla, Transact ya cerró el socket; el siguiente latido o
                // envío reconecta. No se avisa por cada latido perdido.
            }
        }
        CloseSocket();
    }

    // FC05 Write Single Coil. La respuesta correcta es el eco de la petición.
    string WriteCoil(ushort address, bool value)
    {
        byte[] pdu = { 0x05, (byte)(address >> 8), (byte)address, (byte)(value ? 0xFF : 0x00), 0x00 };
        byte[] resp;
        string err = Transact(pdu, out resp);
        if (err != null) return err;
        if (resp.Length < 5 || resp[1] != pdu[1] || resp[2] != pdu[2] || resp[3] != pdu[3])
            return "respuesta inesperada";
        return null;
    }

    // FC01 Read Coils (1 coil).
    string ReadCoil(ushort address, out bool value)
    {
        value = false;
        byte[] pdu = { 0x01, (byte)(address >> 8), (byte)address, 0x00, 0x01 };
        byte[] resp;
        string err = Transact(pdu, out resp);
        if (err != null) return err;
        if (resp.Length < 3 || resp[1] < 1) return "respuesta inesperada";
        value = (resp[2] & 0x01) != 0;
        return null;
    }

    // Envía un PDU con cabecera MBAP y devuelve el PDU de respuesta.
    string Transact(byte[] pdu, out byte[] respPdu)
    {
        respPdu = null;
        try
        {
            if (_stream == null) Connect();

            ushort tid = ++_transactionId;
            int len = pdu.Length + 1;
            byte[] frame = new byte[7 + pdu.Length];
            frame[0] = (byte)(tid >> 8); frame[1] = (byte)tid;
            frame[2] = 0; frame[3] = 0;                         // protocolo Modbus
            frame[4] = (byte)(len >> 8); frame[5] = (byte)len;
            frame[6] = unitId;
            Buffer.BlockCopy(pdu, 0, frame, 7, pdu.Length);
            _stream.Write(frame, 0, frame.Length);

            byte[] header = ReadExactly(7);
            int respLen = (header[4] << 8) | header[5];
            if (respLen < 2 || respLen > 260) throw new Exception("longitud MBAP inválida");
            byte[] body = ReadExactly(respLen - 1);
            if ((header[0] << 8 | header[1]) != tid) throw new Exception("transacción desfasada");
            if ((body[0] & 0x80) != 0)
                return "excepción Modbus " + (body.Length > 1 ? body[1].ToString() : "?") +
                       (body.Length > 1 && body[1] == 2 ? " (dirección no válida)" : "");
            respPdu = body;
            return null;
        }
        catch (Exception e)
        {
            CloseSocket();
            return e.Message;
        }
    }

    void Connect()
    {
        var client = new TcpClient { NoDelay = true, ReceiveTimeout = timeoutMs, SendTimeout = timeoutMs };
        var ar = client.BeginConnect(robotIp, modbusPort, null, null);
        if (!ar.AsyncWaitHandle.WaitOne(timeoutMs))
        {
            client.Close();
            throw new TimeoutException("sin respuesta al conectar");
        }
        client.EndConnect(ar);
        _client = client;
        _stream = client.GetStream();
    }

    byte[] ReadExactly(int n)
    {
        byte[] buf = new byte[n];
        int got = 0;
        while (got < n)
        {
            int r = _stream.Read(buf, got, n - got);
            if (r <= 0) throw new Exception("conexión cerrada por el controlador");
            got += r;
        }
        return buf;
    }

    void CloseSocket()
    {
        try { _stream?.Close(); } catch { }
        try { _client?.Close(); } catch { }
        _stream = null;
        _client = null;
    }
}
