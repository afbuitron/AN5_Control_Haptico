/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)
*******************/

using System;
using System.Collections;
using System.Globalization;
using UnityEngine;
using RosSharp.RosBridgeClient;
// Alias para el tipo de mensaje ROS estándar String
using RosString = RosSharp.RosBridgeClient.MessageTypes.Std.String;

public class JointPositionSubscriber : UnitySubscriber<RosString>
{
    // Array de objetos encargados de escribir y actualizar el estado de las articulaciones en la representación visual.
    public JointStateWriter[] jointStateWriters;

    // Flag que determina si se deben procesar y actualizar las posiciones recibidas.
    private bool isUpdating = true;

    /// When false, joint angles are computed and the event fires but fr5v6 is not driven.
    public bool driveRobotModel = true;

    // Evento que notifica a otros componentes cuando se actualizan las posiciones de las articulaciones.
    public event Action<float[]> OnJointPositionsUpdated;

    // Almacena la última posición conocida de cada articulación.
    private float[] lastPositions;

    // Indica si ya se aplicó la pose inicial del robot al modelo (una sola vez al arrancar).
    private bool hasAppliedInitialPose = false;

    // Detección propia de reconexión: cada reconexión de RosConnector crea un RosSocket
    // nuevo, y la suscripción original (en UnitySubscriber<T>) queda apuntando al socket
    // viejo. Esto NO toca RosConnector ni el envío de comandos: solo vuelve a suscribir
    // la lectura de current_joint_position cuando detecta que el socket cambió.
    private RosConnector rosConnectorRef;
    private RosSocket lastSeenSocket;
    private bool hasSeenFirstSocket = false;

    // RosSharp invoca ReceiveMessage() desde el hilo de red de WebSocketSharp, no desde
    // el hilo principal de Unity. Escribir Transform/UI (jointStateWriters, sliders vía
    // OnJointPositionsUpdated) desde ese hilo es inseguro y provocaba que el modelo se
    // quedara congelado en la primera posición: el evento de Unity UI queda diferido al
    // siguiente frame de EventSystem.Update(), momento en el cual guardas como
    // _programmaticSliderUpdate (en ControlArticular) ya se revirtieron, dejando pasar
    // el callback como si fuera una edición manual del usuario. Por eso el mensaje crudo
    // solo se encola aquí, y el procesamiento real ocurre en Update() (hilo principal).
    private readonly object _pendingLock = new object();
    private string _pendingData;
    private bool _hasPendingData;

    // Configuración para el modo "freeze" que ignora cambios pequeños.
    [Header("Modo Freeze (para ignorar pequeños cambios)")]
    [Tooltip("Si está activo, solo actualiza el URDF cuando la diferencia > freezeThresholdDeg en alguna articulación.")]
    public bool freezeMode = false;

    [Tooltip("Umbral de diferencia en grados para salir del freeze en una articulación (ej. 0.5)")]
    public float freezeThresholdDeg = 0.5f;

    // Lo que el modelo 3D MUESTRA ahora (grados). El freeze se decide contra esto,
    // no contra la lectura anterior: antes, con el robot moviéndose despacio
    // (modo Espejo, <=5 deg/s a ~40 Hz = ~0.12 deg por mensaje) ninguna lectura
    // superaba el umbral respecto a la anterior y el modelo quedaba CONGELADO
    // mientras el robot real se movía. Eso además dejaba la caja de seguridad
    // (ToolWorkspaceSafety, anclada a la posición visual de tool_Link) calculando
    // desde una punta vieja.
    private float[] _modelShownDeg;

    // Error visual máximo tolerado con freezeMode, aunque el Inspector tenga un
    // umbral mayor: 0.2 deg a 5 deg/s = ~25 redibujos por segundo.
    private const float MaxFreezeDeg = 0.2f;

    // Método de inicialización del componente.
    protected override void Start()
    {
        // Se invoca el método Start de la clase base para inicializar la suscripción.
        base.Start();

        // Se inicializa el arreglo lastPositions según la cantidad de jointStateWriters asignados.
        if (jointStateWriters != null && jointStateWriters.Length > 0)
            lastPositions = new float[jointStateWriters.Length];
        else
            // Si no se han asignado escritores, se asume un arreglo de 6 articulaciones por defecto.
            lastPositions = new float[6];

        // Se define el tópico de ROS al que se suscribirá este componente.
        Topic = "current_joint_position";

        rosConnectorRef = GetComponent<RosConnector>();
        StartCoroutine(WatchForReconnect());

        RobotMode.Changed += OnRobotModeChanged;
    }

    private void OnDestroy()
    {
        RobotMode.Changed -= OnRobotModeChanged;
    }

    // ------------------------------------------------------------------
    // Frescura de la realimentacion (usada por la seguridad del jog en vivo).
    // ------------------------------------------------------------------

    /// true si alguna vez se recibio una posicion articular valida (de ROS o del
    /// simulador local). Antes de eso GetLastKnownPositions() devuelve ceros.
    public bool HasReceivedPositions { get; private set; }
    private float _nextZeroWarnTime;

    /// Time.time de la ultima posicion valida procesada; -1 si no hay ninguna
    /// valida para el modo actual.
    public float LastMessageTime { get; private set; } = -1f;

    /// true si la ultima posicion recibida tiene como mucho maxAgeSeconds y
    /// pertenece al modo actual (Ejec. Real o Simulacion).
    public bool HasFreshData(float maxAgeSeconds)
    {
        return LastMessageTime >= 0f && Time.time - LastMessageTime <= maxAgeSeconds;
    }

    // Al cambiar de modo, la ultima posicion conocida pertenece al otro robot
    // (real vs simulado): se marca como no fresca y se descarta lo que hubiera en
    // cola, para que nada se mueva hasta recibir datos del robot del modo nuevo.
    private void OnRobotModeChanged(bool simulation)
    {
        LastMessageTime = -1f;
        lock (_pendingLock)
        {
            _hasPendingData = false;
            _pendingData = null;
        }
    }

    // Vigila el RosSocket vigente; si cambia (reconexión), vuelve a suscribirse a
    // current_joint_position sobre el socket nuevo. La primera conexión la maneja
    // la suscripción original de UnitySubscriber<T>, así que aquí solo se actúa
    // ante cambios posteriores.
    private IEnumerator WatchForReconnect()
    {
        var wait = new WaitForSeconds(0.5f);
        while (true)
        {
            yield return wait;

            if (rosConnectorRef == null) continue;
            RosSocket currentSocket = rosConnectorRef.RosSocket;
            if (currentSocket == null) continue;

            if (!hasSeenFirstSocket)
            {
                hasSeenFirstSocket = true;
                lastSeenSocket = currentSocket;
                continue;
            }

            if (currentSocket != lastSeenSocket)
            {
                lastSeenSocket = currentSocket;
                currentSocket.Subscribe<RosString>(Topic, ReceiveMessage, (int)(TimeStep * 1000));
                Debug.Log("[JointPositionSubscriber] RosSocket reconectado, re-suscrito a " + Topic);
            }
        }
    }

    // Método invocado por RosSharp desde el hilo de red. Solo guarda el payload crudo;
    // el procesamiento real (que toca jointStateWriters/UI) se hace en Update().
    protected override void ReceiveMessage(RosString message)
    {
        // Escena de prueba háptica: ROS está conectado solo para el Falcon; la posición
        // del robot real no debe tocar el modelo simulado.
        if (RobotMode.IgnoreRealFeedback) return;
        StorePending(message.data);
    }

    private void StorePending(string data)
    {
        lock (_pendingLock)
        {
            _pendingData = data;
            _hasPendingData = true;
        }
    }

    /// Modo Simulacion (LocalRobotSimulator): entrega el mismo CSV que publicaria
    /// current_joint_position, por el mismo camino que un mensaje de ROS.
    public void InjectLocal(string data)
    {
        try
        {
            StorePending(data);
        }
        catch
        {
            // Fallback directo
            ProcessMessage(data);
        }
    }

    private void Update()
    {
        string data;
        lock (_pendingLock)
        {
            if (!_hasPendingData)
                return;
            data = _pendingData;
            _hasPendingData = false;
        }
        ProcessMessage(data);
    }

    // Procesa el mensaje en el hilo principal de Unity.
    private void ProcessMessage(string data)
    {
        // La realimentacion se procesa SIEMPRE (isUpdating ya no la corta): la
        // posicion conocida debe seguir al robot en tiempo real para la seguridad
        // del jog en vivo y para el modelo 3D. Que los mensajes no pisen el slider
        // mientras el usuario lo mueve lo decide ControlArticular
        // (ShouldHoldSliders), no este componente.

        // Se separa el mensaje recibido utilizando la coma como delimitador.
        string[] parts = data.Split(',');
        // Se verifica que la cantidad de valores coincida con el número de articulaciones a actualizar.
        if (parts.Length != jointStateWriters.Length)
            return;

        // Se parsean y almacenan las nuevas posiciones de las articulaciones.
        float[] newPositions = new float[jointStateWriters.Length];
        for (int i = 0; i < jointStateWriters.Length; i++)
        {
            // Si no se puede convertir el valor, se abandona la actualización.
            if (!float.TryParse(parts[i], NumberStyles.Float, CultureInfo.InvariantCulture, out float degValue))
                return;
            // Se redondea el valor a dos decimales para evitar actualizaciones con fluctuaciones insignificantes.
            newPositions[i] = Mathf.Round(degValue * 100f) / 100f;
        }

        // Seis ceros exactos no son una postura real del AN5: es una respuesta
        // vacía del controlador (incidente 2026-11-05: modelo "plano" y sliders
        // en [0,-45,0,0,0,0]). Se descarta para que no llegue a sliders, modelo,
        // seguridad del jog ni al punto de partida del modo espejo.
        bool allZero = true;
        for (int i = 0; i < newPositions.Length; i++)
            if (Mathf.Abs(newPositions[i]) > 1e-4f) { allZero = false; break; }
        if (allZero && !RobotMode.IsSimulation)
        {
            if (Time.unscaledTime >= _nextZeroWarnTime)
            {
                _nextZeroWarnTime = Time.unscaledTime + 2f;
                Debug.LogWarning("[JointPositionSubscriber] Posición real descartada: seis ceros exactos (respuesta inválida del controlador).");
            }
            return;
        }

        if (lastPositions == null || lastPositions.Length != jointStateWriters.Length)
            lastPositions = new float[jointStateWriters.Length];

        HasReceivedPositions = true;
        LastMessageTime = Time.time;

        // Al recibir el primer mensaje tras arrancar, se sincroniza el modelo fr5 con la pose real
        // del robot inmediatamente, sin importar el estado de driveRobotModel (que depende de qué
        // panel esté activo). Así el modelo siempre arranca mostrando la pose actual del robot.
        if (!hasAppliedInitialPose)
        {
            hasAppliedInitialPose = true;
            foreach (var writer in jointStateWriters)
            {
                writer.InterpolationEnabled = false;
                writer.UnlockWriting();
            }
            for (int i = 0; i < jointStateWriters.Length; i++)
            {
                jointStateWriters[i].Write(newPositions[i] * Mathf.Deg2Rad);
            }
            lastPositions = newPositions;
            _modelShownDeg = (float[])newPositions.Clone();
            OnJointPositionsUpdated?.Invoke(newPositions);
            return;
        }

        // While a trajectory is executing, StartLiveTracking() polls ApplyToModel()
        // on its own timer (every ~0.1s, always InterpolationEnabled=false) regardless
        // of tab/driveRobotModel -- that's what keeps fr5 in sync on the main panel,
        // where driveRobotModel is false and nothing else writes to jointStateWriters.
        // On the monitoring tab driveRobotModel is true, so the block below ALSO ran
        // on every incoming message: for small (<0.5deg) diffs it started a smooth
        // 1s lerp (InterpolationEnabled=true), but the next ApplyToModel() tick (up to
        // ~0.1s later) forced InterpolationEnabled=false again, aborting that lerp
        // mid-flight and snapping to whatever lastPositions was at that instant --
        // the two writers fighting over the same joints is what looked like jitter.
        // Skip this method's own write while live-tracking owns the model; just keep
        // lastPositions in sync so GetLastKnownPositions()/ApplyToModel() stay correct.
        if (driveRobotModel && _liveTrackCoroutine == null)
        {
            float shownDiff = float.MaxValue;
            if (_modelShownDeg != null && _modelShownDeg.Length == newPositions.Length)
            {
                shownDiff = 0f;
                for (int i = 0; i < newPositions.Length; i++)
                    shownDiff = Mathf.Max(shownDiff, Mathf.Abs(newPositions[i] - _modelShownDeg[i]));
            }

            float threshold = freezeMode ? Mathf.Min(freezeThresholdDeg, MaxFreezeDeg) : 0f;
            if (shownDiff >= threshold)
            {
                // Escritura directa (sin la interpolación de 1 s de los writers, que
                // hacía que el modelo fuera ~1 s detrás del robot): la realimentación
                // ya llega a 40-50 Hz.
                foreach (var writer in jointStateWriters)
                {
                    writer.InterpolationEnabled = false;
                    writer.UnlockWriting();
                }
                for (int i = 0; i < jointStateWriters.Length; i++)
                    jointStateWriters[i].Write(newPositions[i] * Mathf.Deg2Rad);
                _modelShownDeg = (float[])newPositions.Clone();
            }
            // La posición conocida es SIEMPRE la última medida, se dibuje o no.
            lastPositions = newPositions;
        }
        else
        {
            lastPositions = newPositions;
            // Otro componente dibuja el modelo: al volver, redibujar sin esperar.
            _modelShownDeg = null;
        }
        // Se invoca el evento para notificar a los suscriptores de la actualización de posiciones.
        OnJointPositionsUpdated?.Invoke(newPositions);
    }

    /// <summary>
    /// Actualiza el estado local después de aceptar una postura manual.
    /// No reactiva el procesamiento de mensajes ni modifica los sliders.
    /// </summary>
    public bool SynchronizeLocalPose(float[] jointsDeg)
    {
        if (jointsDeg == null || jointsDeg.Length != 6 ||
            jointStateWriters == null || jointStateWriters.Length != 6)
            return false;

        for (int i = 0; i < jointsDeg.Length; i++)
        {
            if (float.IsNaN(jointsDeg[i]) || float.IsInfinity(jointsDeg[i]))
                return false;

            if (jointStateWriters[i] == null)
                return false;
        }

        lastPositions = (float[])jointsDeg.Clone();
        hasAppliedInitialPose = true;
        HasReceivedPositions = true;

        for (int i = 0; i < jointStateWriters.Length; i++)
        {
            jointStateWriters[i].InterpolationEnabled = false;
            jointStateWriters[i].UnlockWriting();
            jointStateWriters[i].Write(jointsDeg[i] * Mathf.Deg2Rad);
        }

        return true;
    }

    // Retorna una copia de las últimas posiciones conocidas de las articulaciones.
    public float[] GetLastKnownPositions()
    {
        return (float[])lastPositions.Clone();
    }

    /// Force-writes lastPositions to all JointStateWriters immediately, ignoring the diff threshold.
    public void ApplyToModel()
    {
        if (jointStateWriters == null) return;
        if (lastPositions == null || lastPositions.Length != jointStateWriters.Length)
            lastPositions = new float[jointStateWriters.Length];
        foreach (var writer in jointStateWriters)
        {
            writer.InterpolationEnabled = false;
            writer.UnlockWriting();
        }
        for (int i = 0; i < jointStateWriters.Length; i++)
            jointStateWriters[i].Write(lastPositions[i] * Mathf.Deg2Rad);
        _modelShownDeg = (float[])lastPositions.Clone();
    }

    private Coroutine _liveTrackCoroutine;

    /// true mientras StartLiveTracking() mueve el modelo (ejecucion de trayectorias).
    public bool IsLiveTracking => _liveTrackCoroutine != null;

    /// Starts polling ApplyToModel() at a fixed interval, so fr5 tracks the robot
    /// while a queued trajectory is executing. Independent of driveRobotModel/tab state.
    public void StartLiveTracking(float intervalSeconds = 0.1f)
    {
        StopLiveTracking();
        _liveTrackCoroutine = StartCoroutine(LiveTrackLoop(intervalSeconds));
    }

    public void StopLiveTracking()
    {
        if (_liveTrackCoroutine != null)
        {
            StopCoroutine(_liveTrackCoroutine);
            _liveTrackCoroutine = null;
        }
    }

    private IEnumerator LiveTrackLoop(float intervalSeconds)
    {
        var wait = new WaitForSeconds(intervalSeconds);
        while (true)
        {
            ApplyToModel();
            yield return wait;
        }
    }

    // Desactiva la actualización de posiciones, ignorando futuros mensajes.
    public void StopUpdating()
    {
        isUpdating = false;
    }

    // Activa la actualización de posiciones para procesar nuevos mensajes.
    public void StartUpdating()
    {
        isUpdating = true;
    }
}
