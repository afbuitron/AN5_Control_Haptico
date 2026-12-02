/*******************
Autores:    Angel Garzon Sarzosa (ahgarzon@unicauca.edu.co)
            Jhoan Simei Sarria (simei@unicauca.edu.co)                   
*******************/

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UnityEngine;
using UnityEngine.UI;
using RosSharp.RosBridgeClient;
using System.Collections;

public class ControlArticular : MonoBehaviour
{
    // Referencias a los sliders de las articulaciones
    public Slider[] jointSliders;
    
    // Campos de entrada para mostrar e ingresar valores de los sliders
    public InputField[] jointValueInputs;
    
    // Botones para aumentar y disminuir el valor de cada articulación
    public Button[] increaseButtons;
    public Button[] decreaseButtons;

    // Slider y campo de entrada para controlar la velocidad
    public Slider speedSlider;
    public InputField speedValueInput;
    
    // Botones para ajustar la velocidad
    public Button increaseSpeedButton;
    public Button decreaseSpeedButton;

    // Campo de entrada para el tiempo de espera en segundos
    public InputField delayInputField;
    
    // Botones para enviar, añadir, eliminar y guardar puntos
    public Button sendButton;
    public Button addButton;
    public Button removeButton;
    public Button saveTxtButton;
    
    // Texto para mostrar los puntos añadidos
    public Text coordinatesDisplay;
    
    // Referencias a componentes de ROS2 y suscriptores
    public Ros2CommandSender ros2CommandSender;
    public JointPositionSubscriber jointPositionSubscriber;
    public JointStateWriter[] jointStateWriters;
    public MGD_Subscriber MGD_Subscriber; // Suscriptor para resultados de cinemática directa

    // Variables para almacenar estados y configuraciones
    private float[] jointPositions = new float[6];
    private float speed = 10f; // Velocidad por defecto
    private float delay = 0f; // Tiempo de espera por defecto
    private bool isArticularModeActive = false;
    // Guard against slider callbacks triggered by programmatic updates (e.g. from ROS2 subscriber)
    private bool _programmaticSliderUpdate = false;

    // ------------------------------------------------------------------
    // Jog en vivo: los sliders mueven el robot (real o simulado) al momento.
    // ------------------------------------------------------------------
    [Header("Jog en vivo desde los sliders")]
    [Tooltip("Si está activo, mover un slider envía el robot (real o simulado) a esa postura " +
             "con JNTPoint(1,...) + MoveJ(JNT1,vel). Si no, el slider solo mueve el modelo 3D " +
             "(vista previa) y el robot se mueve con el botón Enviar, como antes.")]
    public bool liveJogEnabled = true;

    [Tooltip("SEGURIDAD: máxima diferencia (grados) permitida en CUALQUIER articulación entre " +
             "la posición medida del robot y la postura pedida. Si se supera, el movimiento " +
             "no se realiza.")]
    public float maxJogStepDeg = 10f;

    [Tooltip("Intervalo mínimo entre comandos de jog enviados (s). 0.1 = 10 Hz.")]
    public float jogSendIntervalSeconds = 0.1f;

    [Tooltip("Antigüedad máxima (s) de la última posición recibida del robot para permitir " +
             "mover. Sin realimentación reciente no se envía nada.")]
    public float feedbackMaxAgeSeconds = 1f;

    [Tooltip("Tiempo (s) tras la última edición del usuario durante el cual la realimentación " +
             "no sobrescribe los sliders.")]
    public float sliderHoldSeconds = 0.4f;

    [Tooltip("Tolerancia (grados) para considerar que el robot llegó al último objetivo de jog.")]
    public float jogArrivalToleranceDeg = 0.5f;

    [Tooltip("Tiempo máximo (s) que los sliders esperan a que el robot llegue al objetivo antes " +
             "de volver a mostrar la posición medida.")]
    public float jogSettleTimeoutSeconds = 3f;

    [Tooltip("Ejec. Real: si no hay pasos nuevos durante este tiempo (s), se reenvía una vez " +
             "MoveJ(JNT1) al último objetivo. Con MoveJ_blendT > 0 el controlador retiene el " +
             "último MoveJ hasta recibir otro; este reenvío lo libera. 0 = desactivado.")]
    // 0 por defecto: con MoveJ_blendT = -1 (default de real.launch.py) el
    // controlador no retiene ningún MoveJ y el reenvío solo duplicaba comandos.
    public float flushAfterSeconds = 0f;

    [Tooltip("Suavizado del modelo 3D entre lecturas de posición (constante de tiempo, s). " +
             "0 = el modelo salta a cada lectura.")]
    public float modelSmoothingSeconds = 0.08f;

    private bool _flushPending;
    private float[] _modelTarget;   // última posición medida (grados)
    private float[] _modelShown;    // lo que muestra el modelo ahora (grados)

    private float[] _pendingJogTarget;      // aceptado, pendiente de enviar
    private float[] _lastSentJogTarget;     // último objetivo enviado al robot
    private float _nextJogSendTime;
    private float _lastJogCommandTime = -100f;
    private float _lastUserEditTime = -100f;
    private float _nextRejectLogTime;
    private bool _trajectoryRunning;
    private SecTrajController _secTraj;
    
    // Listas para almacenar posiciones articulares, velocidades y delays
    private List<float[]> jointPositionsList = new List<float[]>();
    private List<float> speedList = new List<float>();
    private List<float> delayList = new List<float>();
    
    // Diccionario para almacenar resultados de cinemática directa asociados a puntos
    private Dictionary<int, string> pointToDirectaResult = new Dictionary<int, string>();
    
    // Cola para índices pendientes de recibir resultados de MGD
    private Queue<int> pendingMGDIndices = new Queue<int>();

    // Ruta donde se guardará el archivo de posiciones
    private string savePath => Application.persistentDataPath;

    void Start()
    {
        // Asignar listeners a los botones principales
        if (sendButton != null)
        {
            sendButton.onClick.AddListener(() =>
            {
                StartCoroutine(SendSplineCommandsWithDelay());
            });
        }

        if (addButton != null)
        {
            addButton.onClick.AddListener(AddJointPosition);
        }

        if (removeButton != null)
        {
            removeButton.onClick.AddListener(RemoveLastJointPosition);
        }

        if (saveTxtButton != null)
        {
            saveTxtButton.onClick.AddListener(GuardarEnTxt);
        }

        SetSliderLimits(); // Establecer límites para los sliders de articulaciones

        // Configurar eventos para sliders y campos de entrada de articulaciones
        for (int i = 0; i < jointSliders.Length; i++)
        {
            int index = i;
            jointSliders[i].onValueChanged.AddListener(value => OnSliderValueChanged(index, value));
            jointValueInputs[i].onEndEdit.AddListener(value => OnInputFieldValueChanged(index, value));
        }

        // Configurar eventos para botones de aumentar y disminuir articulaciones
        for (int i = 0; i < increaseButtons.Length; i++)
        {
            int index = i;
            if (increaseButtons[i] != null)
                increaseButtons[i].onClick.AddListener(() => IncreaseJointValue(index));
            if (decreaseButtons[i] != null)
                decreaseButtons[i].onClick.AddListener(() => DecreaseJointValue(index));
        }

        // Configurar eventos para botones de velocidad
        if (increaseSpeedButton != null)
        {
            increaseSpeedButton.onClick.AddListener(IncreaseSpeedValue);
        }

        if (decreaseSpeedButton != null)
        {
            decreaseSpeedButton.onClick.AddListener(DecreaseSpeedValue);
        }

        // Configurar slider y campo de entrada de velocidad
        if (speedSlider != null)
        {
            speedSlider.minValue = 1f;
            speedSlider.maxValue = 100f;
            speedSlider.wholeNumbers = true;
            speedSlider.value = speed;
            speedSlider.onValueChanged.AddListener(OnSpeedSliderValueChanged);
        }

        if (speedValueInput != null)
        {
            speedValueInput.text = speed.ToString();
            speedValueInput.onEndEdit.AddListener(OnSpeedInputFieldValueChanged);
        }

        // Configurar campo de entrada de delay
        if (delayInputField != null)
        {
            delayInputField.text = delay.ToString();
            delayInputField.onEndEdit.AddListener(OnDelayInputFieldValueChanged);
            delayInputField.interactable = false; // Deshabilitar por defecto
        }

        // Suscribirse a eventos de actualización de posiciones articulares
        jointPositionSubscriber.OnJointPositionsUpdated += UpdateInitialJointPositions;

        // Suscribirse a eventos de resultados de cinemática directa
        if (MGD_Subscriber != null)
        {
            MGD_Subscriber.OnInverseKinematicsResultReceived += ReceiveDirectaKinematicsResult;
            Debug.Log("ControlArticular suscrito a OnInverseKinematicsResultReceived.");
        }
        else
        {
            Debug.LogError("MGD_Subscriber no está asignado en el inspector.");
        }

        // Iniciar actualizaciones de posiciones articulares
        jointPositionSubscriber.StartUpdating();

        // FORZAR actualización inicial de los inputs (sliders y campos)
        UpdateInitialJointPositions(jointPositionSubscriber.GetLastKnownPositions());
    }

    // Establecer límites para los sliders de articulaciones
    private void SetSliderLimits()
    {
        jointSliders[0].minValue = -174f;
        jointSliders[0].maxValue = 174f;
        jointSliders[1].minValue = -145f;
        jointSliders[1].maxValue = -45f;
        jointSliders[2].minValue = -152f;
        jointSliders[2].maxValue = 152f;
        jointSliders[3].minValue = -233f;
        // J4 mechanical limit is +85 deg (URDF / mock_cmd_server.py JOINT_LIMITS);
        // 89 exceeded it, so commands near the top of that range could be rejected
        // downstream. Capped 2 deg below the real limit as a safety margin.
        jointSliders[3].maxValue = 83f;
        jointSliders[4].minValue = -160f;
        jointSliders[4].maxValue = 160f;
        // J6 mechanical limit is -175 deg; -179 exceeded it. Same 2 deg margin.
        jointSliders[5].minValue = -173f;
        // El tope era 90: la pose central del robot tiene J6 = 90.0 y cualquier lectura
        // > 90.01 se rechazaba como "fuera de limites". Limite real +175; margen de 2 deg.
        jointSliders[5].maxValue = 173f;
    }

    /// <summary>
    /// En simulación, mantiene sincronizados el simulador, el suscriptor
    /// y el modelo visual. En modo real no altera el flujo existente.
    /// </summary>
    private bool SynchronizeSimulationPose(float[] pose, out string reason)
    {
        reason = null;

        if (!RobotMode.IsSimulation)
            return true;

        LocalRobotSimulator simulator = LocalRobotSimulator.Instance;

        if (simulator == null)
        {
            reason = "No se encontró LocalRobotSimulator en modo Simulación.";
            return false;
        }

        if (jointPositionSubscriber != null)
            jointPositionSubscriber.StopUpdating();

        if (!simulator.TrySynchronizeManualPose(pose))
        {
            reason = "El simulador rechazó la postura articular.";
            return false;
        }

        if (jointPositionSubscriber != null &&
            !jointPositionSubscriber.SynchronizeLocalPose(pose))
        {
            reason = "No se pudo sincronizar el modelo visual del robot.";
            return false;
        }

        return true;
    }

    /// <summary>
    /// Sincroniza la postura que Trayectorias muestra como última postura
    /// conocida con el estado interno, los sliders y el modelo visual.
    /// En simulación, sincroniza también LocalRobotSimulator.
    /// Esta operación sincroniza una postura existente; no inicia un movimiento.
    /// </summary>
    public bool SynchronizePoseFromTrayectorias(
        float[] pose,
        out string reason)
    {
        reason = null;

        if (pose == null || pose.Length != 6 ||
            jointSliders == null || jointSliders.Length != 6 ||
            jointStateWriters == null || jointStateWriters.Length < 6)
        {
            reason = "Faltan referencias o la postura no contiene seis articulaciones.";
            return false;
        }

        for (int i = 0; i < 6; i++)
        {
            if (jointSliders[i] == null || jointStateWriters[i] == null ||
                float.IsNaN(pose[i]) || float.IsInfinity(pose[i]))
            {
                reason = "Hay una referencia nula o un ángulo inválido.";
                return false;
            }

            if (pose[i] < jointSliders[i].minValue - 0.01f ||
                pose[i] > jointSliders[i].maxValue + 0.01f)
            {
                reason = "J" + (i + 1) +
                    " está fuera de los límites de su deslizador: " +
                    pose[i].ToString("F2") + "°.";
                return false;
            }
        }

        float[] acceptedPose = (float[])pose.Clone();

        for (int i = 0; i < 6; i++)
        {
            acceptedPose[i] = Mathf.Clamp(
                acceptedPose[i],
                jointSliders[i].minValue,
                jointSliders[i].maxValue
            );
        }

        if (!SynchronizeSimulationPose(acceptedPose, out reason))
            return false;

        _programmaticSliderUpdate = true;

        try
        {
            for (int i = 0; i < 6; i++)
            {
                jointPositions[i] = acceptedPose[i];

                jointSliders[i].SetValueWithoutNotify(acceptedPose[i]);

                jointStateWriters[i].Write(
                    acceptedPose[i] * Mathf.Deg2Rad
                );

                if (jointValueInputs != null &&
                    jointValueInputs.Length > i &&
                    jointValueInputs[i] != null)
                {
                    jointValueInputs[i].text =
                        acceptedPose[i].ToString("F2");
                }
            }

            isArticularModeActive = true;
        }
        finally
        {
            _programmaticSliderUpdate = false;
        }

        // Mantener actualización en tiempo real
        // if (jointPositionSubscriber != null)
        //     jointPositionSubscriber.StopUpdating();

        Debug.Log(
            "[AN5 SYNC] Postura de Trayectorias sincronizada: [" +
            string.Join(", ", acceptedPose) + "]"
        );

        return true;
    }

    // Manejar el cambio de valor en los sliders de articulaciones
    private void OnSliderValueChanged(int index, float value)
    {
        // Ignore callbacks triggered by UpdateInitialJointPositions or any programmatic update
        if (_programmaticSliderUpdate) return;

        float[] candidate = (float[])jointPositions.Clone();
        candidate[index] = Mathf.Round(value * 100f) / 100f;

        if (!TryAcceptJointTarget(candidate, out string reason))
        {
            // Rechazado: el slider vuelve a la última postura aceptada. Con
            // "value =" (y el guard) para que los demás oyentes del slider, p.ej.
            // el texto de SecJointsSliderSync, también vuelvan al valor real; con
            // SetValueWithoutNotify ese texto quedaba mostrando el valor rechazado.
            _programmaticSliderUpdate = true;
            try { jointSliders[index].value = jointPositions[index]; }
            finally { _programmaticSliderUpdate = false; }
            if (jointValueInputs != null && jointValueInputs.Length > index && jointValueInputs[index] != null)
                jointValueInputs[index].text = jointPositions[index].ToString("F2");
            LogRejected(reason);
        }
    }

    // Valida y aplica una postura completa, por ejemplo, una solución de IK del
    // Xbox/Falcon o un slider del panel Trayectorias. Misma validación que los
    // sliders (incluido el límite de maxJogStepDeg).
    public bool TryApplyJointAngles(float[] targetAngles, out string reason)
    {
        if (targetAngles == null || targetAngles.Length != 6)
        {
            reason = "Faltan referencias para aplicar la postura.";
            return false;
        }
        float[] candidate = new float[6];
        for (int i = 0; i < 6; i++)
            candidate[i] = Mathf.Round(targetAngles[i] * 100f) / 100f;
        return TryAcceptJointTarget(candidate, out reason);
    }

    /// Canalización común de todo movimiento manual (sliders, +/-, campo de texto,
    /// Xbox, Falcon, sliders de Trayectorias). Valida y, si se acepta, actualiza
    /// sliders/estado y deja el objetivo pendiente; Update() lo envía al robot
    /// (real o simulado) como mucho cada jogSendIntervalSeconds.
    ///
    /// Reglas de seguridad (en este orden):
    ///  1. Ángulos válidos y dentro de los límites de los sliders.
    ///  2. No hay una trayectoria enviándose (comparten el slot JNTPoint 1).
    ///  3. Hay realimentación reciente del robot del modo actual.
    ///  4. Ninguna articulación difiere más de maxJogStepDeg de la posición MEDIDA
    ///     del robot (no de la del slider): el objetivo nunca se adelanta más de
    ///     maxJogStepDeg (10°) al robot, así que los movimientos son forzosamente pequeños y
    ///     frecuentes, y si el robot se queda atrás no se le acumulan comandos.
    ///  5. La punta no sale de la caja de ToolWorkspaceSafety durante la transición.
    private bool TryAcceptJointTarget(float[] candidate, out string reason)
    {
        reason = null;

        if (jointSliders == null || jointSliders.Length != 6 ||
            jointStateWriters == null || jointStateWriters.Length < 6 ||
            jointPositionSubscriber == null)
        {
            reason = "Faltan referencias (sliders, writers o JointPositionSubscriber).";
            return false;
        }

        float[] target = new float[6];
        for (int i = 0; i < 6; i++)
        {
            if (jointSliders[i] == null || float.IsNaN(candidate[i]) || float.IsInfinity(candidate[i]))
            {
                reason = "Hay una referencia nula o un ángulo inválido.";
                return false;
            }
            target[i] = Mathf.Clamp(candidate[i], jointSliders[i].minValue, jointSliders[i].maxValue);
        }

        if (!liveJogEnabled)
        {
            // Modo vista previa (comportamiento original): solo modelo y sliders.
            if (!ToolWorkspaceSafety.IsSafeTransition(jointPositions, target, out reason))
                return false;
            isArticularModeActive = true;
            ApplyAcceptedPose(target, writeModel: true);
            return true;
        }

        if (IsTrajectoryRunning())
        {
            reason = "Hay una trayectoria en ejecución; espera a que termine o pulsa Stop.";
            return false;
        }

        if (!jointPositionSubscriber.HasFreshData(feedbackMaxAgeSeconds))
        {
            float last = jointPositionSubscriber.LastMessageTime;
            string age = last < 0f
                ? "aún no llegó ninguna posición en este modo (¿recién cambiado a Ejec. Real?)"
                : $"la última llegó hace {Time.time - last:F2} s (máx. {feedbackMaxAgeSeconds:F1} s)";
            reason = (RobotMode.IsSimulation
                ? "Sin posición reciente del robot simulado: "
                : "Sin posición reciente del robot real: ") + age + "; movimiento no enviado.";
            return false;
        }

        float[] measured = jointPositionSubscriber.GetLastKnownPositions();
        for (int i = 0; i < 6; i++)
        {
            float diff = Mathf.Abs(target[i] - measured[i]);
            if (diff > maxJogStepDeg + 0.01f)
            {
                reason = $"J{i + 1}: la postura pedida ({target[i]:F2}°) difiere {diff:F2}° de la " +
                         $"posición actual del robot ({measured[i]:F2}°); el máximo permitido es " +
                         $"{maxJogStepDeg:F1}°. Movimiento no realizado: haz pasos más pequeños.";
                return false;
            }
        }

        if (!ToolWorkspaceSafety.IsSafeTransition(measured, target, out reason))
            return false;

        ApplyAcceptedPose(target, writeModel: false);
        _pendingJogTarget = target;
        _lastUserEditTime = Time.time;
        return true;
    }

    // Escribe la postura aceptada en el estado, los sliders y los campos. En jog en
    // vivo el modelo 3D NO se mueve aquí: lo mueve la realimentación del robot
    // (UpdateInitialJointPositions), para que muestre dónde está de verdad.
    private void ApplyAcceptedPose(float[] target, bool writeModel)
    {
        _programmaticSliderUpdate = true;
        try
        {
            for (int i = 0; i < 6; i++)
            {
                jointPositions[i] = target[i];
                // "value =" con el guard activo: refresca los textos de otros
                // oyentes (SecJointsSliderSync) también en movimientos del Xbox/Falcon.
                jointSliders[i].value = target[i];
                if (writeModel && jointStateWriters[i] != null)
                    jointStateWriters[i].Write(target[i] * Mathf.Deg2Rad);
                if (jointValueInputs != null && jointValueInputs.Length > i && jointValueInputs[i] != null)
                    jointValueInputs[i].text = target[i].ToString("F2");
            }
        }
        finally
        {
            _programmaticSliderUpdate = false;
        }
    }

    // Si el objeto se desactiva a mitad de SendSplineCommandsWithDelay la corrutina
    // muere sin llegar a su limpieza: no dejar el jog bloqueado para siempre.
    private void OnDisable()
    {
        _trajectoryRunning = false;
        _pendingJogTarget = null;
    }

    private bool IsTrajectoryRunning()
    {
        if (_trajectoryRunning) return true;
        if (_secTraj == null) _secTraj = FindAnyObjectByType<SecTrajController>(FindObjectsInactive.Include);
        return _secTraj != null && _secTraj.IsSendingCommands;
    }

    // Arrastrando un slider se generan muchos rechazos por segundo: uno cada 0.5 s.
    private void LogRejected(string reason)
    {
        if (Time.unscaledTime < _nextRejectLogTime) return;
        _nextRejectLogTime = Time.unscaledTime + 0.5f;
        Debug.LogWarning("[SEGURIDAD AN5] " + reason, this);
    }

    // Envía el objetivo de jog pendiente, como mucho cada jogSendIntervalSeconds.
    // Mismo protocolo en Ejec. Real (rosbridge -> driver Fairino) y en Simulación
    // (Ros2CommandSender lo entrega a LocalRobotSimulator).
    private void Update()
    {
        UpdateSmoothedModel();
        FlushLastJogIfIdle();
        SendPendingJog();
    }

    // Ejec. Real: tras el último paso, reenvía una vez MoveJ al mismo punto JNT1
    // para que el controlador ejecute el MoveJ que retiene esperando al
    // siguiente (efecto del suavizado MoveJ_blendT). JNTPoint 1 sigue siendo el
    // último objetivo, así que es un movimiento nulo que solo "empuja" la cola.
    private void FlushLastJogIfIdle()
    {
        if (!_flushPending || !liveJogEnabled || flushAfterSeconds <= 0f ||
            _pendingJogTarget != null || ros2CommandSender == null)
            return;
        if (RobotMode.CommandsGoToLocalSim || IsTrajectoryRunning())
        {
            _flushPending = false;
            return;
        }
        if (Time.time - _lastJogCommandTime < flushAfterSeconds) return;

        _flushPending = false;
        string vel = Mathf.Clamp(speed, 1f, 100f).ToString("F0", CultureInfo.InvariantCulture);
        ros2CommandSender.SendCommand($"MoveJ(JNT1,{vel})");
    }

    // Lleva el modelo 3D hacia la última posición medida con un suavizado
    // exponencial, en vez de saltar de lectura en lectura (a 10-50 Hz eso se ve
    // a tirones). No interviene si el modelo lo mueve otro componente
    // (pestaña Monitoreo o una trayectoria en ejecución).
    private void UpdateSmoothedModel()
    {
        if (!liveJogEnabled || _modelTarget == null || jointStateWriters == null ||
            jointPositionSubscriber == null ||
            jointPositionSubscriber.driveRobotModel || jointPositionSubscriber.IsLiveTracking)
        {
            _modelShown = null; // al volver, arrancar desde la medida sin arrastrar
            return;
        }

        if (_modelShown == null || MaxAbsDiff(_modelShown, _modelTarget) > 30f)
            _modelShown = (float[])_modelTarget.Clone();
        else if (modelSmoothingSeconds > 0f)
        {
            float a = 1f - Mathf.Exp(-Time.deltaTime / modelSmoothingSeconds);
            for (int i = 0; i < 6; i++)
                _modelShown[i] += (_modelTarget[i] - _modelShown[i]) * a;
        }
        else
            Array.Copy(_modelTarget, _modelShown, 6);

        for (int i = 0; i < 6 && i < jointStateWriters.Length; i++)
        {
            if (jointStateWriters[i] == null) continue;
            jointStateWriters[i].InterpolationEnabled = false;
            jointStateWriters[i].UnlockWriting();
            jointStateWriters[i].Write(_modelShown[i] * Mathf.Deg2Rad);
        }
    }

    private void SendPendingJog()
    {
        if (!liveJogEnabled || _pendingJogTarget == null || ros2CommandSender == null) return;

        if (IsTrajectoryRunning())
        {
            _pendingJogTarget = null;
            return;
        }

        // Simulación y Espejo: el objetivo va directo al simulado, que lo persigue
        // en continuo (sin MoveJ por paso ni límite de 10 Hz). En Espejo el real
        // sigue al simulado por ServoJ, así que también se mueve sin tirones.
        if (RobotMode.CommandsGoToLocalSim && LocalRobotSimulator.Instance != null)
        {
            float[] streamTarget = _pendingJogTarget;
            _pendingJogTarget = null;
            if (LocalRobotSimulator.Instance.StreamJointTarget(streamTarget, Mathf.Clamp(speed, 1f, 100f)))
            {
                _lastSentJogTarget = streamTarget;
                _lastJogCommandTime = Time.time;
            }
            _flushPending = false;
            return;
        }

        if (Time.time < _nextJogSendTime) return;

        float[] target = _pendingJogTarget;
        _pendingJogTarget = null;

        if (_lastSentJogTarget != null && MaxAbsDiff(target, _lastSentJogTarget) < 0.01f)
            return; // nada nuevo que mandar

        // Al empezar una sesión de jog (o tras un rato sin jog) se sale del modo
        // de arrastre manual (drag teach), igual que antes de enviar una trayectoria.
        if (Time.time - _lastJogCommandTime > 2f)
            ros2CommandSender.SendCommand("DragTeachSwitch(0)");

        string csv = string.Join(",", Array.ConvertAll(target,
            v => v.ToString("F2", CultureInfo.InvariantCulture)));
        string vel = Mathf.Clamp(speed, 1f, 100f).ToString("F0", CultureInfo.InvariantCulture);
        ros2CommandSender.SendCommand($"JNTPoint(1,{csv})");
        ros2CommandSender.SendCommand($"MoveJ(JNT1,{vel})");

        _lastSentJogTarget = target;
        _lastJogCommandTime = Time.time;
        _flushPending = true;
        _nextJogSendTime = Time.time + Mathf.Max(0.02f, jogSendIntervalSeconds);
    }

    // true mientras la realimentación NO debe pisar los sliders: el usuario los
    // acaba de mover, hay un objetivo sin enviar, o el robot aún va camino del
    // último objetivo de jog (hasta jogSettleTimeoutSeconds). Esto es lo que evita
    // que el slider "salte hacia atrás" a mitad de arrastre en modo real.
    private bool ShouldHoldSliders(float[] measured)
    {
        if (!liveJogEnabled) return false;
        if (_pendingJogTarget != null) return true;
        if (Time.time - _lastUserEditTime < sliderHoldSeconds) return true;
        if (_lastSentJogTarget != null &&
            Time.time - _lastJogCommandTime < jogSettleTimeoutSeconds &&
            MaxAbsDiff(measured, _lastSentJogTarget) > jogArrivalToleranceDeg)
            return true;
        return false;
    }

    private static float MaxAbsDiff(float[] a, float[] b)
    {
        float m = 0f;
        int n = Mathf.Min(a.Length, b.Length);
        for (int i = 0; i < n; i++) m = Mathf.Max(m, Mathf.Abs(a[i] - b[i]));
        return m;
    }

    // Manejar el cambio de valor en los campos de entrada de articulaciones
    private void OnInputFieldValueChanged(int index, string value)
    {
        if (float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out float result))
        {
            result = Mathf.Clamp(result, jointSliders[index].minValue, jointSliders[index].maxValue);
            jointSliders[index].value = result; // pasa por OnSliderValueChanged (validación)
        }
        // Mostrar siempre el valor realmente aceptado (si se rechazó, el anterior).
        if (jointValueInputs != null && jointValueInputs.Length > index && jointValueInputs[index] != null)
            jointValueInputs[index].text = jointPositions[index].ToString("F2");
    }

    // Aumentar el valor de una articulación específica
    private void IncreaseJointValue(int index)
    {
        float newValue = jointPositions[index] + 1f;
        newValue = Mathf.Clamp(newValue, jointSliders[index].minValue, jointSliders[index].maxValue);
        jointSliders[index].value = newValue;
    }

    // Disminuir el valor de una articulación específica
    private void DecreaseJointValue(int index)
    {
        float newValue = jointPositions[index] - 1f;
        newValue = Mathf.Clamp(newValue, jointSliders[index].minValue, jointSliders[index].maxValue);
        jointSliders[index].value = newValue;
    }

    // Manejar el cambio de valor en el slider de velocidad
    private void OnSpeedSliderValueChanged(float value)
    {
        speed = Mathf.Round(value); // Redondear al entero más cercano
        speedSlider.SetValueWithoutNotify(speed); // Actualizar slider con valor redondeado, sin re-disparar el evento
        if (speedValueInput != null)
        {
            speedValueInput.text = speed.ToString();
            Debug.Log($"Velocidad ajustada a: {speed}");
        }
    }

    // Manejar el cambio de valor en el campo de entrada de velocidad
    private void OnSpeedInputFieldValueChanged(string value)
    {
        if (float.TryParse(value, out float result))
        {
            result = Mathf.Round(result); // Redondear al entero más cercano
            result = Mathf.Clamp(result, speedSlider.minValue, speedSlider.maxValue);
            speed = result;
            speedSlider.value = result; // Actualizar slider con nuevo valor
            Debug.Log($"Velocidad configurada a {speed}.");
        }
        else
        {
            speedValueInput.text = speed.ToString(); // Revertir a último valor válido
        }
    }

    // Aumentar la velocidad en 1 unidad
    private void IncreaseSpeedValue()
    {
        float newSpeed = speed + 1f;
        newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue);
        speed = newSpeed;
        speedSlider.value = newSpeed;
        speedValueInput.text = newSpeed.ToString();
        Debug.Log($"Velocidad incrementada a {newSpeed}.");
    }

    // Disminuir la velocidad en 1 unidad
    private void DecreaseSpeedValue()
    {
        float newSpeed = speed - 1f;
        newSpeed = Mathf.Clamp(newSpeed, speedSlider.minValue, speedSlider.maxValue);
        speed = newSpeed;
        speedSlider.value = newSpeed;
        speedValueInput.text = newSpeed.ToString();
        Debug.Log($"Velocidad decrementada a {newSpeed}.");
    }

    // Manejar el cambio de valor en el campo de entrada de delay
    private void OnDelayInputFieldValueChanged(string value)
    {
        if (float.TryParse(value, out float result))
        {
            delay = Mathf.Max(0, result); // Asegurar que el delay no sea negativo
            Debug.Log($"Tiempo de espera configurado a {delay} segundos.");
        }
        else
        {
            delayInputField.text = delay.ToString(); // Revertir a último valor válido
        }
    }

    // Actualizar las posiciones iniciales de las articulaciones desde el suscriptor
    private void UpdateInitialJointPositions(float[] initialPositions)
    {
        if (initialPositions == null || initialPositions.Length < 6 ||
            jointSliders == null || jointSliders.Length < 6)
            return;

        // Jog en vivo: el modelo 3D sigue SIEMPRE la posición medida (robot real por
        // ROS o robot simulado), a la frecuencia a la que llega la realimentación.
        // Si driveRobotModel está activo (pestaña Monitoreo) ya lo mueve el propio
        // JointPositionSubscriber y no se escribe dos veces.
        // El modelo se escribe cada frame en UpdateSmoothedModel (suavizado).
        if (liveJogEnabled)
        {
            if (_modelTarget == null) _modelTarget = new float[6];
            Array.Copy(initialPositions, _modelTarget, 6);
        }

        // No pisar los sliders mientras el usuario los mueve:
        //  - jog en vivo: mientras edita o el robot va camino del objetivo
        //    (ShouldHoldSliders); al terminar, los sliders vuelven a mostrar la
        //    posición medida en tiempo real.
        //  - vista previa (liveJogEnabled = false): desde que arrastra hasta pulsar
        //    Enviar, como en el diseño original (el robot aún no se movió).
        if (liveJogEnabled ? ShouldHoldSliders(initialPositions) : isArticularModeActive)
            return;

        _programmaticSliderUpdate = true;
        try
        {
            for (int i = 0; i < 6; i++)
            {
                float roundedValue = Mathf.Round(initialPositions[i] * 100f) / 100f; // Redondear a dos decimales

                // "value =" (no SetValueWithoutNotify) a propósito: otros oyentes
                // del slider (p.ej. SecJointsSliderSync) refrescan sus textos con
                // este evento; OnSliderValueChanged lo ignora por el guard.
                jointPositions[i] = roundedValue;
                jointSliders[i].value = roundedValue;

                if (jointValueInputs != null && jointValueInputs.Length > i && jointValueInputs[i] != null)
                    jointValueInputs[i].text = roundedValue.ToString("F2");
            }
        }
        finally
        {
            _programmaticSliderUpdate = false;
        }
    }

    // Añadir una posición articular a la lista y enviarla a ROS2
    private void AddJointPosition()
    {
        jointPositionsList.Add((float[])jointPositions.Clone());
        speedList.Add(speed);

        // Guardar el delay si está activo, de lo contrario 0
        float pointDelay = (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive()) ? DelayModeController.Instance.GetDelayTime() : 0f;
        delayList.Add(pointDelay);

        // Enviar las posiciones articulares al tópico de cinemática directa
        string jointPositionsString = string.Join(",", jointPositions);
        ros2CommandSender.SendCommandToTopic("/input_joint_position", jointPositionsString);
        Debug.Log($"Enviado al tópico de cinemática directa (/input_joint_position): {jointPositionsString}");

        // Agregar el índice a la cola de pendientes
        pendingMGDIndices.Enqueue(jointPositionsList.Count - 1);

        // Actualizar la visualización de puntos
        UpdateCoordinatesDisplay();
    }

    // Eliminar la última posición articular de la lista
    private void RemoveLastJointPosition()
    {
        if (jointPositionsList.Count > 0)
        {
            jointPositionsList.RemoveAt(jointPositionsList.Count - 1);
            speedList.RemoveAt(speedList.Count - 1);
            delayList.RemoveAt(delayList.Count - 1);

            int removedIndex = jointPositionsList.Count;
            if (pointToDirectaResult.ContainsKey(removedIndex))
            {
                pointToDirectaResult.Remove(removedIndex);
            }

            // Remover el índice de la cola si está pendiente
            if (pendingMGDIndices.Contains(removedIndex))
            {
                Queue<int> tempQueue = new Queue<int>();
                while (pendingMGDIndices.Count > 0)
                {
                    int index = pendingMGDIndices.Dequeue();
                    if (index != removedIndex)
                    {
                        tempQueue.Enqueue(index);
                    }
                }
                pendingMGDIndices = tempQueue;
            }

            // Actualizar la visualización de puntos
            UpdateCoordinatesDisplay();

            Debug.Log($"Se eliminó la última posición guardada (Punto {removedIndex}).");
        }
        else
        {
            Debug.LogWarning("No hay posiciones guardadas para eliminar.");
        }
    }

    // Recibir y almacenar el resultado de cinemática directa
    private void ReceiveDirectaKinematicsResult(string messageData)
    {
        Debug.Log("ControlArticular recibió resultado de MGD: " + messageData);

        if (string.IsNullOrEmpty(messageData))
        {
            Debug.LogWarning("Mensaje de cinemática directa es nulo o vacío.");
            return;
        }

        if (pendingMGDIndices.Count > 0)
        {
            int index = pendingMGDIndices.Dequeue();
            if (!pointToDirectaResult.ContainsKey(index))
            {
                pointToDirectaResult.Add(index, messageData);
                Debug.Log($"Resultado de cinemática directa recibido para punto {index} y almacenado.");
            }
            else
            {
                Debug.LogWarning($"El punto {index} ya tiene un resultado de cinemática directa asociado.");
            }

            // Actualizar la visualización con el resultado de MGD
            UpdateCoordinatesDisplay();
        }
        else
        {
            Debug.LogWarning("No hay índices pendientes para asignar el resultado de MGD.");
        }
    }

    // Actualizar la visualización de las coordenadas en la interfaz
    private void UpdateCoordinatesDisplay()
    {
        coordinatesDisplay.text = ""; // Limpiar texto anterior
        for (int i = 0; i < jointPositionsList.Count; i++)
        {
            float[] positions = jointPositionsList[i];
            string positionsString = string.Join(", ", positions);
            coordinatesDisplay.text += $"P {i + 1}: {positionsString}  Speed: {speedList[i]}";
            
            // Mostrar el delay si está activo
            if (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive())
            {
                coordinatesDisplay.text += $"  Delay: {delayList[i]}s";
            }

            // Mostrar el resultado de MGD si está disponible
            if (pointToDirectaResult.ContainsKey(i))
            {
                string mgdResult = pointToDirectaResult[i];
                coordinatesDisplay.text += $"\n    : {FormatCartesianPositions(mgdResult)}";
            }

            coordinatesDisplay.text += "\n";
        }
    }

    // Formatear las posiciones cartesianas recibidas de MGD para mejor visualización
    private string FormatCartesianPositions(string cartesianData)
    {
        string[] parts = cartesianData.Split(',');
        if (parts.Length == 6)
        {
            return $"X: {parts[0]}  Y: {parts[1]}  Z: {parts[2]}  Rx: {parts[3]}  Ry: {parts[4]}  Rz: {parts[5]}";
        }
        else
        {
            return "Datos de posición cartesiana inválidos";
        }
    }

    // Guardar las posiciones en un archivo de texto
    private void GuardarEnTxt()
    {
        string filePath = Path.Combine(savePath, "unitypositions.txt"); // Ruta completa del archivo

        using (StreamWriter writer = new StreamWriter(filePath))
        {
            // Escribir la primera línea con la palabra "articular"
            writer.WriteLine("articular");

            for (int i = 0; i < jointPositionsList.Count; i++)
            {
                // Obtener el resultado de MGD asociado al punto
                if (pointToDirectaResult.TryGetValue(i, out string mgdResult))
                {
                    // Escribir posición, velocidad y delay
                    string line = $"{mgdResult},{speedList[i]},{delayList[i]}";
                    writer.WriteLine(line);
                }
                else
                {
                    // Si no hay resultado de MGD, indicar ausencia
                    string line = $"Sin MGD,{speedList[i]},{delayList[i]}";
                    writer.WriteLine(line);
                    Debug.LogWarning($"No se encontró resultado de MGD para el punto {i}. Se guardará sin MGD.");
                }
            }
        }

        Debug.Log($"Archivo de posiciones guardado en: {filePath}");
        // No se limpian las listas para permitir agregar más posiciones si es necesario
    }

    // Enviar comandos de spline con delay al robot
    private IEnumerator SendSplineCommandsWithDelay()
    {
        if (jointPositionsList.Count == 0)
        {
            Debug.LogWarning("No hay comandos de articulaciones para enviar.");
            yield break;
        }

        // Mientras se envía la cola no se acepta jog en vivo (ambos usan JNTPoint 1).
        _trajectoryRunning = true;
        _pendingJogTarget = null;
        _lastSentJogTarget = null;

        // Iniciar actualizaciones de posiciones articulares
        jointPositionSubscriber.StartUpdating();

        // Mientras se ejecuta la trayectoria, refrescar el modelo fr5 desde ROS2 cada 100ms
        jointPositionSubscriber.StartLiveTracking(0.1f);
        // Permitir seguimiento en vivo
        // isArticularModeActive ya se limpia para seguir posición real

        // isArticularModeActive se puso en true en cuanto el usuario arrastró el
        // primer slider (ver OnSliderValueChanged), para que los mensajes de ROS2 no
        // le pisaran el valor a mitad de arrastre -- ahí el robot todavía no se ha
        // movido. Pero solo se limpiaba al final de este método, después de mandar
        // TODOS los puntos: mientras la trayectoria se ejecutaba, con el usuario ya
        // sin tocar nada, UpdateInitialJointPositions seguía descartando cada
        // posición que llegaba y los sliders se quedaban clavados donde los soltó,
        // sin seguir la posición real de la articulación. Se limpia acá, al arrancar
        // el envío, para que los sliders vuelvan a seguir la posición en vivo durante
        // toda la ejecución -- igual que ya hace el modelo 3D vía StartLiveTracking.
        isArticularModeActive = false;

        // Enviar comandos de preparación antes de los JNTPoint()
        ros2CommandSender.SendCommand("DragTeachSwitch(0)");
        Debug.Log("Enviado: DragTeachSwitch(0)");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StopMotion()");
        Debug.Log("Enviado: StopMotion()");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("ResetAllError()");
        Debug.Log("Enviado: ResetAllError()");
        yield return new WaitForSeconds(0.05f);

        ros2CommandSender.SendCommand("StartJOG(0,6,0,100)");
        Debug.Log("Enviado: StartJOG(0,6,0,100)");
        yield return new WaitForSeconds(0.5f);

        ros2CommandSender.SendCommand("StartJOG(0,6,1,100)");
        Debug.Log("Enviado: StartJOG(0,6,1,100)");
        yield return new WaitForSeconds(0.5f);

        // Añadir un breve delay antes de iniciar los comandos principales
        yield return new WaitForSeconds(1f);

        int batchSize = 5;
        int numBatches = Mathf.CeilToInt(jointPositionsList.Count / (float)batchSize);

        // Procesar y enviar comandos por lotes
        for (int batch = 0; batch < numBatches; batch++)
        {
            int startIdx = batch * batchSize;
            int endIdx = Mathf.Min(startIdx + batchSize, jointPositionsList.Count);

            // Enviar JNTPoint() para el lote actual
            for (int i = startIdx; i < endIdx; i++)
            {
                int localIndex = (i - startIdx) + 1; // Índice local de 1 a batchSize
                float[] jointPos = jointPositionsList[i];
                string jointPositionsString = string.Join(",", jointPos);
                string jointCommand = $"JNTPoint({localIndex},{jointPositionsString})";
                ros2CommandSender.SendCommand(jointCommand);
                Debug.Log($"Enviado: {jointCommand}");
                yield return new WaitForSeconds(0.05f); // Breve delay entre comandos
            }

            // Verificar si el modo delay está activo
            if (DelayModeController.Instance != null && DelayModeController.Instance.IsDelayModeActive())
            {
                // Modo con delay
                for (int i = startIdx; i < endIdx; i++)
                {
                    int localIndex = (i - startIdx) + 1;
                    float currentSpeed = speedList[i];
                    string moveCommand = $"MoveJ(JNT{localIndex},{currentSpeed})";

                    ros2CommandSender.SendCommand(moveCommand);
                    Debug.Log($"Enviado comando de movimiento: {moveCommand}");

                    // Esperar a que el robot alcance la posición objetivo
                    float[] targetJointPositions = jointPositionsList[i];
                    jointPositionSubscriber.StartUpdating();
                    yield return StartCoroutine(WaitForRobotToReachPosition(targetJointPositions, 1f)); // Tolerancia de ±1 grado

                    // Esperar el delay específico del punto
                    float pointDelay = delayList[i];

                    // Excepción para el primer punto si el delay es 0
                    if (i == 0 && pointDelay == 0)
                    {
                        pointDelay = 1f; // Delay por defecto de 1 segundo
                    }

                    Debug.Log($"Posición alcanzada para JNT{localIndex}. Esperando {pointDelay} segundos antes de continuar.");
                    yield return new WaitForSeconds(pointDelay);
                }
            }
            else
            {
                // Modo sin delay
                ros2CommandSender.SendCommand("SplineStart()");
                Debug.Log("Enviado: SplineStart()");
                yield return new WaitForSeconds(0.05f);

                // Enviar comandos SplinePTP para cada punto en el lote
                for (int i = startIdx; i < endIdx; i++)
                {
                    int localIndex = (i - startIdx) + 1;
                    float currentSpeed = speedList[i];
                    string splineCommand = $"SplinePTP(JNT{localIndex},{currentSpeed})";
                    ros2CommandSender.SendCommand(splineCommand);
                    Debug.Log($"Enviado: {splineCommand}");
                    yield return new WaitForSeconds(0.05f); // Breve delay entre comandos
                }

                ros2CommandSender.SendCommand("SplineEnd()");
                Debug.Log("Enviado: SplineEnd()");
                yield return new WaitForSeconds(0.05f);
            }

            // Pausa breve entre lotes para evitar saturación
            yield return new WaitForSeconds(0.1f);
        }

        // Limpiar listas y reiniciar estados después de enviar comandos
        jointPositionsList.Clear();
        delayList.Clear();
        speedList.Clear();
        pointToDirectaResult.Clear();
        pendingMGDIndices.Clear();
        UpdateCoordinatesDisplay();

        // Reactivar actualizaciones automáticas de posiciones articulares
        isArticularModeActive = false;
        jointPositionSubscriber.StartUpdating();
        jointPositionSubscriber.StopLiveTracking();
        _trajectoryRunning = false;
    }

    // Esperar a que el robot alcance la posición objetivo dentro de una tolerancia
    private IEnumerator WaitForRobotToReachPosition(float[] targetPositions, float tolerance)
    {
        bool positionReached = false;
        float timeout = 30f; // Tiempo máximo de espera en segundos
        float elapsedTime = 0f;

        while (!positionReached && elapsedTime < timeout)
        {
            // Obtener las posiciones actuales del robot
            float[] currentPositions = jointPositionSubscriber.GetLastKnownPositions();

            if (currentPositions == null || currentPositions.Length != targetPositions.Length)
            {
                Debug.LogWarning("No se pudieron obtener las posiciones actuales del robot.");
                yield return new WaitForSeconds(0.1f);
                elapsedTime += 0.1f;
                continue;
            }

            positionReached = true;
            for (int i = 0; i < targetPositions.Length; i++)
            {
                float difference = Mathf.Abs(currentPositions[i] - targetPositions[i]);
                if (difference > tolerance)
                {
                    positionReached = false;
                    break;
                }
            }

            if (!positionReached)
            {
                // Mostrar estado actual de la espera
                Debug.Log($"Esperando posición. Tiempo transcurrido: {elapsedTime}s");
                Debug.Log($"Posición actual: {string.Join(",", currentPositions)}");
                Debug.Log($"Posición objetivo: {string.Join(",", targetPositions)}");
                Debug.Log($"Diferencia: {string.Join(",", GetDifferences(currentPositions, targetPositions))}");

                // Esperar antes de volver a comprobar
                yield return new WaitForSeconds(0.1f);
                elapsedTime += 0.1f;
            }
            else
            {
                // Confirmar que la posición fue alcanzada
                Debug.Log("Robot ha alcanzado la posición objetivo.");
            }
        }

        if (elapsedTime >= timeout)
        {
            Debug.LogWarning("Tiempo de espera excedido. Continuando con el siguiente comando.");
        }
    }

    // Calcular las diferencias absolutas entre posiciones actuales y objetivo
    private float[] GetDifferences(float[] current, float[] target)
    {
        float[] differences = new float[current.Length];
        for (int i = 0; i < current.Length; i++)
        {
            differences[i] = Mathf.Abs(current[i] - target[i]);
        }
        return differences;
    }
}
