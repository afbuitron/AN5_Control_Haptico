using UnityEngine;
using UnityEngine.UI;

public class FalconCartesianController : MonoBehaviour
{
    [Header("Referencias")]
    public Slider[] jointSliders = new Slider[6];

    [Header("Gating / Relativo")]
    [Range(0.0f, 0.1f)]
    public float deadZone = 0.005f;
    public bool requireAnyButton = true;

    [Header("Mapeo Ejes (1:1 direccional)")]
    [Tooltip("Eje del Falcon asignado a cada eje del robot (X,Y,Z). " +
             "Usa 1=X, 2=Y, 3=Z y el signo para invertir. " +
             "Por defecto: robotX=-FalconX, robotY=+FalconZ, robotZ=+FalconY")]
    public Vector3 falconAxisMap = new Vector3(-1, 3, 2);
    [Tooltip("Marcar si la posición devuelta viene en metros y hay que pasar a mm")]
    public bool convertToMm = true;

    [Header("Velocidad / Pasos (Velocidad baja por defecto)")]
    [Range(0.01f, 2.0f)]
    public float axisScale = 0.3f;
    [Min(0.5f)]
    public float maxStepMm = 2.0f;
    [Min(0.01f)]
    public float solveInterval = 0.03f;

    [Header("Velocidad por botón")]
    [Tooltip("Multiplicador de velocidad del modo dirección (botón 2 / FORWARD). " +
             "0.25 = la velocidad que antes tenía el modo espejo.")]
    [Range(0.01f, 1.0f)]
    public float directionSpeedScale = 0.25f;

    [Tooltip("Multiplicador de velocidad del modo espejo (botón 4 / CENTER). " +
             "0.125 = la mitad de la velocidad que tenía antes.")]
    [Range(0.01f, 1.0f)]
    public float mirrorSpeedScale = 0.125f;

    [Header("Parada al soltar")]
    [Tooltip("Máximo adelanto (grados, en cualquier articulación) que el objetivo puede " +
             "llevarle a la posición MEDIDA del robot. Mientras lo supere no se generan " +
             "pasos nuevos, así que al soltar el botón el robot solo recorre como mucho esto. " +
             "Antes el límite efectivo era maxJogStepDeg (10°) y por eso seguía moviéndose.")]
    [Range(0.2f, 10f)]
    public float maxTargetLeadDeg = 1f;

    [Tooltip("Modo Espejo: máximo retraso (grados) que se tolera al robot REAL respecto al " +
             "objetivo antes de dejar de generar pasos. Debe quedar por debajo del límite de " +
             "error de seguimiento del nodo (servo_max_follow_error_deg = 5°).")]
    [Range(0.5f, 4.5f)]
    public float maxRealLagDeg = 3f;

    [Header("Ejec. Real")]
    [Tooltip("En Ejec. Real, al pulsar un botón de movimiento se activa el modo Espejo " +
             "(ServoJ continuo) en vez de mover el robot con MoveJ por pasos.")]
    public bool autoMirrorInRealMode = true;

    [Header("Modo orientación (botón 1 / PLUS)")]
    [Tooltip("Máximo cambio angular por solución antes de aplicar la escala de precisión (equivalente a maxStepMm en traslación).")]
    [Min(0.1f)]
    public float maxOrientationStepDeg = 2f;

    [Tooltip("Multiplicador de velocidad sobre la del modo dirección. Con 1 el giro (≈17°/s) pedía " +
             "16-19 deg/s a la muñeca, por encima del tope de 10 deg/s del modo Espejo; 0.4 " +
             "(≈7°/s) era estable solo a medias; 0.2 (≈3.5°/s a desplazamiento máximo) es el valor " +
             "actual, más lento. También escala el giro de la punta en diagonal (J6).")]
    [Min(0.01f)]
    public float orientationSpeedScale = 0.3f;

    [Tooltip("En modo orientación, con el mango en una DIAGONAL del plano horizontal solo gira la " +
             "muñeca 3 (J6): la punta rota sobre su propio eje y el resto del robot no se mueve. " +
             "Diagonal adelante-derecha / atrás-izquierda = un sentido; adelante-izquierda / " +
             "atrás-derecha = el otro. En ejes rectos se inclina como siempre.")]
    public bool enableDiagonalSpin = true;

    [Tooltip("Qué tan diagonal debe estar el mango (0 = cualquier dirección, 1 = solo exactamente a " +
             "45°). 0.7 = ±22.5° alrededor de cada diagonal (mitad del plano para giro, mitad para inclinar).")]
    [Range(0.3f, 0.95f)]
    public float diagonalSpinThreshold = 0.7f;

    [Tooltip("Desplazamiento horizontal mínimo del mango (mm) para empezar a girar la punta en diagonal.")]
    [Min(0f)]
    public float diagonalSpinDeadZoneMm = 3f;

    [Tooltip("Invierte el sentido de giro de la punta si queda al revés de lo esperado.")]
    public bool diagonalSpinInvert = false;

    [Tooltip("Inclinación máxima de la punta respecto a la vertical. 0° = vertical, 90° = horizontal.")]
    [Range(0f, 89f)]
    public float maxTiltFromVerticalDeg = 10f;

    [Header("Realimentación de límites (temporalmente desactivada)")]
    [Tooltip("Aplica resistencia en el Falcon cuando el robot queda bloqueado por seguridad o cinemática inversa.")]
    public bool enableForceFeedback = false;
    [Range(0f, 10f)]
    public float limitFeedbackForceN = 5.0f;
    [Min(0.1f)]
    public float feedbackRampMm = 15f;

    [Header("Soporte del mango (centrado)")]
    [Tooltip("Activa los motores del Falcon para sostener el mango cerca del centro. No mueve el robot.")]
    public bool holdHandleCenter = true;
    [Tooltip("Si está activo, el centrado se libera mientras haya un botón presionado.")]
    public bool holdOnlyWhenIdle = false;
    [Tooltip("Centro objetivo en coordenadas del Falcon, en milímetros.")]
    public Vector3 holdCenterMm = new Vector3(0f, 0f, 110f);
    [Range(0f, 300f)]
    public float centerStiffnessNPerM = 80f;
    [Range(0f, 20f)]
    public float centerDampingNsPerM = 4f;
    [Range(0f, 10f)]
    public float centerMaxForceN = 6f;
    [Range(-5f, 5f)]
    public float centerGravityCompN = 0f;

    public enum FalconSource { Auto, Nativo, ROS2 }

    [Header("Fuente de datos del Falcon")]
    [Tooltip("Auto: usa el nodo ROS 2 an5_falcon/falcon_node si está vivo (Ejec. Real con " +
             "real.launch.py) y, si no, el plugin nativo. Nativo: solo el plugin (como antes). " +
             "ROS2: solo el nodo. El USB solo lo puede abrir uno: al pasar a ROS 2 Unity libera " +
             "el dispositivo y el nodo lo inicializa (~10 s de homing). La variable de entorno " +
             "UNITY_FALCON_SOURCE=auto|nativo|ros2 tiene prioridad.")]
    public FalconSource source = FalconSource.Auto;
    [Tooltip("Con la fuente ROS 2, usar el centro y el mapeo de ejes de la calibración del nodo " +
             "(~/.config/an5/falcon_calibration.yaml, se hace con F10).")]
    public bool useRosCalibration = true;

    [Header("Activación del dispositivo")]
    [Tooltip("Habilita el Falcon (también en Linux). La variable de entorno " +
             "UNITY_ENABLE_FALCON=0 lo deshabilita sin tocar la escena.")]
    public bool enableFalcon = true;
    [Tooltip("Segundos entre reintentos de inicialización si el Falcon no responde.")]
    [Min(0.5f)]
    public float initRetrySeconds = 2f;

    [Header("Debug")]
    public bool showDebug = true;
    public bool logEverySecond = true;

    private bool initialized = false;
    private bool wasPressed = false;
    // Máscara del frame anterior, para detectar el flanco del botón de la pinza.
    private uint previousButtonMask = 0u;
    private Vector3 originFalcon = Vector3.zero;
    private Vector3 feedbackForce = Vector3.zero;

    // Contacto con la esfera de la escena de prueba háptica (HapticSphereObstacle).
    // Sin esfera en la escena nada de esto se usa.
    private bool contactThisStep;
    private Vector3 contactNormalRobot;
    private Vector3 contactForce;
    private float contactForceUntil;
    private bool wasForceApplying = false;
    private bool centerHoldActive = false;
    private float nextSolveTime = 0f;
    private float nextDebugTime = 0f;
    private float nextBlockedLogTime = 0f;

    // Motivo por el que el Falcon no movió el robot. Se avisa SIEMPRE (aunque
    // showDebug esté apagado), como mucho una vez por segundo, para que un
    // rechazo de IK o de seguridad no pase en silencio.
    private void LogBlocked(string message)
    {
        if (!showDebug && Time.unscaledTime < nextBlockedLogTime) return;
        nextBlockedLogTime = Time.unscaledTime + 1f;
        Debug.LogWarning(message);
    }

    // Detección de "Falcon sin datos": con USB pero sin la fuente externa el
    // puente se inicializa, pero la posición queda congelada (bit a bit) en el
    // valor del homing y los botones en 0. Se avisa una vez por sesión.
    private Vector3 staleRefPos;
    private float staleSince = -1f;
    private bool staleWarned = false;
    private const float StaleWarnSeconds = 10f;

    private void CheckStaleData(Vector3 pos, uint buttonMask)
    {
        if (staleWarned) return;
        if (staleSince < 0f || pos != staleRefPos || buttonMask != 0u)
        {
            staleRefPos = pos;
            staleSince = Time.unscaledTime;
            return;
        }
        if (Time.unscaledTime - staleSince < StaleWarnSeconds) return;
        staleWarned = true;
        Debug.LogWarning("[FALCON] El Falcon no envía datos nuevos desde hace " +
                         StaleWarnSeconds.ToString("F0") + " s (posición congelada en " +
                         pos.ToString("F3") + " mm, sin botones). Revisa que su fuente de " +
                         "alimentación esté enchufada y con energía; luego reconecta el USB y vuelve a entrar en Play.");
    }
    private float nextInitAttemptTime = 0f;

    // Estado del modo orientación: la punta queda anclada y solo cambia Rx/Ry/Rz.
    private bool orientationMode = false;
    private Vector3 orientationOriginFalcon = Vector3.zero;
    private Vector3 orientationAnchorMm = Vector3.zero;
    private Quaternion orientationAnchorRotation = Quaternion.identity;
    private Quaternion orientationTargetRotation = Quaternion.identity;
    private float nextOrientationWarningTime = 0f;

    private void Start()
    {
        if (jointSliders == null || jointSliders.Length != 6)
        {
            jointSliders = new Slider[6];
            Slider[] all = FindObjectsOfType<Slider>();
            int idx = 0;
            foreach (Slider s in all)
            {
                if (s != null && s.name.Contains("J") && idx < 6)
                {
                    jointSliders[idx++] = s;
                }
            }
        }

        if (!IsFalconAllowed())
        {
            initialized = false;
            if (showDebug) Debug.Log("[FALCON] Deshabilitado (enableFalcon=false o UNITY_ENABLE_FALCON=0).");
            return;
        }

        if (EffectiveSource() == FalconSource.ROS2)
        {
            Debug.Log("[FALCON] Fuente ROS 2: los datos llegan del nodo an5_falcon/falcon_node.");
            return;
        }

        TryInitialize(logResult: true);
    }

    // ---------------------------------------------------------------- fuente
    private FalconSource EffectiveSource()
    {
        string env = System.Environment.GetEnvironmentVariable("UNITY_FALCON_SOURCE");
        if (!string.IsNullOrEmpty(env))
        {
            env = env.Trim().ToLowerInvariant();
            if (env == "nativo" || env == "native") return FalconSource.Nativo;
            if (env == "ros2" || env == "ros") return FalconSource.ROS2;
            if (env == "auto") return FalconSource.Auto;
        }
        return source;
    }

    private bool usingRos = false;
    private float rosLostSince = -1f;
    private int appliedCalibrationVersion = -1;
    private float nextNoRosDataLog = 0f;

    // Auto: ROS 2 en cuanto el nodo está vivo; se vuelve al nativo solo si el
    // nodo lleva 3 s sin dar señales (histéresis para no pasarse el USB de uno a
    // otro por un corte breve de rosbridge).
    private bool ShouldUseRos()
    {
        FalconSource s = EffectiveSource();
        if (s == FalconSource.Nativo) return false;
        if (s == FalconSource.ROS2) return true;
        FalconRosSource ros = FalconRosSource.Instance;
        bool alive = ros != null && ros.NodeAlive;
        if (alive)
        {
            rosLostSince = -1f;
            return true;
        }
        if (!usingRos) return false;
        if (rosLostSince < 0f) rosLostSince = Time.unscaledTime;
        return Time.unscaledTime - rosLostSince < 3f;
    }

    private void ResetMotionState()
    {
        wasPressed = false;
        originFalcon = Vector3.zero;
        previousButtonMask = 0u;
        if (orientationMode)
        {
            orientationMode = false;
            if (showDebug) Debug.Log("[FALCON ORIENTACIÓN] Modo orientación DESACTIVADO.");
        }
    }

    // Lee el Falcon desde el nodo ROS 2. false = no hay datos utilizables este frame.
    private bool ReadFromRos(out Vector3 pos, out uint buttonMask)
    {
        pos = Vector3.zero;
        buttonMask = 0u;
        FalconRosSource ros = FalconRosSource.Instance;
        if (ros == null || !ros.HasFreshPosition(0.3f))
        {
            if (Time.unscaledTime >= nextNoRosDataLog)
            {
                nextNoRosDataLog = Time.unscaledTime + 5f;
                Debug.LogWarning("[FALCON] Fuente ROS 2 sin datos del nodo falcon_node (" +
                                 (ros != null && ros.NodeAlive ? "estado " + ros.Status : "nodo no detectado") +
                                 "). ¿real.launch.py en marcha y Ejec. Real activo?");
            }
            return false;
        }
        if (ros.Calibrating) return false; // los botones confirman pasos: no mueven el robot

        if (useRosCalibration)
        {
            FalconRosSource.CalibrationData cal = ros.Calibration;
            if (cal.valid && cal.version != appliedCalibrationVersion)
            {
                appliedCalibrationVersion = cal.version;
                falconAxisMap = cal.axisMap;
                holdCenterMm = cal.centerMm;
                Debug.Log("[FALCON] Calibración del nodo aplicada (v" + cal.version + ", " + cal.fecha +
                          "): mapeo de ejes " + cal.axisMap.ToString("F0") + ", centro " +
                          cal.centerMm.ToString("F1") + " mm.");
            }
        }

        ros.SetForce(OutputForce());
        feedbackForce = Vector3.zero;
        pos = ros.PositionMm;
        if (!convertToMm) pos *= 0.001f; // el nodo publica en mm
        buttonMask = ros.ButtonMask;
        ros.SetCenterHold(holdHandleCenter && (!holdOnlyWhenIdle || buttonMask == 0u));
        return true;
    }

    // Habilitado si la casilla enableFalcon está activa, salvo que la variable de
    // entorno UNITY_ENABLE_FALCON=0 lo apague explícitamente.
    private bool IsFalconAllowed()
    {
        string falconEnv = System.Environment.GetEnvironmentVariable("UNITY_ENABLE_FALCON");
        if (falconEnv == "0") return false;
        return enableFalcon || falconEnv == "1";
    }

    // Inicializa el dispositivo como mucho cada initRetrySeconds (antes se
    // reintentaba en cada frame, lo que con el Falcon desconectado abría y
    // cerraba el USB decenas de veces por segundo).
    private void TryInitialize(bool logResult)
    {
        if (initialized || Time.unscaledTime < nextInitAttemptTime) return;
        nextInitAttemptTime = Time.unscaledTime + initRetrySeconds;

        try
        {
            initialized = FalconNative.falcon_init();
        }
        catch (System.Exception e)
        {
            initialized = false;
            if (showDebug) Debug.LogWarning("[FALCON] Excepción al inicializar: " + e.Message);
        }

        if (initialized)
        {
            if (showDebug) Debug.Log("[FALCON] Inicializado correctamente");
            wasPressed = false;
            originFalcon = Vector3.zero;
            previousButtonMask = 0u;
            ApplyCenterHold(0u);
        }
        else if (logResult && showDebug)
        {
            Debug.LogWarning("[FALCON] No se pudo inicializar; se reintentará cada " +
                             initRetrySeconds.ToString("F0") + " s. Comprueba que esté conectado y calibrado.");
        }
    }

    private void Update()
    {
        if (!IsFalconAllowed()) return;

        Vector3 pos;
        uint buttonMask;
        bool useRos = ShouldUseRos();
        if (useRos != usingRos)
        {
            usingRos = useRos;
            ResetMotionState();
            Debug.Log(useRos
                ? "[FALCON] Fuente: nodo ROS 2 (an5_falcon/falcon_node)."
                : "[FALCON] Fuente: plugin nativo.");
        }

        if (useRos)
        {
            // El USB solo lo puede abrir un proceso: se cede al nodo.
            if (initialized)
            {
                Debug.Log("[FALCON] Nodo ROS 2 del Falcon detectado: se libera el dispositivo para que " +
                          "lo abra el nodo (homing ~10 s).");
                ShutdownDevice();
            }
            if (!ReadFromRos(out pos, out buttonMask))
            {
                ResetMotionState();
                return;
            }
        }
        else
        {
            if (!initialized)
            {
                TryInitialize(logResult: false);
                if (!initialized) return;
            }

            FalconNative.SetForce(OutputForce());
            feedbackForce = Vector3.zero;

            FalconNative.falcon_update();

            pos = FalconNative.GetPosition(convertToMm);
            buttonMask = FalconNative.GetButtonMask();
            CheckStaleData(pos, buttonMask);
            ApplyCenterHold(buttonMask);
        }

        ProcessInput(pos, buttonMask);
    }

    // Lógica de teleoperación común a las dos fuentes (nativa y ROS 2).
    private void ProcessInput(Vector3 pos, uint buttonMask)
    {
        // Botón MINUS (modo agarre): cada pulsación alterna la pinza Hitbot. Se
        // envía por Modbus solo en el flanco, desde el hilo propio del
        // HitbotGripperController, sin tocar el bucle de movimiento.
        if (FalconButtonMap.WasPressed(FalconButtonMode.Agarre, previousButtonMask, buttonMask))
        {
            if (HitbotGripperController.Instance != null)
                HitbotGripperController.Instance.Toggle("Falcon MINUS");
            else
                LogBlocked("[FALCON] Botón de agarre pulsado pero no hay HitbotGripperController.");
        }
        previousButtonMask = buttonMask;

        // Escena de prueba háptica, modo mira: el mango del Falcon mueve la mira
        // (posición directa) y el robot no se mueve.
        var playground = HapticPlayground.Instance;
        if (playground != null && playground.PointerMode)
        {
            // Cualquier botón pulsado mueve la mira (embrague); la fuerza de contacto
            // empuja el mango hacia fuera de la figura tocada.
            playground.FeedFalcon(MapFalconToRobot(pos - holdCenterMm), buttonMask != 0u);
            if (playground.ForceEnabled && playground.ContactActive)
            {
                Vector3 n = playground.ContactNormalUnity;
                Vector3 nRobot = new Vector3(-n.x, -n.z, n.y); // mundo Unity -> marco del robot
                Vector3 nF = RobotToFalcon(nRobot).normalized;
                float handMm = playground.ContactDepthM * 1000f / Mathf.Max(0.1f, playground.gain);
                float ramp = Mathf.Clamp01(handMm / Mathf.Max(0.1f, feedbackRampMm));
                contactForce = nF * (limitFeedbackForceN * (0.12f + 0.88f * ramp));
                contactForceUntil = Time.unscaledTime + 0.1f;
            }
            wasPressed = false;
            originFalcon = Vector3.zero;
            orientationMode = false;
            return;
        }

        // El botón de agarre NO habilita el movimiento: si contara, al pulsarlo
        // el brazo seguiría cualquier deriva de la mano durante el agarre.
        uint motionMask = buttonMask & ~FalconButtonMap.GetMask(FalconButtonMode.Agarre);
        bool anyPressed = motionMask != 0u;
        bool precisionMode =
            FalconButtonMap.IsPressed(FalconButtonMode.Espejo, buttonMask);
        bool orientationPressed =
            FalconButtonMap.IsPressed(FalconButtonMode.Orientacion, buttonMask);

        if (logEverySecond && Time.unscaledTime >= nextDebugTime)
        {
            nextDebugTime = Time.unscaledTime + 1f;
            if (showDebug)
            {
                Debug.Log("[FALCON] pos=" + pos.ToString("F3") + " mm | anyPressed=" + anyPressed + " | mask=0x" + buttonMask.ToString("X") + " | precisionMode=" + precisionMode + " | orientationMode=" + orientationMode);
            }
        }

        // Ejec. Real: no mover hasta que el Espejo esté activo. Al activarse se
        // captura un origen nuevo (flanco), así el robot no salta.
        if ((anyPressed || orientationPressed) && !MirrorReadyForFalcon())
        {
            wasPressed = false;
            originFalcon = Vector3.zero;
            orientationMode = false;
            return;
        }

        // El botón 1/PLUS entra al modo orientación y tiene prioridad sobre
        // cualquier traslación: mientras esté pulsado, XYZ queda anclado y los
        // ejes del Falcon solo giran la punta.
        if (orientationPressed)
        {
            if (!orientationMode)
            {
                // El origen del modo dirección se invalida al entrar o intentar
                // entrar a orientación, para que el mando no salte.
                wasPressed = false;
                originFalcon = Vector3.zero;

                if (!EnterOrientationMode(pos))
                    return;
            }

            UpdateOrientation(pos);
            return;
        }

        if (orientationMode)
        {
            orientationMode = false;
            wasPressed = false;
            originFalcon = Vector3.zero;
            if (showDebug)
                Debug.Log("[FALCON ORIENTACIÓN] Modo orientación DESACTIVADO.");
        }

        if (requireAnyButton)
        {
            if (anyPressed && !wasPressed)
            {
                originFalcon = pos;
                wasPressed = true;
                if (showDebug) Debug.Log("[FALCON] Origen capturado (flanco subida): " + originFalcon.ToString("F3") + " mm");
                return;
            }

            if (!anyPressed && wasPressed)
            {
                wasPressed = false;
                originFalcon = Vector3.zero;
                if (showDebug) Debug.Log("[FALCON] Botón soltado -> origen limpiado");
                return;
            }

            if (!anyPressed)
            {
                return;
            }
        }
        else
        {
            if (!wasPressed)
            {
                originFalcon = pos;
                wasPressed = true;
                return;
            }
        }

        Vector3 deltaFalcon = pos - originFalcon;
        if (deltaFalcon.magnitude < deadZone)
        {
            return;
        }

        Vector3 mapped = MapFalconToRobot(deltaFalcon);
        Vector3 deltaRobot = mapped * axisScale;

        if (deltaRobot.magnitude > maxStepMm)
        {
            deltaRobot = deltaRobot.normalized * maxStepMm;
        }

        deltaRobot *= precisionMode ? mirrorSpeedScale : directionSpeedScale;

        if (Time.unscaledTime < nextSolveTime)
        {
            return;
        }

        nextSolveTime = Time.unscaledTime + solveInterval;

        // Si el robot va atrasado respecto al objetivo, esperar a que lo alcance
        // en vez de seguir alejando el objetivo: así se detiene al soltar.
        if (TargetTooFarAhead())
            return;

        bool moved = MoveCartesian(deltaRobot);
        if (contactThisStep) UpdateContactForce(deltaFalcon);
        bool forceApplying = enableForceFeedback && !moved;
        if (forceApplying)
        {
            float ramp = Mathf.Clamp01((deltaFalcon.magnitude - deadZone) / Mathf.Max(0.1f, feedbackRampMm));
            feedbackForce = -deltaFalcon.normalized * (limitFeedbackForceN * ramp);
        }

        if (forceApplying && !wasForceApplying && showDebug)
        {
            Debug.Log("[FALCON FUERZA] Resistencia activa: " + feedbackForce.magnitude.ToString("F2") + " N");
        }
        wasForceApplying = forceApplying;
    }

    private Vector3 MapFalconToRobot(Vector3 falcon)
    {
        return MapAxes(falcon, falconAxisMap);
    }

    private static Vector3 MapAxes(Vector3 value, Vector3 axisMap)
    {
        return new Vector3(
            PickAxis(value, axisMap.x),
            PickAxis(value, axisMap.y),
            PickAxis(value, axisMap.z)
        );
    }

    private static float PickAxis(Vector3 value, float spec)
    {
        int axis = Mathf.Clamp(Mathf.RoundToInt(Mathf.Abs(spec)), 1, 3) - 1;
        float sign = spec < 0f ? -1f : 1f;
        float component = axis == 0 ? value.x : axis == 1 ? value.y : value.z;
        return component * sign;
    }

    private bool EnterOrientationMode(Vector3 falconPos)
    {
        float[] currentJoints = GetCurrentJoints();
        if (currentJoints == null)
            return false;

        float[] pose = LocalForwardKinematics.CartesianFromJointsDeg(currentJoints);
        if (!IsValidPose(pose))
        {
            Debug.LogWarning("[FALCON ORIENTACIÓN] No se pudo capturar la pose inicial.");
            return false;
        }

        orientationAnchorMm = new Vector3(pose[0], pose[1], pose[2]);
        orientationAnchorRotation = RotationFromRxRyRz(pose[3], pose[4], pose[5]);
        orientationTargetRotation = orientationAnchorRotation;
        orientationOriginFalcon = falconPos;
        orientationMode = true;
        nextSolveTime = 0f;

        if (showDebug)
        {
            Debug.Log(
                "[FALCON ORIENTACIÓN] ACTIVADO. Punto ancla (mm)=(" +
                orientationAnchorMm.x.ToString("F1") + ", " +
                orientationAnchorMm.y.ToString("F1") + ", " +
                orientationAnchorMm.z.ToString("F1") + "). " +
                "Inclinación actual=" +
                ToolTiltFromVerticalDeg(orientationAnchorRotation).ToString("F1") + "°.");
        }

        return true;
    }

    private void UpdateOrientation(Vector3 falconPos)
    {
        Vector3 deltaFalcon = falconPos - orientationOriginFalcon;

        if (deltaFalcon.magnitude < deadZone)
            deltaFalcon = Vector3.zero;

        // Mango en diagonal del plano horizontal: solo gira J6 (punta sobre su
        // propio eje, robot quieto) y las inclinaciones quedan congeladas.
        if (TryDiagonalSpin(deltaFalcon))
            return;

        // Misma fórmula de velocidad que el modo espejo: se escala, se limita
        // el paso y luego se aplica la reducción de precisión.
        Vector3 translate = MapFalconToRobot(deltaFalcon);
        Vector3 rotationDelta =
            new Vector3(-translate.y, translate.x, translate.z) * axisScale;

        if (rotationDelta.magnitude > maxOrientationStepDeg)
            rotationDelta = rotationDelta.normalized * maxOrientationStepDeg;

        rotationDelta *= directionSpeedScale * orientationSpeedScale;

        // Rotación aplicada sobre los ejes del mundo DH. Los ejes de inclinación
        // quedan invertidos respecto a la traslación (adelante/atrás y derecha/izquierda).
        // Se acumula sobre la orientación actual: mantener el mango desplazado
        // produce rotación continua, igual que la traslación del modo espejo.
        Quaternion desiredRotation = orientationTargetRotation;
        float rotationAngle = Mathf.Min(rotationDelta.magnitude, 179f);
        if (rotationAngle > 0.000001f)
            desiredRotation =
                Quaternion.AngleAxis(rotationAngle, rotationDelta.normalized) * orientationTargetRotation;

        if (Time.unscaledTime < nextSolveTime)
            return;

        nextSolveTime = Time.unscaledTime + solveInterval;

        if (TargetTooFarAhead())
            return;

        Quaternion candidateRotation = RotateTowardsPrecise(
            orientationTargetRotation, desiredRotation, maxOrientationStepDeg);

        if (PreciseAngleDeg(orientationTargetRotation, candidateRotation) < 0.0001f)
            return;

        float tilt = ToolTiltFromVerticalDeg(candidateRotation);
        float currentTilt = ToolTiltFromVerticalDeg(orientationTargetRotation);

        // Límite de inclinación: si el paso inclinaría más allá del máximo, en vez
        // de rechazarlo entero (el giro se frenaba en seco y arrancaba a golpes en
        // el borde) se proyecta el eje de la herramienta sobre el cono del límite.
        // Así se conserva la parte del giro que no inclina (deslizar por el borde y
        // girar sobre el eje de la herramienta). Si ya estaba por encima del
        // máximo, el cono es la inclinación actual: nunca salta hacia dentro.
        if (tilt > maxTiltFromVerticalDeg + 0.05f && tilt > currentTilt + 0.001f)
        {
            candidateRotation = ClampTilt(candidateRotation,
                Mathf.Max(maxTiltFromVerticalDeg, currentTilt));
            tilt = ToolTiltFromVerticalDeg(candidateRotation);
            if (Time.unscaledTime >= nextOrientationWarningTime)
            {
                nextOrientationWarningTime = Time.unscaledTime + 2f;
                Debug.Log(
                    "[FALCON ORIENTACIÓN] En el límite de inclinación (" +
                    maxTiltFromVerticalDeg.ToString("F1") + "°): el giro desliza por el borde.");
            }
            if (PreciseAngleDeg(orientationTargetRotation, candidateRotation) < 0.0001f)
                return;
        }

        Matrix4x4 candidateMatrix = Matrix4x4.Rotate(candidateRotation);
        FR5AnalyticIK.DecodeRxRyRz(
            candidateMatrix, out float candidateRx, out float candidateRy, out float candidateRz);

        float[] currentJoints = GetCurrentJoints();
        if (currentJoints == null)
            return;

        float[] minJoints = new float[6];
        float[] maxJoints = new float[6];
        for (int i = 0; i < 6; i++)
        {
            minJoints[i] = jointSliders[i].minValue;
            maxJoints[i] = jointSliders[i].maxValue;
        }

        FR5AnalyticIK.Result result = FR5AnalyticIK.Solve(
            orientationAnchorMm.x, orientationAnchorMm.y, orientationAnchorMm.z,
            candidateRx, candidateRy, candidateRz,
            currentJoints,
            minJoints, maxJoints
        );

        if (!result.Success || result.JointsDeg == null || result.JointsDeg.Length != 6)
        {
            LogBlocked("[FALCON ORIENTACIÓN] Sin solución manteniendo el punto ancla | " + result.FailureReason);
            return;
        }

        for (int i = 0; i < 6; i++)
        {
            float angle = result.JointsDeg[i];
            if (float.IsNaN(angle) || float.IsInfinity(angle) ||
                angle < minJoints[i] - 0.01f || angle > maxJoints[i] + 0.01f)
            {
                LogBlocked("[FALCON ORIENTACIÓN] J" + (i + 1) + " fuera de rango: " + angle.ToString("F2"));
                return;
            }
        }

        ControlArticular articular = GetArticular();
        if (articular == null)
        {
            Debug.LogError("[FALCON ORIENTACIÓN] No se encontró ControlArticular");
            return;
        }

        if (!articular.TryApplyJointAngles(result.JointsDeg, out string safetyReason))
        {
            LogBlocked("[FALCON ORIENTACIÓN] " + safetyReason);
            return;
        }

        orientationTargetRotation = candidateRotation;

        if (showDebug)
        {
            Debug.Log(
                "[FALCON ORIENTACIÓN] Postura aplicada. Inclinación=" +
                tilt.ToString("F1") + "° | ancla=(" +
                orientationAnchorMm.x.ToString("F1") + ", " +
                orientationAnchorMm.y.ToString("F1") + ", " +
                orientationAnchorMm.z.ToString("F1") + ") mm.");
        }
    }

    // Giro de la punta con J6 solo. d = desplazamiento del mango (marco del Falcon:
    // X lateral, Y profundidad, Z vertical). En el plano horizontal, con
    // r = |(x,y)|, la señal 2·x·y/r vale +r en la diagonal "x e y del mismo signo",
    // −r en la otra diagonal y 0 sobre los ejes. Devuelve true si el mango está en
    // zona diagonal (el llamador no debe inclinar), aunque este ciclo no avance.
    private bool TryDiagonalSpin(Vector3 d)
    {
        if (!enableDiagonalSpin)
            return false;

        float r = Mathf.Sqrt(d.x * d.x + d.y * d.y);
        if (r <= Mathf.Max(deadZone, diagonalSpinDeadZoneMm) || r < Mathf.Abs(d.z))
            return false; // casi quieto o predomina el movimiento vertical

        float sin2 = 2f * d.x * d.y / (r * r); // ±1 en diagonales, 0 en ejes
        if (Mathf.Abs(sin2) < diagonalSpinThreshold)
            return false;

        float signal = sin2 * r * (diagonalSpinInvert ? -1f : 1f);
        float stepDeg =
            Mathf.Clamp(signal * axisScale, -maxOrientationStepDeg, maxOrientationStepDeg) *
            directionSpeedScale * orientationSpeedScale;

        if (Time.unscaledTime < nextSolveTime)
            return true;
        nextSolveTime = Time.unscaledTime + solveInterval;

        if (TargetTooFarAhead())
            return true;

        float[] joints = GetCurrentJoints();
        if (joints == null)
            return true;

        float[] target = (float[])joints.Clone();
        target[5] += stepDeg;

        float min5 = jointSliders[5].minValue;
        float max5 = jointSliders[5].maxValue;
        if (target[5] < min5 || target[5] > max5)
        {
            LogBlocked("[FALCON ORIENTACIÓN] J6 llegó a su límite (" + target[5].ToString("F1") + "°).");
            return true;
        }

        ControlArticular articular = GetArticular();
        if (articular == null)
        {
            Debug.LogError("[FALCON ORIENTACIÓN] No se encontró ControlArticular");
            return true;
        }

        if (!articular.TryApplyJointAngles(target, out string reason))
        {
            LogBlocked("[FALCON ORIENTACIÓN] " + reason);
            return true;
        }

        // Mantener la referencia de inclinación al volver a ejes rectos: sin esto
        // el siguiente paso de inclinación desharía el giro.
        float[] pose = LocalForwardKinematics.CartesianFromJointsDeg(target);
        if (IsValidPose(pose))
            orientationTargetRotation = RotationFromRxRyRz(pose[3], pose[4], pose[5]);

        if (showDebug)
            Debug.Log("[FALCON ORIENTACIÓN] Giro de punta (J6) " + stepDeg.ToString("F3") +
                      "° → J6=" + target[5].ToString("F1") + "°");
        return true;
    }

    // Quaternion.Angle / RotateTowards de Unity devuelven 0 para giros menores de
    // ~0.16° (comparan el producto punto con 0.999999). Los pasos lentos del modo
    // orientación (≈0.1° por ciclo) caían por debajo y se descartaban enteros, así
    // que se calcula el ángulo con la parte vectorial del cuaternión relativo.
    private static float PreciseAngleDeg(Quaternion a, Quaternion b)
    {
        Quaternion d = Quaternion.Inverse(a) * b;
        float v = Mathf.Sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
        return 2f * Mathf.Atan2(v, Mathf.Abs(d.w)) * Mathf.Rad2Deg;
    }

    private static Quaternion RotateTowardsPrecise(Quaternion from, Quaternion to, float maxDeg)
    {
        float angle = PreciseAngleDeg(from, to);
        if (angle <= 1e-6f) return to;
        return Quaternion.SlerpUnclamped(from, to, Mathf.Min(1f, maxDeg / angle));
    }

    private static Quaternion RotationFromRxRyRz(
        float rxDeg, float ryDeg, float rzDeg)
    {
        Matrix4x4 m = FR5AnalyticIK.BuildTargetMatrix(
            0f, 0f, 0f, rxDeg, ryDeg, rzDeg);
        return m.rotation;
    }

    // Lleva el eje de la herramienta al borde del cono de inclinación maxTiltDeg
    // (alrededor de la vertical hacia abajo) con el giro mínimo, conservando el
    // giro alrededor del propio eje de la herramienta.
    private static Quaternion ClampTilt(Quaternion rotation, float maxTiltDeg)
    {
        Vector3 down = new Vector3(0f, 0f, -1f);
        Vector3 axis = rotation * Vector3.forward;
        Vector3 perp = axis - Vector3.Dot(axis, down) * down;
        if (perp.sqrMagnitude < 1e-10f) return rotation; // vertical: nada que limitar
        perp.Normalize();
        float rad = maxTiltDeg * Mathf.Deg2Rad;
        Vector3 clamped = Mathf.Cos(rad) * down + Mathf.Sin(rad) * perp;
        return Quaternion.FromToRotation(axis, clamped) * rotation;
    }

    // Ángulo entre el eje Z de la herramienta y la vertical hacia abajo.
    // 0° = punta vertical, 90° = punta horizontal.
    private static float ToolTiltFromVerticalDeg(Quaternion rotation)
    {
        Vector3 toolAxis = rotation * Vector3.forward;
        return Mathf.Acos(Mathf.Clamp(-toolAxis.z, -1f, 1f)) * Mathf.Rad2Deg;
    }

    // Fuerza que se manda al Falcon: la de límites (si está habilitada) más la de
    // contacto con la esfera (HapticSphereObstacle.applyForce).
    private Vector3 OutputForce()
    {
        Vector3 f = enableForceFeedback ? feedbackForce : Vector3.zero;
        var sphere = HapticSphereObstacle.Instance;
        var pg = HapticPlayground.Instance;
        bool pointerForce = pg != null && pg.PointerMode && pg.ForceEnabled;
        if ((pointerForce || (sphere != null && sphere.applyForce)) && RobotMode.CommandsGoToLocalSim &&
            Time.unscaledTime < contactForceUntil)
            f += contactForce;
        return f;
    }

    // Marco del robot -> marco del Falcon (inverso de MapFalconToRobot: la matriz
    // es una permutación con signos, así que la inversa es la traspuesta).
    private Vector3 RobotToFalcon(Vector3 r)
    {
        Vector3 ex = MapFalconToRobot(Vector3.right);
        Vector3 ey = MapFalconToRobot(Vector3.up);
        Vector3 ez = MapFalconToRobot(Vector3.forward);
        return new Vector3(Vector3.Dot(r, ex), Vector3.Dot(r, ey), Vector3.Dot(r, ez));
    }

    // Empuja el mango hacia fuera de la esfera en proporción a cuánto aprieta la
    // mano contra ella (misma rampa que la resistencia de límites).
    private void UpdateContactForce(Vector3 deltaFalcon)
    {
        var sphere = HapticSphereObstacle.Instance;
        if (sphere == null || !sphere.applyForce) return;
        Vector3 nF = RobotToFalcon(contactNormalRobot).normalized;
        float inwardHand = Mathf.Max(0f, Vector3.Dot(deltaFalcon, -nF));
        float ramp = Mathf.Clamp01(inwardHand / Mathf.Max(0.1f, feedbackRampMm));
        contactForce = nF * (limitFeedbackForceN * ramp);
        contactForceUntil = Time.unscaledTime + 0.1f;
    }

    private bool MoveCartesian(Vector3 movement)
    {
        contactThisStep = false;
        if (movement.sqrMagnitude < 0.000001f)
            return false;

        if (jointSliders == null)
            return false;

        for (int i = 0; i < 6; i++)
        {
            if (jointSliders[i] == null)
                return false;
        }

        float[] currentJoints = GetCurrentJoints();
        if (currentJoints == null)
            return false;

        float[] pose = LocalForwardKinematics.CartesianFromJointsDeg(currentJoints);
        if (!IsValidPose(pose))
        {
            LogBlocked("[FALCON IK] Pose FK inválida");
            return false;
        }

        // Escena de prueba háptica: la esfera recorta el movimiento para que la
        // punta de la pinza resbale por su superficie en vez de atravesarla.
        if (HapticSphereObstacle.Instance != null)
        {
            // Adelanto de la pose ordenada respecto del modelo 3D (simulador local).
            Vector3 leadMm = Vector3.zero;
            float[] modelJoints = HapticSphereObstacle.ModelJointsDeg();
            if (modelJoints != null && modelJoints.Length >= 6)
            {
                float[] modelPose = LocalForwardKinematics.CartesianFromJointsDeg(modelJoints);
                if (IsValidPose(modelPose))
                    leadMm = new Vector3(pose[0] - modelPose[0], pose[1] - modelPose[1], pose[2] - modelPose[2]);
            }
            movement = HapticSphereObstacle.Instance.ConstrainRobotDeltaMm(
                movement, leadMm, out contactThisStep, out contactNormalRobot, out _);
            if (movement.sqrMagnitude < 0.000001f)
                return false; // empuja justo de frente: no hay movimiento permitido
        }

        float targetX = pose[0] + movement.x;
        float targetY = pose[1] + movement.y;
        float targetZ = pose[2] + movement.z;

        float[] minJoints = new float[6];
        float[] maxJoints = new float[6];
        for (int i = 0; i < 6; i++)
        {
            minJoints[i] = jointSliders[i].minValue;
            maxJoints[i] = jointSliders[i].maxValue;
        }

        FR5AnalyticIK.Result result = FR5AnalyticIK.Solve(
            targetX, targetY, targetZ,
            pose[3], pose[4], pose[5],
            currentJoints,
            minJoints, maxJoints
        );

        if (!result.Success || result.JointsDeg == null || result.JointsDeg.Length != 6)
        {
            LogBlocked("[FALCON IK] Sin solución | " + result.FailureReason);
            return false;
        }

        for (int i = 0; i < 6; i++)
        {
            float angle = result.JointsDeg[i];
            if (float.IsNaN(angle) || float.IsInfinity(angle) ||
                angle < minJoints[i] - 0.01f || angle > maxJoints[i] + 0.01f)
            {
                LogBlocked("[FALCON IK] J" + (i + 1) + " fuera de rango: " + angle.ToString("F2"));
                return false;
            }
        }

        ControlArticular articular = GetArticular();
        if (articular == null)
        {
            LogBlocked("[FALCON] No se encontró ControlArticular");
            return false;
        }

        if (!articular.TryApplyJointAngles(result.JointsDeg, out string safetyReason))
        {
            LogBlocked("[FALCON SEGURIDAD] " + safetyReason);
            return false;
        }

        if (showDebug) Debug.Log("[FALCON] Movimiento aplicado: delta=" + movement.ToString("F2") + " -> XYZ=(" + targetX.ToString("F1") + "," + targetY.ToString("F1") + "," + targetZ.ToString("F1") + ")");
        return true;
    }

    private ControlArticular cachedArticular;

    // Antes se buscaba con FindObjectOfType en cada solución (~33 veces/s).
    private ControlArticular GetArticular()
    {
        if (cachedArticular == null) cachedArticular = FindObjectOfType<ControlArticular>();
        return cachedArticular;
    }

    // true si el objetivo (sliders) va demasiado por delante del robot.
    //  - Simulación / Espejo: se compara con el SIMULADO (el maestro, se lee
    //    directo cada frame) con maxTargetLeadDeg; en Espejo además con el REAL
    //    medido, con maxRealLagDeg. Antes se comparaba solo con el real a 1°: el
    //    real va unos ms detrás por la red y el ServoJ, así que el Falcon se
    //    frenaba y arrancaba todo el tiempo (tirones).
    //  - Ejec. Real sin Espejo: con la posición medida del robot.
    // Sin jog en vivo o sin medida reciente no bloquea: de eso se encarga ControlArticular.
    private bool TargetTooFarAhead()
    {
        ControlArticular articular = GetArticular();
        if (articular == null || !articular.liveJogEnabled) return false;

        float[] target = GetCurrentJoints();
        if (target == null) return false;

        if (RobotMode.CommandsGoToLocalSim && LocalRobotSimulator.Instance != null)
        {
            if (ExceedsLead(target, LocalRobotSimulator.Instance.CurrentJointsDeg, maxTargetLeadDeg))
                return true;
            if (!RobotMode.IsMirror) return false;
            JointPositionSubscriber real = articular.jointPositionSubscriber;
            return real != null && real.HasFreshData(articular.feedbackMaxAgeSeconds) &&
                   ExceedsLead(target, real.GetLastKnownPositions(), maxRealLagDeg);
        }

        JointPositionSubscriber sub = articular.jointPositionSubscriber;
        if (sub == null || !sub.HasFreshData(articular.feedbackMaxAgeSeconds)) return false;
        return ExceedsLead(target, sub.GetLastKnownPositions(), maxTargetLeadDeg);
    }

    private static bool ExceedsLead(float[] target, float[] measured, float limitDeg)
    {
        if (measured == null || measured.Length < 6) return false;
        for (int i = 0; i < 6; i++)
            if (Mathf.Abs(target[i] - measured[i]) > limitDeg)
                return true;
        return false;
    }

    // Ejec. Real: el Falcon mueve el robot por el modo Espejo (ServoJ continuo).
    // Por MoveJ (un comando cada 100 ms con blendT 500 ms) el movimiento sale
    // lento y a tirones. Se pide activar el Espejo y no se mueve hasta que esté activo.
    private float nextMirrorRequestTime = 0f;
    private bool MirrorReadyForFalcon()
    {
        if (!autoMirrorInRealMode || RobotMode.IsSimulation || RobotMode.IsMirror) return true;

        RealMirrorController mirror = RealMirrorController.Instance;
        if (mirror == null) return true; // sin espejo en la escena: se usa el jog por MoveJ

        if (Time.unscaledTime >= nextMirrorRequestTime)
        {
            nextMirrorRequestTime = Time.unscaledTime + 2f;
            mirror.mirrorEnabled = true; // RealMirrorController.Update lo activa (o avisa por qué no)
            Debug.Log("[FALCON] Ejec. Real: activando modo Espejo para un control continuo (F8 lo desactiva).");
        }
        return false;
    }

    private float[] GetCurrentJoints()
    {
        float[] joints = new float[6];
        for (int i = 0; i < 6; i++)
        {
            if (jointSliders[i] == null) return null;
            joints[i] = jointSliders[i].value;
        }
        return joints;
    }

    private bool IsValidPose(float[] pose)
    {
        if (pose == null || pose.Length < 6) return false;
        for (int i = 0; i < 6; i++)
        {
            if (float.IsNaN(pose[i]) || float.IsInfinity(pose[i])) return false;
        }
        return true;
    }

    private void ApplyCenterHold(uint buttonMask)
    {
        bool enabled = holdHandleCenter && (!holdOnlyWhenIdle || buttonMask == 0u);
        if (enabled != centerHoldActive)
        {
            centerHoldActive = enabled;
            if (showDebug)
            {
                Debug.Log("[FALCON SOPORTE] Centrado " + (enabled ? "activado" : "desactivado") +
                    " | centro=" + holdCenterMm.ToString("F1") + " mm | K=" + centerStiffnessNPerM.ToString("F1") +
                    " N/m | Fmax=" + centerMaxForceN.ToString("F1") + " N");
            }
        }
        Vector3 centerMeters = holdCenterMm * 0.001f;
        FalconNative.SetCenterHold(enabled, centerMeters, centerStiffnessNPerM,
            centerDampingNsPerM, centerMaxForceN, centerGravityCompN);
    }

    private void OnDisable()
    {
        if (initialized)
        {
            Vector3 centerMeters = holdCenterMm * 0.001f;
            FalconNative.SetCenterHold(false, centerMeters, centerStiffnessNPerM,
                centerDampingNsPerM, centerMaxForceN, centerGravityCompN);
        }
        ClearForce();
    }

    private void OnApplicationFocus(bool hasFocus)
    {
        if (!hasFocus) ClearForce();
    }

    private void ClearForce()
    {
        feedbackForce = Vector3.zero;
        wasForceApplying = false;
        if (initialized)
        {
            FalconNative.SetForce(Vector3.zero);
            FalconNative.falcon_update();
        }
    }

    // Libera el dispositivo al salir de Play o cerrar la app. Antes estaba detrás
    // de la condición vieja UNITY_ENABLE_FALCON=1: sin esa variable nunca se
    // llamaba a Shutdown, el Falcon quedaba abierto dentro del proceso del Editor
    // y la siguiente sesión de Play se bloqueaba en falcon_init().
    private void OnApplicationQuit() { ShutdownDevice(); }

    private void OnDestroy() { ShutdownDevice(); }

    private void ShutdownDevice()
    {
        if (!initialized) return;
        initialized = false;
        try { FalconNative.Shutdown(); } catch { }
    }
}
