using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UI;

public class XboxCartesianController : MonoBehaviour
{
    [Header("Los mismos seis sliders de Trayectorias: J1 a J6")]
    public Slider[] jointSliders = new Slider[6];

    [Header("Velocidad cartesiana (mm/s)")]
    public float fineSpeed = 6000f;
    public float fastSpeed = 12000f;

    [Header("Modo orientación (RB)")]
    [Tooltip("Velocidad angular de las palancas, en grados por segundo.")]
    public float orientationSpeedDegPerSecond = 60f;

    [Tooltip("Máximo cambio angular por cada solución IK.")]
    public float maxOrientationStepDeg = 2f;

    [Header("Configuración")]
    [Range(0.01f, 0.4f)]
    public float deadZone = 0.10f;

    [Min(0.02f)]
    public float solveInterval = 0.04f;

    [Min(1f)]
    public float maxStepMm = 8f;

    private float nextSolveTime;
    private float nextDiagnosticTime;
    private bool warnedNoGamepad;
    private bool warnedSliders;

    // Estado del modo orientación.
    private bool orientationMode;
    private float anchorX;
    private float anchorY;
    private float anchorZ;

    // Orientación objetivo acumulada durante RB.
    private float targetRx;
    private float targetRy;
    private float targetRz;

    private void Start()
    {
        Debug.Log(
            "[XBOX] Controlador iniciado en: " + gameObject.name,
            this
        );

        CheckSliders();
    }

    private void Update()
    {
        Gamepad gamepad = Gamepad.current;

        if (gamepad == null)
        {
            if (!warnedNoGamepad)
            {
                Debug.LogWarning(
                    "[XBOX] Unity no detecta un Gamepad.current. " +
                    "Mandos registrados: " + Gamepad.all.Count +
                    ". Comprueba el Input System y la conexión."
                );

                foreach (Gamepad pad in Gamepad.all)
                    Debug.Log("[XBOX] Mando registrado: " + pad.displayName);

                warnedNoGamepad = true;
            }

            return;
        }

        warnedNoGamepad = false;

        Vector2 left = ApplyDeadZone(gamepad.leftStick.ReadValue());
        Vector2 right = ApplyDeadZone(gamepad.rightStick.ReadValue());
        float rt = gamepad.rightTrigger.ReadValue();
        bool rb = gamepad.rightShoulder.isPressed;

        if (Time.unscaledTime >= nextDiagnosticTime)
        {
            nextDiagnosticTime = Time.unscaledTime + 1f;

            Debug.Log(
                "[XBOX] Mando=" + gamepad.displayName +
                " | Izquierda=" + left.ToString("F2") +
                " | Derecha=" + right.ToString("F2") +
                " | RT=" + rt.ToString("F2") +
                " | RB=" + rb +
                " | Modo=" + (orientationMode ? "ORIENTACIÓN" : "DIRECCIÓN")
            );
        }

        if (!CheckSliders())
            return;

        // Entrar al modo orientación: capturar la pose actual una sola vez.
        if (rb && !orientationMode)
        {
            if (!EnterOrientationMode())
                return;
        }

        // Salir al soltar RB.
        if (!rb && orientationMode)
        {
            orientationMode = false;
            Debug.Log("[XBOX] Modo orientación DESACTIVADO. Modo dirección disponible.");
        }

        // Mientras RB esté pulsado, RT no se consulta para acelerar
        // ni se ejecuta ningún movimiento cartesiano de traslación.
        if (orientationMode)
        {
            Vector3 rotationInput = new Vector3(
                left.y,   // RX
                left.x,   // RY
                right.y   // RZ
            );

            MoveOrientation(rotationInput);
            return;
        }

        // MODO DIRECCIÓN ORIGINAL.
        float speed = rt > 0.5f ? fastSpeed : fineSpeed;

        // Stick izquierdo Y -> X cartesiana.
        // Stick izquierdo X -> Y cartesiana.
        // Stick derecho Y -> Z cartesiana.
        Vector3 movement = new Vector3(
            left.y * speed * Time.deltaTime,
            left.x * speed * Time.deltaTime,
            right.y * speed * Time.deltaTime
        );

        if (movement.sqrMagnitude < 0.000001f)
            return;

        if (movement.magnitude > maxStepMm)
            movement = movement.normalized * maxStepMm;

        if (Time.unscaledTime < nextSolveTime)
            return;

        nextSolveTime = Time.unscaledTime + solveInterval;
        MoveCartesian(movement);
    }

    private bool EnterOrientationMode()
    {
        float[] current = GetCurrentJoints();
        if (current == null)
            return false;

        float[] pose = LocalForwardKinematics.CartesianFromJointsDeg(current);

        if (!IsValidPose(pose))
        {
            Debug.LogWarning(
                "[XBOX ORIENTACIÓN] No se pudo capturar la pose inicial."
            );
            return false;
        }

        anchorX = pose[0];
        anchorY = pose[1];
        anchorZ = pose[2];

        targetRx = pose[3];
        targetRy = pose[4];
        targetRz = pose[5];

        orientationMode = true;
        nextSolveTime = 0f;

        Debug.Log(
            "[XBOX ORIENTACIÓN] ACTIVADO. Punto ancla FK (mm)=(" +
            anchorX.ToString("F1") + ", " +
            anchorY.ToString("F1") + ", " +
            anchorZ.ToString("F1") + "). " +
            "RT queda deshabilitado mientras RB esté pulsado."
        );

        return true;
    }

    private void MoveOrientation(Vector3 input)
    {
        if (input.sqrMagnitude < 0.000001f)
            return;

        if (Time.unscaledTime < nextSolveTime)
            return;

        nextSolveTime = Time.unscaledTime + solveInterval;

        Vector3 delta = input * orientationSpeedDegPerSecond * Time.deltaTime;

        if (delta.magnitude > maxOrientationStepDeg)
            delta = delta.normalized * maxOrientationStepDeg;

        // Calcular una orientación candidata sin cambiar aún el objetivo guardado.
        float rx = targetRx + delta.x;
        float ry = targetRy + delta.y;
        float rz = targetRz + delta.z;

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

        // XYZ permanece anclado; solo cambia RX, RY, RZ.
        FR5AnalyticIK.Result result = FR5AnalyticIK.Solve(
            anchorX, anchorY, anchorZ,
            rx, ry, rz,
            currentJoints,
            minJoints,
            maxJoints
        );

        if (!result.Success ||
            result.JointsDeg == null ||
            result.JointsDeg.Length != 6)
        {
            Debug.LogWarning(
                "[XBOX ORIENTACIÓN] No hay solución para la orientación " +
                "solicitada manteniendo el punto ancla. " +
                "Motivo: " + result.FailureReason
            );
            return;
        }

        for (int i = 0; i < 6; i++)
        {
            float angle = result.JointsDeg[i];

            if (float.IsNaN(angle) || float.IsInfinity(angle) ||
                angle < minJoints[i] - 0.01f ||
                angle > maxJoints[i] + 0.01f)
            {
                Debug.LogWarning(
                    "[XBOX ORIENTACIÓN] Solución descartada: J" +
                    (i + 1) + " fuera de los límites del slider."
                );
                return;
            }
        }

        ControlArticular articular = FindObjectOfType<ControlArticular>();
        if (articular == null)
        {
            Debug.LogError(
                "[XBOX ORIENTACIÓN] No se encontró ControlArticular.", this
            );
            return;
        }

        if (!articular.TryApplyJointAngles(result.JointsDeg, out string reason))
        {
            Debug.LogWarning("[XBOX ORIENTACIÓN] " + reason, this);
            return;
        }

        // Solo actualizar la orientación objetivo si la postura fue aceptada.
        targetRx = rx;
        targetRy = ry;
        targetRz = rz;

        Debug.Log(
            "[XBOX ORIENTACIÓN] Postura aplicada; punto ancla FK (mm)=(" +
            anchorX.ToString("F1") + ", " +
            anchorY.ToString("F1") + ", " +
            anchorZ.ToString("F1") + ")."
        );
    }

    private float[] GetCurrentJoints()
    {
        if (!CheckSliders())
            return null;

        float[] joints = new float[6];

        for (int i = 0; i < 6; i++)
            joints[i] = jointSliders[i].value;

        return joints;
    }

    private Vector2 ApplyDeadZone(Vector2 value)
    {
        if (value.magnitude < deadZone)
            return Vector2.zero;

        return Vector2.ClampMagnitude(value, 1f);
    }

    private bool CheckSliders()
    {
        if (jointSliders == null || jointSliders.Length != 6)
        {
            WarnSliders("El arreglo debe contener exactamente seis sliders.");
            return false;
        }

        for (int i = 0; i < 6; i++)
        {
            if (jointSliders[i] == null)
            {
                WarnSliders(
                    "Falta asignar J" + (i + 1) +
                    " en Joint Sliders, Element " + i + "."
                );
                return false;
            }
        }

        warnedSliders = false;
        return true;
    }

    private void WarnSliders(string message)
    {
        if (warnedSliders)
            return;

        Debug.LogError("[XBOX] " + message, this);
        warnedSliders = true;
    }

    private void MoveCartesian(Vector3 movement)
    {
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

        float[] pose =
            LocalForwardKinematics.CartesianFromJointsDeg(currentJoints);

        if (!IsValidPose(pose))
        {
            Debug.LogWarning(
                "[XBOX IK] La cinemática directa devolvió una pose inválida."
            );
            return;
        }

        float targetX = pose[0] + movement.x;
        float targetY = pose[1] + movement.y;
        float targetZ = pose[2] + movement.z;

        FR5AnalyticIK.Result result = FR5AnalyticIK.Solve(
            targetX, targetY, targetZ,
            pose[3], pose[4], pose[5],
            currentJoints,
            minJoints, maxJoints
        );

        if (!result.Success ||
            result.JointsDeg == null ||
            result.JointsDeg.Length != 6)
        {
            Debug.LogWarning(
                "[XBOX IK] Sin solución para X=" + targetX.ToString("F1") +
                " Y=" + targetY.ToString("F1") +
                " Z=" + targetZ.ToString("F1") +
                " | Motivo: " + result.FailureReason
            );
            return;
        }

        for (int i = 0; i < 6; i++)
        {
            float angle = result.JointsDeg[i];

            if (float.IsNaN(angle) || float.IsInfinity(angle) ||
                angle < minJoints[i] - 0.01f ||
                angle > maxJoints[i] + 0.01f)
            {
                Debug.LogWarning(
                    "[XBOX IK] J" + (i + 1) +
                    " queda fuera del rango del slider: " +
                    angle.ToString("F2")
                );
                return;
            }
        }

        ControlArticular articular = FindObjectOfType<ControlArticular>();
        if (articular == null)
        {
            Debug.LogError(
                "[XBOX] No se encontró ControlArticular; postura no aplicada.", this
            );
            return;
        }

        if (!articular.TryApplyJointAngles(result.JointsDeg, out string safetyReason))
        {
            Debug.LogWarning("[XBOX SEGURIDAD] " + safetyReason, this);
            return;
        }

        Debug.Log(
            "[XBOX IK] Movimiento aplicado. XYZ objetivo=(" +
            targetX.ToString("F1") + ", " +
            targetY.ToString("F1") + ", " +
            targetZ.ToString("F1") + ")"
        );
    }

    private bool IsValidPose(float[] pose)
    {
        if (pose == null || pose.Length < 6)
            return false;

        for (int i = 0; i < 6; i++)
        {
            if (float.IsNaN(pose[i]) || float.IsInfinity(pose[i]))
                return false;
        }

        return true;
    }
}
