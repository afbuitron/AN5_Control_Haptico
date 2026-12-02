using UnityEngine;
using UnityEngine.InputSystem;

/// Esfera sólida flotando en el espacio de trabajo, solo para la escena de
/// prueba háptica. La punta de la pinza no puede atravesarla: al empujar contra
/// ella el movimiento se recorta y la punta resbala por la superficie.
///
/// Actúa en cualquier modo (Simulación, Espejo y Ejec. Real) y solo si existe en la
/// escena: en la escena principal no hay ninguna, así que los ganchos de
/// FalconCartesianController y ToolWorkspaceSafety no hacen nada allí.
///
/// Dónde se aplica:
///  - FalconCartesianController.MoveCartesian: recorta el desplazamiento que pide
///    el Falcon ANTES de resolver la cinemática inversa (así la punta resbala).
///  - ToolWorkspaceSafety.IsSafeTransition: red de seguridad para cualquier otro
///    origen de movimiento (sliders, Xbox, trayectorias): bloquea si la punta
///    entrara en la esfera.
///
/// El "punto de contacto" es la punta de los dedos de la pinza (no el flange de
/// tool_Link): tipLocalInGripper, en el espacio local del objeto "gripper".
public class HapticSphereObstacle : MonoBehaviour
{
    public static HapticSphereObstacle Instance { get; private set; }

    [Header("Esfera")]
    [Tooltip("Radio de la esfera (m). El objeto se escala solo a este tamaño.")]
    [Min(0.005f)]
    public float radius = 0.06f;

    [Header("Punta de la pinza")]
    [Tooltip("Punto de contacto en el espacio local del objeto 'gripper' (m): el centro del " +
             "extremo de los dedos. Si no hay pinza se usa el origen de tool_Link.")]
    public Vector3 tipLocalInGripper = new Vector3(-0.0509f, 0f, 0.022f);

    [Tooltip("Margen (m) entre el punto de la punta y la superficie: se detiene a radius + margen. " +
             "Cubre el grosor de los dedos (el punto es el centro del extremo, no sus esquinas).")]
    [Min(0f)]
    public float tipMargin = 0.008f;

    [Header("Fuerza en el Falcon")]
    [Tooltip("Empuja el mango del Falcon hacia fuera al apretar contra la esfera. " +
             "Usa limitFeedbackForceN y feedbackRampMm del FalconCartesianController.")]
    public bool applyForce = false;
    [Tooltip("Tecla para activar/desactivar la fuerza sin salir de Play.")]
    public Key forceToggleKey = Key.H;

    [Header("Aspecto")]
    public Color fillColor = new Color(0.20f, 0.75f, 1.00f, 0.22f);
    public Color lineColor = new Color(0.55f, 0.90f, 1.00f, 1.00f);
    public Color contactFillColor = new Color(0.20f, 1.00f, 0.45f, 0.45f);
    public Color contactLineColor = new Color(0.70f, 1.00f, 0.75f, 1.00f);
    [Min(0.0005f)]
    public float lineWidth = 0.004f;

    public bool showDebug = false;

    /// true durante ~0.15 s tras cada vez que se recortó un movimiento.
    public bool InContact => Time.unscaledTime < _contactUntil;

    // Cuánto se puede empujar la punta hacia fuera en un solo paso si está dentro (m).
    const float MaxPushOutPerStep = 0.002f;

    Transform _tool;
    Transform _gripper;
    Material _fillMat, _lineMat;
    LineRenderer[] _lines;
    float _contactUntil;

    float Reach => radius + tipMargin;
    bool Active => isActiveAndEnabled;

    /// Articulaciones (grados) del modelo 3D que se ve: el simulador local en Simulación
    /// y en Espejo (el real lo sigue), y la posición medida del robot real en Ejec. Real
    /// sin Espejo. null si no hay dato (entonces no se corrige el adelanto).
    public static float[] ModelJointsDeg()
    {
        if (RobotMode.CommandsGoToLocalSim && LocalRobotSimulator.Instance != null)
            return LocalRobotSimulator.Instance.CurrentJointsDeg;
        if (_articular == null) _articular = FindFirstObjectByType<ControlArticular>();
        var sub = _articular != null ? _articular.jointPositionSubscriber : null;
        if (sub != null && sub.HasFreshData(_articular.feedbackMaxAgeSeconds))
            return sub.GetLastKnownPositions();
        return null;
    }
    static ControlArticular _articular;

    void Awake()
    {
        Instance = this;
        BuildVisuals();
    }

    void OnDestroy()
    {
        if (Instance == this) Instance = null;
    }

    void OnValidate()
    {
        if (radius < 0.005f) radius = 0.005f;
        transform.localScale = Vector3.one * (radius * 2f);
    }

    void Update()
    {
        var kb = Keyboard.current;
        if (forceToggleKey != Key.None && kb != null && kb[forceToggleKey].wasPressedThisFrame)
        {
            applyForce = !applyForce;
            Debug.Log("[ESFERA] Fuerza en el Falcon: " + (applyForce ? "ACTIVADA" : "desactivada") +
                      " (también hace falta que el Falcon esté conectado).");
        }
        ApplyColors(InContact);
    }

    // ---------------- Punto de contacto ----------------

    void ResolveRefs()
    {
        if (_tool == null)
        {
            var go = GameObject.Find("tool_Link");
            if (go != null) _tool = go.transform;
        }
        if (_gripper == null && _tool != null)
            _gripper = _tool.Find("gripper");
    }

    /// Posición en el mundo de la punta de la pinza (dedos).
    public bool TryGetTipWorld(out Vector3 tip)
    {
        ResolveRefs();
        tip = Vector3.zero;
        if (_tool == null) return false;
        tip = _gripper != null ? _gripper.TransformPoint(tipLocalInGripper) : _tool.position;
        return true;
    }

    // ---------------- Modo puntero (HapticPlayground) ----------------

    /// Distancia con signo de un punto del mundo a la superficie de la esfera.
    public float SignedDistance(Vector3 worldPoint)
    {
        return (worldPoint - transform.position).magnitude - radius;
    }

    /// Marca la esfera como "tocada" (cambia de color unos instantes).
    public void MarkContact() { _contactUntil = Time.unscaledTime + 0.15f; }

    // ---------------- Colisión ----------------

    // Marco del robot (mm, el de LocalForwardKinematics) <-> mundo Unity (m).
    // Misma conversión que usa ToolWorkspaceSafety: U = (-X, Z, -Y) / 1000.
    static Vector3 RobotMmToUnity(Vector3 mm) { return new Vector3(-mm.x, mm.z, -mm.y) * 0.001f; }
    static Vector3 UnityToRobotMm(Vector3 u) { return new Vector3(-u.x, -u.z, u.y) * 1000f; }

    /// Recorta un desplazamiento pedido (marco del robot, mm) para que la punta no
    /// entre en la esfera. Devuelve el desplazamiento permitido. Si hubo contacto,
    /// normalRobot es la normal de la superficie (hacia fuera, marco del robot) y
    /// inwardMm lo que el movimiento pedido se metía en la esfera.
    ///
    /// leadMm = cuánto va por delante la pose ORDENADA (sliders) respecto del modelo
    /// 3D (marco del robot, mm). El objetivo se calcula desde la pose ordenada, no
    /// desde el modelo, así que la punta ordenada es la del modelo más ese adelanto;
    /// sin él la punta podría entrar hasta lo que el modelo va retrasado.
    public Vector3 ConstrainRobotDeltaMm(Vector3 deltaMm, Vector3 leadMm, out bool contact,
                                         out Vector3 normalRobot, out float inwardMm)
    {
        contact = false;
        normalRobot = Vector3.zero;
        inwardMm = 0f;
        if (!Active || !TryGetTipWorld(out Vector3 tip)) return deltaMm;
        tip += RobotMmToUnity(leadMm);

        Vector3 c = transform.position;
        float r = Reach;
        Vector3 u = RobotMmToUnity(deltaMm);
        Vector3 p = tip + u;

        Vector3 rel0 = tip - c;
        float d0 = rel0.magnitude;
        Vector3 rel = p - c;
        float d = rel.magnitude;
        if (d >= r) return deltaMm; // sigue fuera: sin cambios

        Vector3 allowed;
        Vector3 n;
        if (d0 >= r - 0.0005f)
        {
            // Fuera (o justo en la superficie): se proyecta sobre la superficie.
            n = d > 1e-6f ? rel / d : rel0 / Mathf.Max(d0, 1e-6f);
            allowed = (c + n * r) - tip;
            inwardMm = (r - d) * 1000f;
        }
        else
        {
            // Ya está dentro de la zona de contacto (la esfera se movió, o la punta se
            // hundió algo por la holgura del modelo): se quita la componente que lo
            // metería más y se le empuja hacia fuera, como máximo MaxPushOutPerStep
            // por paso, hasta volver a la superficie.
            n = rel0 / Mathf.Max(d0, 1e-6f);
            float into = Mathf.Min(0f, Vector3.Dot(u, n));
            float pushOut = Mathf.Min(r - d0, MaxPushOutPerStep);
            allowed = u - into * n + n * pushOut;
            inwardMm = -into * 1000f;
        }

        contact = true;
        normalRobot = UnityToRobotMm(n).normalized;
        _contactUntil = Time.unscaledTime + 0.15f;
        if (showDebug)
            Debug.Log("[ESFERA] Contacto: d0(cmd)=" + (d0 * 1000f).ToString("F2") + " r=" + (r * 1000f).ToString("F1") +
                      " lead=" + leadMm.magnitude.ToString("F2") + "mm pedido " + deltaMm.ToString("F2") +
                      " -> permitido " + UnityToRobotMm(allowed).ToString("F2") + " mm; d tras mover=" +
                      ((tip + allowed - c).magnitude * 1000f).ToString("F2"));
        return UnityToRobotMm(allowed);
    }

    /// Red de seguridad para cualquier movimiento. 'predictedTip' es la posición
    /// prevista de tool_Link (la que calcula ToolWorkspaceSafety); se le suma el
    /// desfase actual hasta la punta de la pinza. Bloquea solo si la punta quedaría
    /// dentro de la esfera Y más hacia dentro que ahora (así se puede salir).
    public bool IsMoveAllowed(Vector3 currentToolPos, Vector3 predictedToolPos, Vector3 leadUnity)
    {
        if (!Active || !TryGetTipWorld(out Vector3 tipNow)) return true;
        Vector3 offset = tipNow - currentToolPos;
        Vector3 tipPred = predictedToolPos + offset + leadUnity;
        tipNow += leadUnity;

        Vector3 c = transform.position;
        float dNow = (tipNow - c).magnitude;
        float dPred = (tipPred - c).magnitude;
        const float tolerance = 0.002f; // holgura numérica (IK/FK)
        if (dPred >= Reach - tolerance) return true;
        return dPred >= dNow - 0.0003f; // dentro, pero sin acercarse más (0.3 mm de holgura numérica)
    }

    // ---------------- Aspecto ----------------

    void BuildVisuals()
    {
        // Sin colisionador de física: la colisión es geométrica (arriba).
        var col = GetComponent<Collider>();
        if (col != null) Destroy(col);

        var shader = Shader.Find("Sprites/Default"); // sin luces, con alfa, siempre incluido en builds
        _fillMat = new Material(shader) { color = fillColor, renderQueue = 3000 };
        _lineMat = new Material(shader) { color = lineColor, renderQueue = 3001 };

        var mr = GetComponent<MeshRenderer>();
        if (mr != null)
        {
            mr.sharedMaterial = _fillMat;
            mr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            mr.receiveShadows = false;
        }

        // Contorno: ecuador, dos paralelos y cuatro meridianos, sobre la superficie.
        var list = new System.Collections.Generic.List<LineRenderer>();
        list.Add(MakeRing("ecuador", Quaternion.identity, 0f));
        list.Add(MakeRing("paralelo_N", Quaternion.identity, 0.6f));
        list.Add(MakeRing("paralelo_S", Quaternion.identity, -0.6f));
        for (int i = 0; i < 4; i++)
            list.Add(MakeRing("meridiano_" + i, Quaternion.Euler(90f, i * 45f, 0f), 0f));
        _lines = list.ToArray();
        ApplyColors(false);
    }

    // Circunferencia sobre la esfera. La malla de esfera de Unity mide diámetro 1
    // en local (radio 0.5). 'height' es la altura relativa al radio (-1..1): el
    // anillo queda a y = 0.5*height con radio 0.5*sqrt(1-height²).
    LineRenderer MakeRing(string ringName, Quaternion rot, float height)
    {
        var go = new GameObject(ringName);
        go.transform.SetParent(transform, false);
        go.transform.localRotation = rot;
        var lr = go.AddComponent<LineRenderer>();
        lr.useWorldSpace = false;
        lr.loop = true;
        lr.sharedMaterial = _lineMat;
        lr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        lr.receiveShadows = false;
        const int n = 64;
        lr.positionCount = n;
        float rr = 0.5f * Mathf.Sqrt(Mathf.Max(0f, 1f - height * height));
        for (int i = 0; i < n; i++)
        {
            float a = i * Mathf.PI * 2f / n;
            lr.SetPosition(i, new Vector3(Mathf.Cos(a) * rr, 0.5f * height, Mathf.Sin(a) * rr));
        }
        return lr;
    }

    void ApplyColors(bool contact)
    {
        // Sprites/Default mezcla con alfa PREMULTIPLICADO: sin multiplicar el RGB por
        // el alfa la transparencia no se nota y la esfera se ve sólida.
        if (_fillMat != null)
        {
            Color fc = contact ? contactFillColor : fillColor;
            _fillMat.color = new Color(fc.r * fc.a, fc.g * fc.a, fc.b * fc.a, fc.a);
        }
        if (_lines == null) return;
        Color lc = contact ? contactLineColor : lineColor;
        // El ancho de un LineRenderer es en unidades de mundo (no lo escala el transform).
        float w = lineWidth;
        foreach (var l in _lines)
        {
            if (l == null) continue;
            l.startColor = lc;
            l.endColor = lc;
            l.widthMultiplier = w;
        }
    }
}
