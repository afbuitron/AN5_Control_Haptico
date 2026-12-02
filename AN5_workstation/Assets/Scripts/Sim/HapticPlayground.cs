using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.UI;

/// Modo "mira" de la escena de prueba háptica (solo existe en AN5_PruebaHaptica).
///
///  - Un botón 3D en la mesa (disco naranja con texto) que se activa TOCÁNDOLO con
///    la punta de la pinza o con la mira. Con él se quita el robot (se ocultan sus
///    mallas, el brazo sigue existiendo) y aparece la mira; tocarlo otra vez trae
///    el robot de vuelta.
///  - La mira es solo un punto de referencia (como la de un videojuego): sigue la
///    POSICIÓN del mango del Falcon (control directo, no velocidad). No atraviesa
///    las figuras ni la esfera: resbala por su superficie y se ilumina el contorno.
///  - Una lista de botones en una esquina de la pantalla (cubo, pirámide, cilindro,
///    cono) hace aparecer figuras flotando sobre la mesa. Solo se ven con la mira;
///    con el robot puesto solo está la esfera.
///
/// Mientras la mira está activa, FalconCartesianController no mueve el robot: pasa
/// la posición del mango a FeedFalcon(). Sin Falcon se puede mover con las flechas
/// (X/Z) y R/F (altura).
public class HapticPlayground : MonoBehaviour
{
    public static HapticPlayground Instance { get; private set; }

    public enum Kind { Cube, Pyramid, Cylinder, Cone }

    [Header("Modo")]
    [Tooltip("La escena arranca sin robot y solo con la mira (sin botón para traer el robot).")]
    public bool alwaysPointer = true;

    [Header("Mira")]
    [Tooltip("Posición de la mira cuando el mango del Falcon está en su centro.")]
    public Vector3 pointerCenter = new Vector3(-0.01f, 1.05f, 0.06f);
    [Tooltip("Metros de mesa por metro de mango. Se mueve con un botón del Falcon pulsado " +
             "(como un embrague): se suelta, se recoloca la mano y se vuelve a pulsar.")]
    public float gain = 4f;
    [Tooltip("Ganancias del botón PRECISIÓN (normal / fina).")]
    public float normalGain = 4f, fineGain = 2f;
    [Tooltip("Zona de la mira: toda la mesa (X -0.34..0.32, Z -0.66..0.80) y la altura sobre ella.")]
    public Vector3 boxMin = new Vector3(-0.33f, 0.80f, -0.65f);
    public Vector3 boxMax = new Vector3(0.31f, 1.40f, 0.78f);
    [Tooltip("Distancia (m) a la que la mira se detiene de la superficie de una figura.")]
    public float pointerMargin = 0.025f;
    [Tooltip("Altura de la superficie de la mesa (m), para la sombra del cursor.")]
    public float tableY = 0.768f;
    public float keyboardSpeed = 0.35f;

    [Header("Figuras")]
    public float spawnHeight = 1.00f;

    [Header("Imán (ayuda para apuntar)")]
    [Tooltip("La mira se inclina suavemente hacia la superficie de la figura cercana.")]
    public bool magnetEnabled = true;
    [Tooltip("Distancia (m) a la superficie dentro de la cual empieza a atraer.")]
    public float magnetRange = 0.10f;
    [Tooltip("Fuerza de la atracción (0..1): fracción del camino hasta la superficie que se recorre estando pegado a ella.")]
    [Range(0f, 0.8f)] public float magnetStrength = 0.6f;

    [Header("Fuerza háptica")]
    [Tooltip("El Falcon empuja la mano hacia fuera al apretar la mira contra una figura o la esfera.")]
    public bool forceEnabled = true;

    public bool PointerMode { get; private set; }
    public bool ForceEnabled => forceEnabled;
    /// Hay contacto de la mira con una figura/esfera en el último frame de movimiento.
    public bool ContactActive { get; private set; }
    /// Normal de la superficie tocada (mundo Unity, hacia fuera) y cuánto empuja la mano
    /// hacia dentro (m, de mesa).
    public Vector3 ContactNormalUnity { get; private set; }
    public float ContactDepthM { get; private set; }
    public Vector3 PointerPosition => _pointer;
    public int ShapeCount => _shapes.Count;

    // ---- Aspecto ----
    static readonly Color FillColor = new Color(0.20f, 0.75f, 1.00f, 0.22f);
    static readonly Color LineColor = new Color(0.55f, 0.90f, 1.00f, 1.00f);
    static readonly Color HitFill = new Color(0.20f, 1.00f, 0.45f, 0.45f);
    static readonly Color HitLine = new Color(0.70f, 1.00f, 0.75f, 1.00f);
    static readonly Color PadFill = new Color(1.00f, 0.50f, 0.00f, 0.55f);
    static readonly Color PadLine = new Color(1.00f, 0.75f, 0.35f, 1.00f);
    const float LineW = 0.004f;
    const float BallRadius = 0.025f;
    const float AxisLen = 0.085f;
    const float NearDistance = 0.08f;
    static readonly Color NearFill = new Color(1.00f, 0.85f, 0.25f, 0.20f);
    static readonly Color NearLine = new Color(1.00f, 0.90f, 0.40f, 1.00f);

    class Shape
    {
        public Kind kind;
        public GameObject go;
        public Material fill;
        public LineRenderer[] lines;
        public float hitUntil;
        public bool near;
        public bool isPad;
        public Color fillCol, lineCol;
        // Medidas locales (m)
        public float a, h; // cubo: a=medio lado; pirámide: a=medio lado base, h=alto;
                           // cilindro: a=radio, h=medio alto; cono: a=radio base, h=alto
    }

    readonly List<Shape> _shapes = new List<Shape>();
    Material _lineMat;
    Vector3 _pointer;
    Vector3 _target;
    Vector3 _anchorHandle, _anchorPointer;
    bool _wasPressed;
    Vector3 _resN; bool _resHit;
    float _lastFalconTime = -10f;

    GameObject _pointerRoot;
    LineRenderer[] _axes, _shadowCross, _gridLines;
    LineRenderer _guide, _guideRing;
    GameObject _guideRoot;
    Material _ballMat;
    Material _reticleMat;

    Transform _robotRoot;
    float _nextHideSweep;
    readonly List<Renderer> _hiddenRenderers = new List<Renderer>();
    FalconCartesianController _falcon;
    bool _prevHold, _prevOnlyIdle;

    GameObject _uiRoot;
    GameObject _figuresGroup;
    Text _robotBtnText, _forceBtnText, _precBtnText, _magnetBtnText;
    bool fine;

    void Awake()
    {
        Instance = this;
        _pointer = pointerCenter;
    }

    void OnDestroy()
    {
        if (Instance == this) Instance = null;
        if (PointerMode) RestoreRobot();
    }

    void Start()
    {
        var shader = Shader.Find("Sprites/Default");
        _lineMat = new Material(shader) { color = Color.white, renderQueue = 3001 };
        _reticleMat = new Material(shader) { color = Color.white, renderQueue = 3500 };
        var rt = GameObject.Find("fr5v6");
        if (rt != null) _robotRoot = rt.transform;
        _falcon = FindFirstObjectByType<FalconCartesianController>();

        BuildPointer();
        BuildUi();
        _pointerRoot.SetActive(false);
        _guideRoot.SetActive(false);
        if (alwaysPointer) SetPointerMode(true);
    }

    // ===================== Bucle =====================

    void Update()
    {
        bool sim = RobotMode.IsSimulation;
        if (_uiRoot != null && _uiRoot.activeSelf != sim) _uiRoot.SetActive(sim);
        if (!sim)
        {
            if (PointerMode) SetPointerMode(false);
            return;
        }

        var kb = Keyboard.current;
        if (PointerMode && Time.unscaledTime >= _nextHideSweep)
        {
            // Algunos scripts crean mallas del robot después de arrancar (dedos de la
            // pinza): se vuelven a ocultar para que no queden flotando.
            _nextHideSweep = Time.unscaledTime + 0.5f;
            HideRobot(append: true);
        }
        if (PointerMode)
        {
            // Sin Falcon (sin datos recientes) se mueve con el teclado.
            if (kb != null && Time.unscaledTime - _lastFalconTime > 0.5f)
            {
                Vector3 v = Vector3.zero;
                if (kb[Key.RightArrow].isPressed) v.x += 1f;
                if (kb[Key.LeftArrow].isPressed) v.x -= 1f;
                if (kb[Key.UpArrow].isPressed) v.z += 1f;
                if (kb[Key.DownArrow].isPressed) v.z -= 1f;
                if (kb[Key.R].isPressed) v.y += 1f;
                if (kb[Key.F].isPressed) v.y -= 1f;
                if (v != Vector3.zero)
                    SetTarget(_pointer + v * (keyboardSpeed * Time.unscaledDeltaTime));
            }
            UpdatePointerVisual();
        }

        UpdateColors();
    }

    // ===================== Falcon =====================

    /// Llamado por FalconCartesianController cada frame con datos mientras la mira
    /// está activa. handleRobotMm = posición del mango respecto de su centro, ya
    /// convertida al marco del robot (mm). pressed = hay algún botón del Falcon
    /// pulsado: solo entonces la mira sigue el movimiento del mango (relativo al
    /// punto donde se pulsó), así se puede recorrer toda la mesa soltando y
    /// recolocando la mano.
    public void FeedFalcon(Vector3 handleRobotMm, bool pressed)
    {
        _lastFalconTime = Time.unscaledTime;
        ContactActive = false;
        ContactDepthM = 0f;
        if (!pressed) { _wasPressed = false; return; }
        if (!_wasPressed)
        {
            _wasPressed = true;
            _anchorHandle = handleRobotMm;
            _anchorPointer = _pointer;
        }
        Vector3 d = handleRobotMm - _anchorHandle;
        Vector3 unity = new Vector3(-d.x, d.z, -d.y) * (0.001f * gain);
        SetTarget(_anchorPointer + unity);
    }

    // ===================== Mira + colisión =====================

    // Objetivo sin restricciones (donde estaría la mira si no hubiera figuras); la
    // mira real va hacia él sin atravesar nada. Lo que se mete el objetivo en una
    // figura es lo que empuja la mano (fuerza).
    void SetTarget(Vector3 target)
    {
        _target = Vector3.Max(boxMin, Vector3.Min(boxMax, target));
        Vector3 aim = ApplyMagnet(_target);

        // Subpasos de <= 1 cm, acumulando la posición resuelta (resbala y no atraviesa).
        Vector3 p = _pointer;
        float dist = Vector3.Distance(p, aim);
        int steps = Mathf.Max(1, Mathf.CeilToInt(dist / 0.01f));
        Vector3 step = (aim - p) / steps;
        bool hit = false;
        Vector3 n = Vector3.up;
        for (int i = 0; i < steps; i++)
        {
            _resHit = false;
            p = Resolve(p + step);
            if (_resHit) { hit = true; n = _resN; }
        }
        _pointer = Vector3.Max(boxMin, Vector3.Min(boxMax, p));
        if (hit)
        {
            ContactActive = true;
            ContactNormalUnity = n;
            ContactDepthM = Mathf.Max(0f, -Vector3.Dot(_target - _pointer, n));
        }
    }

    // Imán: acerca el punto al que apunta la mano hacia la superficie de la figura (o la
    // esfera) más cercana. Depende solo de dónde está el punto apuntado, no de la mira
    // real, así que no atrapa: al alejar la mano más allá del alcance deja de atraer.
    Vector3 ApplyMagnet(Vector3 t)
    {
        if (!magnetEnabled || magnetStrength <= 0f) return t;
        float best = magnetRange;
        Vector3 q = t;
        bool found = false;
        foreach (var s in _shapes)
        {
            float d = Sdf(s, t) - pointerMargin;
            if (d <= 0f || d >= best) continue;
            best = d; found = true;
            q = t - Gradient(s, t) * d;
        }
        var sph = HapticSphereObstacle.Instance;
        if (sph != null)
        {
            float d = sph.SignedDistance(t) - pointerMargin;
            if (d > 0f && d < best)
            {
                best = d; found = true;
                Vector3 n = (t - sph.transform.position).normalized;
                q = t - n * d;
            }
        }
        if (!found) return t;
        float f = 1f - best / magnetRange;
        return Vector3.Lerp(t, q, magnetStrength * f);
    }

    Vector3 Resolve(Vector3 p)
    {
        for (int it = 0; it < 3; it++)
        {
            bool any = false;
            foreach (var s in AllSolids())
            {
                float d = Sdf(s, p);
                if (d >= pointerMargin) continue;
                Vector3 n = Gradient(s, p);
                p += n * (pointerMargin - d);
                s.hitUntil = Time.unscaledTime + 0.15f;
                _resN = n; _resHit = true;
                any = true;
            }
            var sph = HapticSphereObstacle.Instance;
            if (sph != null)
            {
                float d = sph.SignedDistance(p);
                if (d < pointerMargin)
                {
                    Vector3 n = (p - sph.transform.position).normalized;
                    if (n == Vector3.zero) n = Vector3.up;
                    p += n * (pointerMargin - d);
                    sph.MarkContact();
                    _resN = n; _resHit = true;
                    any = true;
                }
            }
            if (!any) break;
        }
        return p;
    }

    IEnumerable<Shape> AllSolids()
    {
        foreach (var s in _shapes) yield return s;
    }

    Vector3 Gradient(Shape s, Vector3 p)
    {
        const float e = 0.002f;
        Vector3 g = new Vector3(
            Sdf(s, p + new Vector3(e, 0, 0)) - Sdf(s, p - new Vector3(e, 0, 0)),
            Sdf(s, p + new Vector3(0, e, 0)) - Sdf(s, p - new Vector3(0, e, 0)),
            Sdf(s, p + new Vector3(0, 0, e)) - Sdf(s, p - new Vector3(0, 0, e)));
        return g.sqrMagnitude > 1e-12f ? g.normalized : Vector3.up;
    }

    // Distancia con signo (aprox. fuera de aristas, exacta dentro) en coordenadas del mundo.
    float Sdf(Shape s, Vector3 world)
    {
        Vector3 q = s.go.transform.InverseTransformPoint(world);
        switch (s.kind)
        {
            case Kind.Cube:
            {
                Vector3 d = new Vector3(Mathf.Abs(q.x) - s.a, Mathf.Abs(q.y) - s.a, Mathf.Abs(q.z) - s.a);
                float outside = Vector3.Max(d, Vector3.zero).magnitude;
                float inside = Mathf.Min(Mathf.Max(d.x, Mathf.Max(d.y, d.z)), 0f);
                return outside + inside;
            }
            case Kind.Cylinder:
            {
                float dx = Mathf.Sqrt(q.x * q.x + q.z * q.z) - s.a;
                float dy = Mathf.Abs(q.y) - s.h;
                float outside = Mathf.Sqrt(Mathf.Max(dx, 0f) * Mathf.Max(dx, 0f) + Mathf.Max(dy, 0f) * Mathf.Max(dy, 0f));
                return outside + Mathf.Min(Mathf.Max(dx, dy), 0f);
            }
            case Kind.Cone:
            {
                float rho = Mathf.Sqrt(q.x * q.x + q.z * q.z);
                float L = Mathf.Sqrt(s.h * s.h + s.a * s.a);
                float lat = (rho * s.h + (q.y - s.h * 0.5f) * s.a) / L;
                float bas = -s.h * 0.5f - q.y;
                return Mathf.Max(lat, bas);
            }
            default: // Pyramid
            {
                float L = Mathf.Sqrt(s.h * s.h + s.a * s.a);
                float lx = (Mathf.Abs(q.x) * s.h + (q.y - s.h * 0.5f) * s.a) / L;
                float lz = (Mathf.Abs(q.z) * s.h + (q.y - s.h * 0.5f) * s.a) / L;
                float bas = -s.h * 0.5f - q.y;
                return Mathf.Max(Mathf.Max(lx, lz), bas);
            }
        }
    }

    // ===================== Robot / modo =====================

    public void SetPointerMode(bool on)
    {
        if (on == PointerMode) return;
        if (!on && alwaysPointer && RobotMode.IsSimulation) return; // sin robot en esta escena
        PointerMode = on;
        Debug.Log("[PRUEBA] " + (on ? "Robot quitado: modo mira." : "Robot de vuelta."));
        if (on)
        {
            HideRobot();
            _pointer = pointerCenter;
            _target = _pointer;
            _wasPressed = false;
            // Centrado del mango solo con las manos quietas (sin botón): al pulsar el
            // mango queda libre para sentir la fuerza de contacto sin pelear con el resorte.
            if (_falcon != null)
            {
                _prevHold = _falcon.holdHandleCenter; _prevOnlyIdle = _falcon.holdOnlyWhenIdle;
                _falcon.holdHandleCenter = true; _falcon.holdOnlyWhenIdle = true;
            }
        }
        else
        {
            RestoreRobot();
            if (_falcon != null) { _falcon.holdHandleCenter = _prevHold; _falcon.holdOnlyWhenIdle = _prevOnlyIdle; }
        }
        foreach (var s in _shapes) s.go.SetActive(on);
        if (_pointerRoot != null) _pointerRoot.SetActive(on);
        if (_guideRoot != null) _guideRoot.SetActive(on);
        RefreshPanel();
    }

    void HideRobot(bool append = false)
    {
        if (!append) _hiddenRenderers.Clear();
        if (_robotRoot == null) return;
        foreach (var r in _robotRoot.GetComponentsInChildren<Renderer>(true))
        {
            if (!r.enabled) continue;
            r.enabled = false;
            _hiddenRenderers.Add(r);
        }
    }

    void RestoreRobot()
    {
        foreach (var r in _hiddenRenderers) if (r != null) r.enabled = true;
        _hiddenRenderers.Clear();
    }

    // ===================== Figuras =====================

    public void AddShape(Kind kind)
    {
        if (!PointerMode) return;
        Shape s;
        switch (kind)
        {
            case Kind.Cube: s = MakeShape(kind, 0.10f, 0f, FillColor, LineColor, false); break;
            case Kind.Pyramid: s = MakeShape(kind, 0.12f, 0.24f, FillColor, LineColor, false); break;
            case Kind.Cylinder: s = MakeShape(kind, 0.09f, 0.12f, FillColor, LineColor, false); break;
            default: s = MakeShape(kind, 0.11f, 0.24f, FillColor, LineColor, false); break;
        }
        s.go.transform.SetParent(transform, false);
        s.go.transform.position = FreeSpot();
        _shapes.Add(s);
    }

    public void ClearShapes()
    {
        foreach (var s in _shapes) if (s.go != null) Destroy(s.go);
        _shapes.Clear();
    }

    // Reparte las figuras por toda la mesa: de una rejilla de candidatos (X -0.20..0.18,
    // Z -0.55..0.70) elige la más alejada de las demás figuras, de la esfera y de la mira.
    Vector3 FreeSpot()
    {
        var sph = HapticSphereObstacle.Instance;
        Vector3 best = new Vector3(0f, spawnHeight, 0f);
        float bestScore = -1f;
        for (int zi = 0; zi < 11; zi++)
        for (int xi = 0; xi < 5; xi++)
        {
            Vector3 c = new Vector3(-0.20f + xi * 0.095f, 0f, -0.55f + zi * 0.125f);
            float score = Flat(c, _pointer);
            if (sph != null) score = Mathf.Min(score, Flat(c, sph.transform.position) - 0.04f);
            foreach (var o in _shapes) score = Mathf.Min(score, Flat(c, o.go.transform.position));
            score += Random.Range(0f, 0.02f); // desempata sin que siempre salga el mismo orden
            if (score > bestScore) { bestScore = score; best = c; }
        }
        best.x += Random.Range(-0.015f, 0.015f);
        best.z += Random.Range(-0.015f, 0.015f);
        best.y = spawnHeight + Random.Range(-0.08f, 0.08f);
        return best;
    }

    static float Flat(Vector3 a, Vector3 b)
    {
        float dx = a.x - b.x, dz = a.z - b.z;
        return Mathf.Sqrt(dx * dx + dz * dz);
    }

    Shape MakeShape(Kind kind, float a, float h, Color fillCol, Color lineCol, bool pad)
    {
        var s = new Shape { kind = kind, a = a, h = h, isPad = pad, fillCol = fillCol, lineCol = lineCol };
        s.go = new GameObject(kind + "_figura");
        var mf = s.go.AddComponent<MeshFilter>();
        var mr = s.go.AddComponent<MeshRenderer>();
        mr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        mr.receiveShadows = false;
        s.fill = new Material(Shader.Find("Sprites/Default")) { renderQueue = 3000 };
        mr.sharedMaterial = s.fill;

        var verts = new List<Vector3>();
        var tris = new List<int>();
        var edges = new List<Vector3[]>(); // polilíneas del contorno
        switch (kind)
        {
            case Kind.Cube: BuildCube(a, verts, tris, edges); break;
            case Kind.Pyramid: BuildPyramid(a, h, verts, tris, edges); break;
            case Kind.Cylinder: BuildCylinder(a, h, verts, tris, edges); break;
            default: BuildCone(a, h, verts, tris, edges); break;
        }
        var mesh = new Mesh { name = kind + "Mesh" };
        mesh.SetVertices(verts);
        mesh.SetTriangles(tris, 0);
        mesh.RecalculateBounds();
        mf.sharedMesh = mesh;

        var lrs = new List<LineRenderer>();
        foreach (var e in edges)
        {
            var lgo = new GameObject("contorno");
            lgo.transform.SetParent(s.go.transform, false);
            var lr = lgo.AddComponent<LineRenderer>();
            lr.useWorldSpace = false;
            lr.sharedMaterial = _lineMat;
            lr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            lr.receiveShadows = false;
            lr.positionCount = e.Length;
            lr.SetPositions(e);
            lrs.Add(lr);
        }
        s.lines = lrs.ToArray();
        Paint(s, false);
        return s;
    }

    static void Quad(List<int> t, int a, int b, int c, int d)
    {
        t.Add(a); t.Add(b); t.Add(c);
        t.Add(a); t.Add(c); t.Add(d);
    }

    static void BuildCube(float a, List<Vector3> v, List<int> t, List<Vector3[]> e)
    {
        for (int i = 0; i < 8; i++)
            v.Add(new Vector3((i & 1) == 0 ? -a : a, (i & 2) == 0 ? -a : a, (i & 4) == 0 ? -a : a));
        Quad(t, 0, 1, 3, 2); Quad(t, 4, 6, 7, 5); // z-, z+
        Quad(t, 0, 2, 6, 4); Quad(t, 1, 5, 7, 3); // x-, x+
        Quad(t, 0, 4, 5, 1); Quad(t, 2, 3, 7, 6); // y-, y+
        e.Add(new[] { v[0], v[1], v[3], v[2], v[0] });
        e.Add(new[] { v[4], v[5], v[7], v[6], v[4] });
        e.Add(new[] { v[0], v[4] }); e.Add(new[] { v[1], v[5] });
        e.Add(new[] { v[2], v[6] }); e.Add(new[] { v[3], v[7] });
    }

    static void BuildPyramid(float b, float h, List<Vector3> v, List<int> t, List<Vector3[]> e)
    {
        float y0 = -h * 0.5f, y1 = h * 0.5f;
        v.Add(new Vector3(-b, y0, -b)); v.Add(new Vector3(b, y0, -b));
        v.Add(new Vector3(b, y0, b)); v.Add(new Vector3(-b, y0, b));
        v.Add(new Vector3(0, y1, 0));
        Quad(t, 0, 1, 2, 3);
        for (int i = 0; i < 4; i++) { t.Add(i); t.Add((i + 1) % 4); t.Add(4); }
        e.Add(new[] { v[0], v[1], v[2], v[3], v[0] });
        for (int i = 0; i < 4; i++) e.Add(new[] { v[i], v[4] });
    }

    static Vector3[] Circle(float r, float y, int n)
    {
        var c = new Vector3[n + 1];
        for (int i = 0; i <= n; i++)
        {
            float ang = i * Mathf.PI * 2f / n;
            c[i] = new Vector3(Mathf.Cos(ang) * r, y, Mathf.Sin(ang) * r);
        }
        return c;
    }

    static void BuildCylinder(float r, float hh, List<Vector3> v, List<int> t, List<Vector3[]> e)
    {
        const int n = 32;
        for (int i = 0; i < n; i++)
        {
            float ang = i * Mathf.PI * 2f / n;
            v.Add(new Vector3(Mathf.Cos(ang) * r, -hh, Mathf.Sin(ang) * r));
            v.Add(new Vector3(Mathf.Cos(ang) * r, hh, Mathf.Sin(ang) * r));
        }
        int cb = v.Count; v.Add(new Vector3(0, -hh, 0));
        int ct = v.Count; v.Add(new Vector3(0, hh, 0));
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            Quad(t, i * 2, j * 2, j * 2 + 1, i * 2 + 1);
            t.Add(cb); t.Add(j * 2); t.Add(i * 2);
            t.Add(ct); t.Add(i * 2 + 1); t.Add(j * 2 + 1);
        }
        e.Add(Circle(r, -hh, n)); e.Add(Circle(r, hh, n));
        for (int i = 0; i < 4; i++)
        {
            float ang = i * Mathf.PI * 0.5f;
            e.Add(new[] { new Vector3(Mathf.Cos(ang) * r, -hh, Mathf.Sin(ang) * r), new Vector3(Mathf.Cos(ang) * r, hh, Mathf.Sin(ang) * r) });
        }
    }

    static void BuildCone(float r, float h, List<Vector3> v, List<int> t, List<Vector3[]> e)
    {
        const int n = 32;
        float y0 = -h * 0.5f, y1 = h * 0.5f;
        for (int i = 0; i < n; i++)
        {
            float ang = i * Mathf.PI * 2f / n;
            v.Add(new Vector3(Mathf.Cos(ang) * r, y0, Mathf.Sin(ang) * r));
        }
        int apex = v.Count; v.Add(new Vector3(0, y1, 0));
        int cb = v.Count; v.Add(new Vector3(0, y0, 0));
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            t.Add(i); t.Add(j); t.Add(apex);
            t.Add(cb); t.Add(j); t.Add(i);
        }
        e.Add(Circle(r, y0, n));
        for (int i = 0; i < 4; i++)
        {
            float ang = i * Mathf.PI * 0.5f;
            e.Add(new[] { new Vector3(Mathf.Cos(ang) * r, y0, Mathf.Sin(ang) * r), new Vector3(0, y1, 0) });
        }
    }

    // ===================== Colores =====================

    void UpdateColors()
    {
        foreach (var s in _shapes) Paint(s, Time.unscaledTime < s.hitUntil, s.near);
    }

    void Paint(Shape s, bool hit, bool near = false)
    {
        Color fc = hit ? HitFill : (near ? NearFill : s.fillCol);
        Color lc = hit ? HitLine : (near ? NearLine : s.lineCol);
        // Sprites/Default usa alfa premultiplicado.
        s.fill.color = new Color(fc.r * fc.a, fc.g * fc.a, fc.b * fc.a, fc.a);
        foreach (var l in s.lines)
        {
            if (l == null) continue;
            l.startColor = lc; l.endColor = lc; l.widthMultiplier = LineW;
        }
    }

    // ===================== Mira (visual) =====================

    // Cursor 3D pensado para ubicar bien la posición: una bola maciza con tres ejes
    // (rojo X, verde altura, azul Z), una "sombra" en la mesa (cruz + anillo), una
    // varilla vertical hasta la mesa y una rejilla tenue a la altura de la bola, que
    // deja ver de un vistazo si una figura queda por encima o por debajo.
    void BuildPointer()
    {
        _pointerRoot = new GameObject("Cursor");
        _pointerRoot.transform.SetParent(transform, false);

        var ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        var bc = ball.GetComponent<Collider>(); if (bc != null) Destroy(bc);
        ball.name = "bola";
        ball.transform.SetParent(_pointerRoot.transform, false);
        ball.transform.localScale = Vector3.one * (BallRadius * 2f);
        var br = ball.GetComponent<MeshRenderer>();
        br.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        br.receiveShadows = false;
        _ballMat = new Material(Shader.Find("Sprites/Default")) { color = Color.white, renderQueue = 3500 };
        br.sharedMaterial = _ballMat;

        float a = AxisLen;
        var lines = new List<LineRenderer>();
        lines.Add(MakeLine(_pointerRoot.transform, new[] { new Vector3(-a, 0, 0), new Vector3(a, 0, 0) }, false, _reticleMat));
        lines.Add(MakeLine(_pointerRoot.transform, new[] { new Vector3(0, -a, 0), new Vector3(0, a, 0) }, false, _reticleMat));
        lines.Add(MakeLine(_pointerRoot.transform, new[] { new Vector3(0, 0, -a), new Vector3(0, 0, a) }, false, _reticleMat));
        _axes = lines.ToArray();
        _axes[0].startColor = _axes[0].endColor = new Color(1f, 0.35f, 0.35f, 1f);
        _axes[1].startColor = _axes[1].endColor = new Color(0.4f, 1f, 0.4f, 1f);
        _axes[2].startColor = _axes[2].endColor = new Color(0.45f, 0.65f, 1f, 1f);

        // Guías: se colocan en la posición de la bola cada frame.
        _guideRoot = new GameObject("Guias");
        _guideRoot.transform.SetParent(transform, false);
        _guide = MakeLine(_guideRoot.transform, new[] { Vector3.zero, Vector3.down }, false, _reticleMat);
        _guideRing = MakeLine(_guideRoot.transform, Circle3D(0.03f, 24), true, _reticleMat);
        _shadowCross = new[]
        {
            MakeLine(_guideRoot.transform, new[] { new Vector3(-0.07f, 0, 0), new Vector3(0.07f, 0, 0) }, false, _reticleMat),
            MakeLine(_guideRoot.transform, new[] { new Vector3(0, 0, -0.07f), new Vector3(0, 0, 0.07f) }, false, _reticleMat),
        };
        var grid = new List<LineRenderer>();
        const float h = 0.20f; const int cells = 4;
        for (int k = 0; k <= cells; k++)
        {
            float t = -h + 2f * h * k / cells;
            grid.Add(MakeLine(_guideRoot.transform, new[] { new Vector3(-h, 0, t), new Vector3(h, 0, t) }, false, _reticleMat));
            grid.Add(MakeLine(_guideRoot.transform, new[] { new Vector3(t, 0, -h), new Vector3(t, 0, h) }, false, _reticleMat));
        }
        _gridLines = grid.ToArray();
    }

    static Vector3[] Circle2D(float r, int n)
    {
        var c = new Vector3[n];
        for (int i = 0; i < n; i++) { float a = i * Mathf.PI * 2f / n; c[i] = new Vector3(Mathf.Cos(a) * r, Mathf.Sin(a) * r, 0); }
        return c;
    }

    static Vector3[] Circle3D(float r, int n)
    {
        var c = new Vector3[n];
        for (int i = 0; i < n; i++) { float a = i * Mathf.PI * 2f / n; c[i] = new Vector3(Mathf.Cos(a) * r, 0, Mathf.Sin(a) * r); }
        return c;
    }

    LineRenderer MakeLine(Transform parent, Vector3[] pts, bool loop, Material mat)
    {
        var go = new GameObject("linea");
        go.transform.SetParent(parent, false);
        var lr = go.AddComponent<LineRenderer>();
        lr.useWorldSpace = false;
        lr.loop = loop;
        lr.sharedMaterial = mat;
        lr.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        lr.receiveShadows = false;
        lr.positionCount = pts.Length;
        lr.SetPositions(pts);
        return lr;
    }

    Camera GetCam()
    {
        if (Camera.main != null) return Camera.main;
        var all = Camera.allCameras;
        return all.Length > 0 ? all[0] : null;
    }

    void UpdatePointerVisual()
    {
        if (_pointerRoot == null) return;
        _pointerRoot.transform.position = _pointer;

        bool hit = false;
        foreach (var s in AllSolids()) if (Time.unscaledTime < s.hitUntil) { hit = true; break; }
        var sph = HapticSphereObstacle.Instance;
        if (sph != null && sph.InContact) hit = true;
        Color c = hit ? new Color(0.35f, 1f, 0.5f, 1f) : new Color(1f, 1f, 1f, 1f);
        _ballMat.color = c;

        // Ancho de línea proporcional a la distancia para que se vea igual de cerca y lejos.
        float k = 1f;
        var cam = GetCam();
        if (cam != null) k = Mathf.Max(0.4f, Vector3.Distance(cam.transform.position, _pointer) / 2.5f);
        foreach (var l in _axes) l.widthMultiplier = 0.004f * k;

        // Guías: varilla a la mesa, sombra en la mesa y rejilla a la altura de la bola.
        _guideRoot.transform.position = _pointer;
        float drop = tableY - _pointer.y;
        _guide.SetPosition(0, new Vector3(0, -BallRadius, 0));
        _guide.SetPosition(1, new Vector3(0, drop, 0));
        Color gc = hit ? new Color(0.35f, 1f, 0.5f, 1f) : new Color(1f, 1f, 1f, 1f);
        SetLine(_guide, gc, 0.6f, 0.0025f * k);
        _guideRing.transform.localPosition = new Vector3(0, drop, 0);
        SetLine(_guideRing, gc, 0.8f, 0.003f * k);
        foreach (var l in _shadowCross) { l.transform.localPosition = new Vector3(0, drop, 0); SetLine(l, gc, 0.8f, 0.003f * k); }
        foreach (var l in _gridLines) SetLine(l, new Color(0.8f, 0.9f, 1f, 1f), 0.28f, 0.0018f * k);

        // Figura "cercana": su contorno se pone amarillo para saber a cuál se acerca la mira.
        foreach (var s in _shapes) s.near = Sdf(s, _pointer) < NearDistance;
    }

    static void SetLine(LineRenderer l, Color c, float alpha, float width)
    {
        // Sprites/Default mezcla con alfa premultiplicado.
        Color pc = new Color(c.r * alpha, c.g * alpha, c.b * alpha, alpha);
        l.startColor = pc; l.endColor = pc; l.widthMultiplier = width;
    }

    // ===================== Interfaz (lista de figuras) =====================

    void BuildUi()
    {
        _uiRoot = new GameObject("Playground_UI");
        _uiRoot.transform.SetParent(transform, false);
        var canvas = _uiRoot.AddComponent<Canvas>();
        canvas.renderMode = RenderMode.ScreenSpaceOverlay;
        canvas.sortingOrder = 20;
        var scaler = _uiRoot.AddComponent<CanvasScaler>();
        scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
        scaler.referenceResolution = new Vector2(1920, 1080);
        scaler.matchWidthOrHeight = 0.5f;
        _uiRoot.AddComponent<GraphicRaycaster>();

        var panel = new GameObject("Panel", typeof(RectTransform), typeof(Image), typeof(VerticalLayoutGroup), typeof(Outline));
        panel.transform.SetParent(_uiRoot.transform, false);
        var prt = (RectTransform)panel.transform;
        // Lado derecho, justo a la izquierda de la columna derecha de la interfaz.
        prt.anchorMin = prt.anchorMax = new Vector2(1, 1);
        prt.pivot = new Vector2(1, 1);
        prt.anchoredPosition = new Vector2(-335, -150);
        prt.sizeDelta = new Vector2(250, 0);
        panel.GetComponent<Image>().color = new Color(0.05f, 0.07f, 0.11f, 0.88f);
        var ol = panel.GetComponent<Outline>();
        ol.effectColor = new Color(0.25f, 0.65f, 1f, 0.4f);
        ol.effectDistance = new Vector2(1, -1);
        var vg = panel.GetComponent<VerticalLayoutGroup>();
        vg.padding = new RectOffset(12, 12, 10, 10);
        vg.spacing = 5;
        vg.childControlWidth = true; vg.childControlHeight = true;
        vg.childForceExpandWidth = true; vg.childForceExpandHeight = false;
        var fit = panel.AddComponent<ContentSizeFitter>();
        fit.verticalFit = ContentSizeFitter.FitMode.PreferredSize;

        AddLabel(panel.transform, "PRUEBA HÁPTICA", 20, new Color(0.35f, 0.70f, 1f, 1f), 28);
        _robotBtnText = AddButton(panel.transform, "QUITAR ROBOT", () => SetPointerMode(!PointerMode), new Color(1f, 0.5f, 0f, 1f));
        if (alwaysPointer) _robotBtnText.transform.parent.gameObject.SetActive(false); // sin robot: no hay botón

        // Figuras: solo con el robot quitado (modo mira).
        _figuresGroup = new GameObject("Figuras", typeof(RectTransform), typeof(VerticalLayoutGroup));
        _figuresGroup.transform.SetParent(panel.transform, false);
        var gv = _figuresGroup.GetComponent<VerticalLayoutGroup>();
        gv.spacing = 5;
        gv.childControlWidth = true; gv.childControlHeight = true;
        gv.childForceExpandWidth = true; gv.childForceExpandHeight = false;
        var gp = _figuresGroup.transform;
        AddLabel(gp, "FIGURAS", 20, new Color(0.35f, 0.70f, 1f, 1f), 28);
        AddButton(gp, "CUBO", () => AddShape(Kind.Cube));
        AddButton(gp, "PIRÁMIDE", () => AddShape(Kind.Pyramid));
        AddButton(gp, "CILINDRO", () => AddShape(Kind.Cylinder));
        AddButton(gp, "CONO", () => AddShape(Kind.Cone));
        AddButton(gp, "BORRAR TODAS", ClearShapes, new Color(1f, 0.5f, 0f, 1f));
        _precBtnText = AddButton(gp, "PRECISIÓN: NORMAL", () => { fine = !fine; gain = fine ? fineGain : normalGain; RefreshPanel(); }, new Color(0.25f, 0.65f, 1f, 1f));
        _magnetBtnText = AddButton(gp, "IMÁN: SÍ", () => { magnetEnabled = !magnetEnabled; RefreshPanel(); }, new Color(1f, 0.85f, 0.25f, 1f));
        _forceBtnText = AddButton(gp, "FUERZA: SÍ", () => { forceEnabled = !forceEnabled; RefreshPanel(); }, new Color(0f, 0.83f, 0.5f, 1f));
        RefreshPanel();
    }

    static Font UiFont() { return Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf"); }

    Text AddLabel(Transform parent, string text, int size, Color col, float height)
    {
        var go = new GameObject("Titulo", typeof(RectTransform), typeof(Text), typeof(LayoutElement));
        go.transform.SetParent(parent, false);
        var t = go.GetComponent<Text>();
        t.font = UiFont(); t.text = text; t.fontSize = size; t.color = col;
        t.fontStyle = FontStyle.Bold; t.alignment = TextAnchor.MiddleCenter;
        go.GetComponent<LayoutElement>().preferredHeight = height;
        return t;
    }

    Text AddButton(Transform parent, string text, UnityEngine.Events.UnityAction onClick, Color? accent = null)
    {
        Color a = accent ?? new Color(0.25f, 0.65f, 1f, 1f);
        var go = new GameObject("Btn_" + text, typeof(RectTransform), typeof(Image), typeof(Button), typeof(Outline), typeof(LayoutElement));
        go.transform.SetParent(parent, false);
        go.GetComponent<LayoutElement>().preferredHeight = 36;
        var img = go.GetComponent<Image>();
        img.color = new Color(a.r, a.g, a.b, 0.15f);
        var ol = go.GetComponent<Outline>();
        ol.effectColor = new Color(a.r, a.g, a.b, 0.45f);
        ol.effectDistance = new Vector2(1, -1);
        var btn = go.GetComponent<Button>();
        var cb = btn.colors;
        cb.normalColor = Color.white;
        cb.highlightedColor = new Color(1.4f, 1.4f, 1.4f, 1f);
        cb.pressedColor = new Color(0.7f, 0.7f, 0.7f, 1f);
        btn.colors = cb;
        btn.targetGraphic = img;
        btn.onClick.AddListener(onClick);

        var tgo = new GameObject("Label", typeof(RectTransform), typeof(Text));
        tgo.transform.SetParent(go.transform, false);
        var rt = (RectTransform)tgo.transform;
        rt.anchorMin = Vector2.zero; rt.anchorMax = Vector2.one;
        rt.offsetMin = rt.offsetMax = Vector2.zero;
        var t = tgo.GetComponent<Text>();
        t.font = UiFont(); t.text = text; t.fontSize = 20; t.color = a;
        t.resizeTextForBestFit = true; t.resizeTextMinSize = 12; t.resizeTextMaxSize = 20;
        t.fontStyle = FontStyle.Bold; t.alignment = TextAnchor.MiddleCenter;
        t.raycastTarget = false;
        return t;
    }

    void RefreshPanel()
    {
        if (_robotBtnText != null) _robotBtnText.text = PointerMode ? "PONER ROBOT" : "QUITAR ROBOT";
        if (_figuresGroup != null) _figuresGroup.SetActive(PointerMode);
        if (_precBtnText != null) _precBtnText.text = fine ? "PRECISIÓN: FINA" : "PRECISIÓN: NORMAL";
        if (_magnetBtnText != null) _magnetBtnText.text = magnetEnabled ? "IMÁN: SÍ" : "IMÁN: NO";
        if (_forceBtnText != null) _forceBtnText.text = forceEnabled ? "FUERZA: SÍ" : "FUERZA: NO";
    }
}
