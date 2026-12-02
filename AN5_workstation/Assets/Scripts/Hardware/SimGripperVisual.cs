using System.Collections.Generic;
using UnityEngine;

/// Animación visual de la pinza en el modelo 3D del AN5 (colgado de tool_Link).
///
/// Sigue el estado lógico de HitbotGripperController (IsClosed): el mismo que
/// cambia el botón MINUS del Falcon (o F9), tanto en Simulación como en Ejec.
/// Real (allí además se resincroniza con el estado real de la pinza).
///
/// El FBX trae los dos dedos fundidos en una sola malla (Mesh_1) con un hueco
/// entre ellos a lo largo del eje Z local de "gripper". Al arrancar se parte
/// esa malla en dos dedos (por el centroide de cada triángulo) y cada uno se
/// desliza en Z. Requiere Read/Write activado en gripper.fbx.
///
/// Se crea sola al cargar la escena (como HitbotGripperController); no hay que
/// tocar la escena.
public class SimGripperVisual : MonoBehaviour
{
    [Header("Modelo")]
    [Tooltip("Nombre de la malla del FBX que contiene los dos dedos.")]
    public string jawsMeshName = "Mesh_1";

    [Tooltip("Z (espacio local de 'gripper', m) que separa un dedo del otro. " +
             "Vacío = se calcula como el punto medio de la malla.")]
    public bool autoSplitPlane = true;
    public float splitZ = 0.022f;

    [Header("Movimiento")]
    [Tooltip("Cuánto se desplaza CADA dedo hacia el centro al cerrar (m, espacio local de 'gripper'). " +
             "EFG-8: carrera total 8 mm = 4 mm por dedo.")]
    public float travelPerJaw = 0.004f;

    [Tooltip("Segundos que tarda en pasar de abierta a cerrada.")]
    [Min(0.01f)]
    public float travelTime = 0.35f;

    [Tooltip("El modelo 3D está en posición ABIERTA. Desmarcar si viene cerrado.")]
    public bool modelIsOpen = true;

    Transform _jawLow;   // dedo con z menor
    Transform _jawHigh;  // dedo con z mayor
    Vector3 _lowBase, _highBase;
    float _closeFactor;  // 0 = abierta, 1 = cerrada
    bool _ready;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Bootstrap()
    {
        if (FindAnyObjectByType<SimGripperVisual>(FindObjectsInactive.Include) != null) return;
        // El modelo cuelga de tool_Link y se llama "gripper".
        foreach (var t in FindObjectsByType<Transform>(FindObjectsInactive.Include, FindObjectsSortMode.None))
        {
            if (t.name == "gripper" && t.parent != null && t.parent.name == "tool_Link")
            {
                t.gameObject.AddComponent<SimGripperVisual>();
                return;
            }
        }
    }

    void Start()
    {
        _ready = BuildJaws();
        if (!_ready) enabled = false;
    }

    void Update()
    {
        var gc = HitbotGripperController.Instance;
        bool? closed = gc != null ? gc.IsClosed : null;
        // Estado aún desconocido (nadie ha pulsado ni se ha leído): se deja como está el modelo.
        if (!closed.HasValue) return;

        float target = closed.Value ? 1f : 0f;
        if (!modelIsOpen) target = 1f - target; // modelo "cerrado" de fábrica: 1 = posición de fábrica
        _closeFactor = Mathf.MoveTowards(_closeFactor, target, Time.unscaledDeltaTime / travelTime);
        Apply();
    }

    void Apply()
    {
        // Cada dedo avanza hacia el otro. Si el modelo viene cerrado, el factor
        // se invierte (los dedos se separan desde su posición de fábrica).
        float d = travelPerJaw * (modelIsOpen ? _closeFactor : -_closeFactor);
        _jawLow.localPosition = _lowBase + new Vector3(0f, 0f, +d);
        _jawHigh.localPosition = _highBase + new Vector3(0f, 0f, -d);
    }

    bool BuildJaws()
    {
        var src = transform.Find(jawsMeshName);
        if (src == null)
        {
            Debug.LogWarning("[PINZA 3D] No se encontró '" + jawsMeshName + "' bajo " + name + ".");
            return false;
        }
        var mf = src.GetComponent<MeshFilter>();
        var mr = src.GetComponent<MeshRenderer>();
        if (mf == null || mf.sharedMesh == null || mr == null) return false;
        var mesh = mf.sharedMesh;
        if (!mesh.isReadable)
        {
            Debug.LogWarning("[PINZA 3D] La malla '" + mesh.name + "' no es legible: activa Read/Write en " +
                             "AN5_URDF/gripper.fbx (Model > Read/Write) para animar los dedos.");
            return false;
        }

        var verts = mesh.vertices;
        var norms = mesh.normals;
        var uvs = mesh.uv;
        var tris = mesh.triangles;

        // Espacio local de 'gripper' (el padre de src) para decidir de qué lado cae cada triángulo.
        Matrix4x4 toParent = src.localToWorldMatrix;
        toParent = transform.worldToLocalMatrix * toParent;

        float zMin = float.MaxValue, zMax = float.MinValue;
        var zOf = new float[verts.Length];
        for (int i = 0; i < verts.Length; i++)
        {
            float z = toParent.MultiplyPoint3x4(verts[i]).z;
            zOf[i] = z;
            if (z < zMin) zMin = z;
            if (z > zMax) zMax = z;
        }
        float plane = autoSplitPlane ? 0.5f * (zMin + zMax) : splitZ;

        var low = new List<int>();
        var high = new List<int>();
        for (int t = 0; t < tris.Length; t += 3)
        {
            float zc = (zOf[tris[t]] + zOf[tris[t + 1]] + zOf[tris[t + 2]]) / 3f;
            (zc < plane ? low : high).AddRange(new[] { tris[t], tris[t + 1], tris[t + 2] });
        }
        if (low.Count == 0 || high.Count == 0)
        {
            Debug.LogWarning("[PINZA 3D] La malla no se pudo separar en dos dedos (plano z=" + plane + ").");
            return false;
        }

        _jawLow = MakeJaw("dedo_A", src, mr, mesh, low, verts, norms, uvs);
        _jawHigh = MakeJaw("dedo_B", src, mr, mesh, high, verts, norms, uvs);
        _lowBase = _jawLow.localPosition;
        _highBase = _jawHigh.localPosition;
        mr.enabled = false; // la malla fundida original se oculta
        return true;
    }

    Transform MakeJaw(string jawName, Transform src, MeshRenderer srcRenderer, Mesh srcMesh,
                      List<int> srcTris, Vector3[] verts, Vector3[] norms, Vector2[] uvs)
    {
        // Compacta los vértices usados por este dedo.
        var remap = new Dictionary<int, int>();
        var v = new List<Vector3>();
        var n = new List<Vector3>();
        var u = new List<Vector2>();
        var idx = new int[srcTris.Count];
        for (int i = 0; i < srcTris.Count; i++)
        {
            int s = srcTris[i];
            if (!remap.TryGetValue(s, out int d))
            {
                d = v.Count;
                remap[s] = d;
                v.Add(verts[s]);
                if (norms.Length == verts.Length) n.Add(norms[s]);
                if (uvs.Length == verts.Length) u.Add(uvs[s]);
            }
            idx[i] = d;
        }
        var m = new Mesh { name = srcMesh.name + "_" + jawName };
        if (v.Count > 65535) m.indexFormat = UnityEngine.Rendering.IndexFormat.UInt32;
        m.SetVertices(v);
        if (n.Count == v.Count) m.SetNormals(n);
        if (u.Count == v.Count) m.SetUVs(0, u);
        m.SetTriangles(idx, 0);
        if (n.Count != v.Count) m.RecalculateNormals();
        m.RecalculateBounds();

        var go = new GameObject(jawName);
        go.layer = src.gameObject.layer;
        var t = go.transform;
        t.SetParent(src.parent, false);
        t.localPosition = src.localPosition;
        t.localRotation = src.localRotation;
        t.localScale = src.localScale;
        go.AddComponent<MeshFilter>().sharedMesh = m;
        var r = go.AddComponent<MeshRenderer>();
        r.sharedMaterials = srcRenderer.sharedMaterials;
        r.shadowCastingMode = srcRenderer.shadowCastingMode;
        r.receiveShadows = srcRenderer.receiveShadows;
        return t;
    }
}
