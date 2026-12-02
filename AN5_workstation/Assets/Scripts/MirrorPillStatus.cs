using UnityEngine;
using UnityEngine.UI;

/// Píldora del encabezado que muestra el estado del modo espejo (F8).
///   - Desactivado (Ejec. Real): naranja, "PRESIONAR F8".
///   - Activo: verde, "MODO ESPEJO ACTIVO".
///   - En Simulación el espejo no está disponible (F8 no hace nada): naranja,
///     "ESPEJO: SOLO EN REAL".
/// Va junto a Pill_ROS2 y Pill_ROBOT, con el mismo estilo.
public class MirrorPillStatus : MonoBehaviour
{
    [Header("Pill children (auto-resolved)")]
    public Image pillBackground;
    public Outline pillOutline;
    public Image dot;
    public Text label;

    static readonly Color GreenSolid = new Color(0.00f, 0.83f, 0.50f, 1.00f);
    static readonly Color GreenFaint = new Color(0.00f, 0.83f, 0.50f, 0.15f);
    static readonly Color GreenBorder = new Color(0.00f, 0.83f, 0.50f, 0.40f);

    static readonly Color OrangeSolid = new Color(1.00f, 0.50f, 0.00f, 1.00f);
    static readonly Color OrangeFaint = new Color(1.00f, 0.50f, 0.00f, 0.15f);
    static readonly Color OrangeBorder = new Color(1.00f, 0.50f, 0.00f, 0.40f);

    int _lastKey = -1;

    void Start()
    {
        if (pillBackground == null) pillBackground = GetComponent<Image>();
        if (pillOutline == null) pillOutline = GetComponent<Outline>();
        if (dot == null) dot = transform.Find("Dot")?.GetComponent<Image>();
        if (label == null) label = transform.Find("Label")?.GetComponent<Text>();
        Refresh(true);
    }

    void Update() { Refresh(false); }

    void Refresh(bool force)
    {
        bool mirror = RobotMode.IsMirror;
        bool sim = RobotMode.IsSimulation;
        int key = mirror ? 2 : (sim ? 1 : 0);
        if (!force && key == _lastKey) return;
        _lastKey = key;

        if (pillBackground != null) pillBackground.color = mirror ? GreenFaint : OrangeFaint;
        if (pillOutline != null) pillOutline.effectColor = mirror ? GreenBorder : OrangeBorder;
        if (dot != null) dot.color = mirror ? GreenSolid : OrangeSolid;
        if (label != null)
            label.text = mirror ? "MODO ESPEJO ACTIVO" : (sim ? "ESPEJO: SOLO EN REAL" : "PRESIONAR F8");
    }
}
