using UnityEngine;
using UnityEngine.UI;

/// Tarjeta "PINZA" del panel Trayectorias (junto a los sliders articulares).
///
/// - El botón alterna la pinza (HitbotGripperController.Toggle): en Simulación
///   mueve la pinza del modelo 3D (SimGripperVisual); en Ejec. Real además
///   envía la orden al robot.
/// - El texto muestra el estado de HitbotGripperController.IsClosed, que en
///   Ejec. Real se resincroniza con el estado real leído del controlador
///   (coil Modbus o nodo ROS 2), así que refleja la pinza física.
public class GripperPanelCard : MonoBehaviour
{
    public Button toggleButton;
    public Text buttonLabel;   // texto del botón: la acción que hará al pulsar
    public Text statusText;    // ABIERTA / CERRADA / ---
    public Text titleText;     // PINZA · SIM / PINZA · REAL
    public Outline cardOutline;

    static readonly Color Accent = new Color32(0x00, 0xD4, 0xAA, 0xFF);
    static readonly Color ClosedColor = new Color32(0xFF, 0xB0, 0x20, 0xFF);
    static readonly Color Idle = new Color32(0x25, 0x2B, 0x34, 0xFF);

    void OnEnable()
    {
        if (toggleButton != null) toggleButton.onClick.AddListener(OnClick);
        Refresh();
    }

    void OnDisable()
    {
        if (toggleButton != null) toggleButton.onClick.RemoveListener(OnClick);
    }

    void OnClick()
    {
        var gc = HitbotGripperController.Instance;
        if (gc == null) { Debug.LogWarning("[PINZA] No hay HitbotGripperController."); return; }
        gc.Toggle("panel Trayectorias");
    }

    void Update() { Refresh(); }

    void Refresh()
    {
        var gc = HitbotGripperController.Instance;
        bool? closed = gc != null ? gc.IsClosed : null;

        if (statusText != null)
        {
            statusText.text = !closed.HasValue ? "---" : (closed.Value ? "CERRADA" : "ABIERTA");
            statusText.color = closed == true ? ClosedColor : Accent;
        }
        if (buttonLabel != null)
            buttonLabel.text = closed == true ? "ABRIR" : "CERRAR";
        if (titleText != null)
            titleText.text = RobotMode.IsSimulation ? "PINZA · SIM" : "PINZA · REAL";
        if (cardOutline != null)
            cardOutline.effectColor = closed == true ? ClosedColor : Idle;
        if (toggleButton != null)
            toggleButton.interactable = gc != null;
    }
}
