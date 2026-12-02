using UnityEngine;
using UnityEngine.UI;

/// Drives Pill_ROBOT color and label by watching JointPositionSubscriber message activity.
/// If no joint state arrives within `timeoutSeconds`, the robot is considered disconnected.
/// Attach directly to the Pill_ROBOT GameObject.
public class RobotPillStatus : MonoBehaviour
{
    [Header("Data source (auto-resolved if blank)")]
    public JointPositionSubscriber jointSubscriber;

    [Header("Timeout")]
    [Tooltip("Seconds without a joint-state message before the robot is considered offline.")]
    public float timeoutSeconds = 2f;

    [Header("Pill children (auto-resolved)")]
    public Image   pillBackground;
    public Outline pillOutline;
    public Image   dot;
    public Text    label;

    static readonly Color GreenSolid  = new Color(0.00f, 0.83f, 0.50f, 1.00f);
    static readonly Color GreenFaint  = new Color(0.00f, 0.83f, 0.50f, 0.15f);
    static readonly Color GreenBorder = new Color(0.00f, 0.83f, 0.50f, 0.40f);

    static readonly Color OrangeSolid  = new Color(1.00f, 0.50f, 0.00f, 1.00f);
    static readonly Color OrangeFaint  = new Color(1.00f, 0.50f, 0.00f, 0.15f);
    static readonly Color OrangeBorder = new Color(1.00f, 0.50f, 0.00f, 0.40f);

    float _lastMessageTime = -999f;
    bool  _lastState       = false;

    void Start()
    {
        if (jointSubscriber   == null) jointSubscriber   = FindObjectOfType<JointPositionSubscriber>();
        if (pillBackground    == null) pillBackground    = GetComponent<Image>();
        if (pillOutline       == null) pillOutline       = GetComponent<Outline>();
        if (dot               == null) dot               = transform.Find("Dot")?.GetComponent<Image>();
        if (label             == null) label             = transform.Find("Label")?.GetComponent<Text>();

        if (jointSubscriber != null)
            jointSubscriber.OnJointPositionsUpdated += OnMessage;

        Apply(false);
    }

    void OnDestroy()
    {
        if (jointSubscriber != null)
            jointSubscriber.OnJointPositionsUpdated -= OnMessage;
    }

    // Diagnóstico de cortes: cuándo empezó y cuánto duró cada uno (se escribe en
    // la consola) y la mayor separación entre mensajes en la última ventana.
    float _gapStart = -1f;
    float _maxGapWindow;
    float _windowStart;
    int   _messagesWindow;
    bool  _everConnected;

    void OnMessage(float[] _)
    {
        float now = Time.time;
        if (_lastMessageTime > 0f) _maxGapWindow = Mathf.Max(_maxGapWindow, now - _lastMessageTime);
        _lastMessageTime = now;
        _messagesWindow++;
    }

    void Update()
    {
        bool connected = (Time.time - _lastMessageTime) <= timeoutSeconds;

        // Resumen cada 10 s mientras hay conexión: frecuencia y peor hueco.
        if (Time.time - _windowStart >= 10f)
        {
            float span = Time.time - _windowStart;
            if (connected && _messagesWindow > 0 && _maxGapWindow > 0.3f)
                Debug.Log($"[ROBOT ESTADO] Posición a {_messagesWindow / span:F1} Hz; mayor hueco {_maxGapWindow:F2} s en los últimos {span:F0} s.");
            _windowStart = Time.time;
            _messagesWindow = 0;
            _maxGapWindow = 0f;
        }

        if (connected == _lastState) return;
        _lastState = connected;
        if (!connected && _everConnected)
        {
            _gapStart = _lastMessageTime;
            Debug.LogWarning($"[ROBOT ESTADO] Sin posición del robot desde hace {timeoutSeconds:F1} s -> ROBOT INACTIVO. " +
                             "Causas típicas: corte del cable/adaptador USB (EEE), nodo robot_publisher " +
                             "ocupado (inicio/parada del modo Espejo) o rosbridge desconectado.");
        }
        else if (connected)
        {
            if (_gapStart > 0f)
                Debug.LogWarning($"[ROBOT ESTADO] Posición recuperada tras un corte de {Time.time - _gapStart:F2} s.");
            _gapStart = -1f;
            _everConnected = true;
        }
        Apply(connected);
    }

    void Apply(bool connected)
    {
        if (pillBackground != null) pillBackground.color    = connected ? GreenFaint  : OrangeFaint;
        if (pillOutline    != null) pillOutline.effectColor = connected ? GreenBorder : OrangeBorder;
        if (dot            != null) dot.color               = connected ? GreenSolid  : OrangeSolid;
        if (label          != null) label.text              = connected ? "ROBOT CONECTADO" : "ROBOT INACTIVO";
    }
}
