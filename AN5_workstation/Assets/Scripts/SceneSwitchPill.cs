using System;
using System.Reflection;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;

/// Botón del encabezado (mismo estilo que las píldoras ROS2 / ROBOT / ESPEJO)
/// que cambia de escena. Va en AN5_sim (hacia la escena de prueba háptica) y en
/// la escena de prueba (de vuelta a AN5_sim). Cada escena es independiente: no
/// comparten nada salvo lo estático (RobotMode).
///
/// Al cambiar de escena se destruyen los objetos que se crean solos al arrancar
/// (pinza, espejo, Falcon por ROS...). Como su Bootstrap solo corre una vez al
/// iniciar la app, aquí se vuelve a llamar después de cada carga; todos
/// comprueban si ya existen, así que repetirlo no duplica nada.
[RequireComponent(typeof(Button))]
public class SceneSwitchPill : MonoBehaviour
{
    [Tooltip("Nombre de la escena a cargar (debe estar en Build Settings).")]
    public string targetScene = "AN5_PruebaHaptica";

    [Header("Nombres que se muestran (la escena actual va resaltada)")]
    public string robotSceneName = "AN5_sim";
    public string robotLabel = "ESCENA ROBOT";
    public string hapticSceneName = "AN5_PruebaHaptica";
    public string hapticLabel = "PRUEBA HÁPTICA";

    [Header("Pill children (auto-resolved)")]
    public Image pillBackground;
    public Outline pillOutline;
    public Image dot;
    public Text label;

    static readonly Color Blue = new Color(0.25f, 0.65f, 1.00f, 1.00f);
    static readonly Color BlueFaint = new Color(0.25f, 0.65f, 1.00f, 0.15f);
    static readonly Color BlueBorder = new Color(0.25f, 0.65f, 1.00f, 0.40f);

    Button _button;

    void Start()
    {
        _button = GetComponent<Button>();
        if (pillBackground == null) pillBackground = GetComponent<Image>();
        if (pillOutline == null) pillOutline = GetComponent<Outline>();
        if (dot == null) dot = transform.Find("Dot")?.GetComponent<Image>();
        if (label == null) label = transform.Find("Label")?.GetComponent<Text>();

        if (pillBackground != null) pillBackground.color = BlueFaint;
        if (pillOutline != null) pillOutline.effectColor = BlueBorder;
        if (dot != null) dot.color = Blue;
        if (label != null) label.text = BuildLabel();

        _button.onClick.AddListener(Switch);
    }

    // "ESCENA ROBOT / PRUEBA HÁPTICA" con la escena actual en azul y negrita y la
    // otra atenuada (rich text). Un clic cambia a la otra.
    string BuildLabel()
    {
        bool inHaptic = SceneManager.GetActiveScene().name == hapticSceneName;
        const string on = "<b><color=#59A6FF>{0}</color></b>";
        const string off = "<color=#7A8394>{0}</color>";
        string robot = string.Format(inHaptic ? off : on, robotLabel);
        string haptic = string.Format(inHaptic ? on : off, hapticLabel);
        return robot + "  /  " + haptic;
    }

    void OnDestroy()
    {
        if (_button != null) _button.onClick.RemoveListener(Switch);
    }

    public void Switch()
    {
        if (!Application.CanStreamedLevelBeLoaded(targetScene))
        {
            Debug.LogError("[ESCENA] '" + targetScene + "' no está en Build Settings: no se puede cargar.");
            return;
        }
        Debug.Log("[ESCENA] Cambiando a " + targetScene + ".");
        SceneManager.LoadScene(targetScene, LoadSceneMode.Single);
    }

    // ---- Recrear los objetos autocreados tras cada carga de escena ----

    static readonly Type[] AutoCreated =
    {
        typeof(RealMirrorController),
        typeof(HitbotGripperController),
        typeof(SimGripperVisual),
        typeof(FalconRosSource),
    };

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void Hook()
    {
        SceneManager.sceneLoaded -= OnSceneLoaded; // evita duplicar sin recarga de dominio
        SceneManager.sceneLoaded += OnSceneLoaded;
    }

    static void OnSceneLoaded(Scene scene, LoadSceneMode mode)
    {
        foreach (var t in AutoCreated)
        {
            var m = t.GetMethod("Bootstrap", BindingFlags.Static | BindingFlags.NonPublic | BindingFlags.Public);
            if (m == null) continue;
            try { m.Invoke(null, null); }
            catch (Exception e) { Debug.LogWarning("[ESCENA] No se pudo recrear " + t.Name + ": " + e.Message); }
        }
    }
}
