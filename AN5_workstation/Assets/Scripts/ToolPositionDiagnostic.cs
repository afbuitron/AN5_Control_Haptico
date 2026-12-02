using UnityEngine;
using UnityEngine.UI;

/// <summary>
/// Diagnóstico de la diferencia entre la punta visible del URDF
/// y la cinemática directa DH utilizada por el controlador.
/// No modifica el robot ni sus articulaciones.
/// </summary>
public class ToolPositionDiagnostic : MonoBehaviour
{
    [Header("Referencias")]
    public Transform toolLink;
    public Transform robotBase;

    [Tooltip("Controlador Xbox que contiene los seis sliders articulares.")]
    public XboxCartesianController xboxController;

    [Header("Registro")]
    [Min(0.5f)]
    public float intervalSeconds = 1f;

    [Tooltip("Activar solo para depurar la diferencia entre el modelo URDF y la tabla DH.")]
    public bool registroActivo = false;

    private float nextLogTime;

    private void Awake()
    {
        if (toolLink == null)
        {
            GameObject obj = GameObject.Find("tool_Link");
            if (obj != null)
                toolLink = obj.transform;
        }

        if (robotBase == null)
        {
            GameObject obj = GameObject.Find("base_link");
            if (obj != null)
                robotBase = obj.transform;
        }

        if (xboxController == null)
            xboxController = FindFirstObjectByType<XboxCartesianController>();
    }

    private void Update()
    {
        if (!registroActivo)
            return;

        if (Time.unscaledTime < nextLogTime)
            return;

        nextLogTime = Time.unscaledTime + Mathf.Max(0.5f, intervalSeconds);

        if (toolLink == null)
        {
            Debug.LogWarning("[TOOL DIAG] No se encuentra tool_Link.");
            return;
        }

        Vector3 world = toolLink.position;

        string relativeText = "no disponible";
        if (robotBase != null)
        {
            Vector3 relative = robotBase.InverseTransformPoint(world);
            relativeText =
                $"({relative.x:F5}, {relative.y:F5}, {relative.z:F5}) m";
        }

        string jointsText = "no disponibles";
        string fkText = "no disponible";

        if (xboxController != null &&
            xboxController.jointSliders != null &&
            xboxController.jointSliders.Length >= 6)
        {
            float[] joints = new float[6];
            bool valid = true;

            for (int i = 0; i < 6; i++)
            {
                Slider slider = xboxController.jointSliders[i];

                if (slider == null)
                {
                    valid = false;
                    break;
                }

                joints[i] = slider.value;
            }

            if (valid)
            {
                float[] fk =
                    LocalForwardKinematics.CartesianFromJointsDeg(joints);

                jointsText =
                    $"[{joints[0]:F2}, {joints[1]:F2}, {joints[2]:F2}, " +
                    $"{joints[3]:F2}, {joints[4]:F2}, {joints[5]:F2}]";

                fkText =
                    $"XYZ=({fk[0]:F2}, {fk[1]:F2}, {fk[2]:F2}) mm; " +
                    $"RxRyRz=({fk[3]:F2}, {fk[4]:F2}, {fk[5]:F2}) deg";
            }
        }

        Debug.Log(
            "[TOOL DIAG ORIGINAL] " +
            $"J={jointsText} | " +
            $"punta mundo=({world.x:F5}, {world.y:F5}, {world.z:F5}) m | " +
            $"punta relativa a base={relativeText} | " +
            $"FK DH={fkText} | " +
            $"escala mundial punta={toolLink.lossyScale}"
        );
    }
}
