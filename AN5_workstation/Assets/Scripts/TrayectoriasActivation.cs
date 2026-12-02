using UnityEngine;
using UnityEngine.UI;

public class TrayectoriasActivation : MonoBehaviour
{
    private static readonly string[] JointNames =
    {
        "Joint_BASE",
        "Joint_SHOULDER",
        "Joint_ELBOW",
        "Joint_WRIST 1",
        "Joint_WRIST 2",
        "Joint_WRIST 3"
    };

    private JointPositionSubscriber _jps;

    private void Awake()
    {
        _jps = FindObjectOfType<JointPositionSubscriber>();

        if (_jps == null)
        {
            Debug.LogWarning(
                "[TrayectoriasActivation] JointPositionSubscriber no encontrado."
            );
        }
    }

    private void OnEnable()
    {
        if (_jps == null)
            return;

        // Ruta real de la escena AN5_sim.
        Transform body = transform.Find("CenterBottom/SecJoints/Body");

        // Compatibilidad con la jerarquía anterior.
        if (body == null)
        {
            body = transform.Find(
                "CenterBottom/JogRow/JogColumn/SecJoints/Body"
            );
        }

        if (body == null)
        {
            Debug.LogError(
                "[TrayectoriasActivation] No se encontró " +
                "CenterBottom/SecJoints/Body dentro de Panel_trayectorias.",
                this
            );
            return;
        }

        float[] positions = _jps.GetLastKnownPositions();

        if (positions == null || positions.Length < 6)
        {
            Debug.LogWarning(
                "[TrayectoriasActivation] No hay seis posiciones articulares disponibles."
            );
            return;
        }

        // En simulación, sincronizar primero la postura compartida.
        // No alterar el flujo del controlador físico en modo real.
        if (RobotMode.IsSimulation)
        {
            ControlArticular articular =
                FindAnyObjectByType<ControlArticular>(
                    FindObjectsInactive.Include
                );

            if (articular == null)
            {
                Debug.LogError(
                    "[TrayectoriasActivation] No se encontró ControlArticular. " +
                    "No se actualizarán los sliders para evitar desincronización.",
                    this
                );
                return;
            }

            if (!articular.SynchronizePoseFromTrayectorias(
                    positions, out string reason))
            {
                Debug.LogWarning(
                    "[TrayectoriasActivation] No se pudo sincronizar la postura: " +
                    reason,
                    this
                );
                return;
            }

            // Recuperar la postura aceptada por ControlArticular.
            positions = articular.jointSliders.Length == 6
                ? System.Array.ConvertAll(
                    articular.jointSliders,
                    slider => slider != null ? slider.value : 0f
                  )
                : positions;
        }

        for (int i = 0; i < 6; i++)
        {
            Transform joint = body.Find(JointNames[i]);
            Slider slider = joint != null
                ? joint.Find("S")?.GetComponent<Slider>()
                : null;

            if (slider == null)
            {
                Debug.LogWarning(
                    $"[TrayectoriasActivation] No se encontró el slider " +
                    $"{JointNames[i]}/S."
                );
                continue;
            }

            // Reflejar la postura sincronizada sin disparar listeners.
            slider.SetValueWithoutNotify(positions[i]);
        }

        if (!RobotMode.IsSimulation)
        {
            _jps.driveRobotModel = true;
            _jps.ApplyToModel();
        }

        Debug.Log(
            "[TrayectoriasActivation] Sliders de Trayectorias inicializados."
        );
    }

    private void OnDisable()
    {
        if (_jps != null)
            _jps.driveRobotModel = false;
    }
}
