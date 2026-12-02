using UnityEngine;
using UnityEngine.UI;
using UnityEngine.Events;
using UnityEngine.EventSystems;
using UnityEngine.InputSystem;

/// <summary>
/// Sincroniza los seis sliders de Trayectorias con ControlArticular.
/// Todos los movimientos pasan por TryApplyJointAngles, que conserva
/// las validaciones articulares y la protección espacial.
/// </summary>
public class TrayectoriasPoseSync : MonoBehaviour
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

    private Slider[] _trajectorySliders;
    private UnityAction<float>[] _sliderCallbacks;
    private ControlArticular _articular;

    private bool _applyingChange;
    private bool _listenersRegistered;

    private void OnEnable()
    {
        // Esta ruta corresponde al objeto Panel_trayectorias.
        Transform body = transform.Find("CenterBottom/SecJoints/Body");

        if (body == null)
        {
            Debug.LogError(
                "[TrayectoriasPoseSync] No se encontró " +
                "CenterBottom/SecJoints/Body.",
                this
            );
            enabled = false;
            return;
        }

        _trajectorySliders = new Slider[6];

        for (int i = 0; i < 6; i++)
        {
            Transform joint = body.Find(JointNames[i]);
            Transform sliderTransform = joint != null
                ? joint.Find("S")
                : null;

            _trajectorySliders[i] = sliderTransform != null
                ? sliderTransform.GetComponent<Slider>()
                : null;

            if (_trajectorySliders[i] == null)
            {
                Debug.LogError(
                    "[TrayectoriasPoseSync] Falta el Slider de " +
                    JointNames[i] + "/S.",
                    this
                );
                enabled = false;
                return;
            }
        }

        _articular = FindAnyObjectByType<ControlArticular>(
            FindObjectsInactive.Include
        );

        if (_articular == null ||
            _articular.jointSliders == null ||
            _articular.jointSliders.Length != 6)
        {
            Debug.LogError(
                "[TrayectoriasPoseSync] ControlArticular no está " +
                "disponible o no tiene seis sliders.",
                this
            );
            enabled = false;
            return;
        }

        for (int i = 0; i < 6; i++)
        {
            if (_articular.jointSliders[i] == null)
            {
                Debug.LogError(
                    "[TrayectoriasPoseSync] Falta el slider articular " +
                    (i + 1) + ".",
                    this
                );
                enabled = false;
                return;
            }
        }

        // Igualar los límites ANTES de registrar eventos.
        // No se amplían los límites de ControlArticular.
        for (int i = 0; i < 6; i++)
        {
            Slider source = _articular.jointSliders[i];
            Slider target = _trajectorySliders[i];

            target.minValue = source.minValue;
            target.maxValue = source.maxValue;
            target.SetValueWithoutNotify(source.value);
        }

        // Guardar las mismas referencias a los delegates para poder
        // desregistrarlos correctamente al cerrar el panel.
        _sliderCallbacks = new UnityAction<float>[6];

        for (int i = 0; i < 6; i++)
        {
            int index = i;

            _sliderCallbacks[i] = value =>
                OnTrajectorySliderChanged(index, value);

            _trajectorySliders[i].onValueChanged.AddListener(
                _sliderCallbacks[i]
            );
        }

        _listenersRegistered = true;

        Debug.Log(
            "[TrayectoriasPoseSync] Enlace Trayectorias-ControlArticular activo.",
            this
        );
    }

    private void Start()
    {
        CopyArticularPoseToTrajectorySliders();
    }

    private void OnDisable()
    {
        if (_listenersRegistered &&
            _trajectorySliders != null &&
            _sliderCallbacks != null)
        {
            int count = Mathf.Min(
                _trajectorySliders.Length,
                _sliderCallbacks.Length
            );

            for (int i = 0; i < count; i++)
            {
                if (_trajectorySliders[i] != null &&
                    _sliderCallbacks[i] != null)
                {
                    _trajectorySliders[i].onValueChanged.RemoveListener(
                        _sliderCallbacks[i]
                    );
                }
            }
        }

        _listenersRegistered = false;
        _sliderCallbacks = null;
    }

    private void LateUpdate()
    {
        // No sobrescribir el slider mientras el usuario lo arrastra
        // con el ratón sobre la interfaz.
        Mouse mouse = Mouse.current;

        if (mouse != null &&
            mouse.leftButton.isPressed &&
            EventSystem.current != null &&
            EventSystem.current.IsPointerOverGameObject())
        {
            return;
        }

        // Reflejar los movimientos realizados desde Xbox u otro control.
        CopyArticularPoseToTrajectorySliders();
    }

    private void OnTrajectorySliderChanged(int index, float value)
    {
        if (_applyingChange || _articular == null)
            return;

        // Funciona en Simulación y en Ejec. Real: TryApplyJointAngles aplica la
        // misma seguridad que los sliders principales (máx. 3° respecto de la
        // posición medida, realimentación reciente y caja de la punta).
        if (_articular.jointSliders == null ||
            _articular.jointSliders.Length != 6)
        {
            CopyArticularPoseToTrajectorySliders();
            return;
        }

        float[] candidate = new float[6];

        for (int i = 0; i < 6; i++)
        {
            Slider source = _articular.jointSliders[i];

            if (source == null)
            {
                CopyArticularPoseToTrajectorySliders();
                return;
            }

            candidate[i] = source.value;
        }

        candidate[index] = value;

        _applyingChange = true;

        try
        {
            if (!_articular.TryApplyJointAngles(
                candidate,
                out string reason))
            {
                Debug.LogWarning(
                    "[TrayectoriasPoseSync] Movimiento rechazado por " +
                    "la validación del robot: " + reason,
                    this
                );

                CopyArticularPoseToTrajectorySliders();
                return;
            }

            CopyArticularPoseToTrajectorySliders();

            Debug.Log(
                $"[TrayectoriasPoseSync] J{index + 1} aplicado: " +
                $"{_articular.jointSliders[index].value:F2} grados.",
                this
            );
        }
        finally
        {
            _applyingChange = false;
        }
    }

    private void CopyArticularPoseToTrajectorySliders()
    {
        if (_articular == null ||
            _articular.jointSliders == null ||
            _articular.jointSliders.Length != 6 ||
            _trajectorySliders == null)
        {
            return;
        }

        _applyingChange = true;

        try
        {
            for (int i = 0; i < 6; i++)
            {
                Slider source = _articular.jointSliders[i];
                Slider target = _trajectorySliders[i];

                if (source == null || target == null)
                    continue;

                if (Mathf.Abs(target.value - source.value) > 0.001f)
                {
                    target.SetValueWithoutNotify(source.value);
                }
            }
        }
        finally
        {
            _applyingChange = false;
        }
    }
}
