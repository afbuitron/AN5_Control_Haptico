using System;
using UnityEngine;

/// Modo de operacion de la app: Ejec. Real (comandos y estado via ROS2 hacia el
/// controlador fisico) o Simulacion (todo local en Unity, sin ROS -- ver
/// LocalRobotSimulator). Lo fija ModeToggleController; lo consultan
/// Ros2CommandSender (a donde mandar cada comando), RosConnector (si conectarse)
/// y LocalRobotSimulator (si correr).
public static class RobotMode
{
    // Simulacion por defecto: es el modo con que arranca ModeToggleController.
    public static bool IsSimulation { get; private set; } = true;

    public static event Action<bool> Changed;

    /// true en la escena de prueba háptica: se mantiene la conexión ROS solo para leer el
    /// Falcon (su nodo publica por rosbridge), pero se ignora la posición del robot real.
    /// Lo fija ModeToggleController.
    public static bool IgnoreRealFeedback { get; set; }

    public static void Set(bool simulation)
    {
        // Solo se notifica un cambio REAL de modo. Re-notificar el mismo modo
        // hacia que LocalRobotSimulator se reseteara e inyectara estado simulado
        // aunque no hubiera cambio (p.ej. al arrancar o al pulsar dos veces).
        if (IsSimulation == simulation) return;
        IsSimulation = simulation;
        if (simulation) SetMirror(false); // pasar a Simulacion apaga el espejo
        Changed?.Invoke(simulation);
    }

    /// Modo Espejo (solo con Ejec. Real): los comandos los ejecuta el robot
    /// simulado local y el real lo sigue en continuo por ServoJ (ver
    /// RealMirrorController y code/publisher_subscriber.py). Lo fija
    /// RealMirrorController.
    public static bool IsMirror { get; private set; }

    public static event Action<bool> MirrorChanged;

    public static void SetMirror(bool mirror)
    {
        if (mirror && IsSimulation) mirror = false; // espejo solo tiene sentido en real
        if (IsMirror == mirror) return;
        IsMirror = mirror;
        MirrorChanged?.Invoke(mirror);
    }

    /// true si los comandos deben ir al robot simulado local (Simulacion o Espejo).
    public static bool CommandsGoToLocalSim => IsSimulation || IsMirror;

    // Con "Enter Play Mode Options" sin domain reload, los estaticos sobreviven
    // entre sesiones de Play: se vuelve al default en cada arranque.
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void ResetOnLoad()
    {
        IsSimulation = true;
        IsMirror = false;
        IgnoreRealFeedback = false;
        Changed = null;
        MirrorChanged = null;
    }
}
