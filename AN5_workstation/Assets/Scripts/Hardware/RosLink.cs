using System;
using System.Collections.Generic;
using RosSharp.RosBridgeClient;
using UnityEngine;

/// Enlace con rosbridge para componentes que se suscriben/anuncian por su
/// cuenta (FalconRosSource, HitbotGripperController). Cada reconexión de
/// RosConnector crea un RosSocket nuevo: Poll() lo detecta y vuelve a ejecutar
/// las funciones de preparación registradas (suscripciones y anuncios) sobre
/// el socket nuevo. Mismo patrón que JointPositionSubscriber/RealMirrorController.
public class RosLink
{
    RosConnector _connector;
    RosSocket _socket;
    readonly List<Action<RosSocket>> _setups = new List<Action<RosSocket>>();
    readonly string _owner;

    public RosLink(string owner) { _owner = owner; }

    /// RosSocket vigente (null si aún no hubo conexión).
    public RosSocket Socket => _socket;

    /// true si RosConnector está conectado ahora mismo.
    public bool Connected
    {
        get
        {
            return _connector != null && _connector.IsConnected != null &&
                   _connector.IsConnected.WaitOne(0) && _socket != null;
        }
    }

    public void Register(Action<RosSocket> setup)
    {
        _setups.Add(setup);
        if (_socket != null) Run(setup, _socket);
    }

    /// Llamar en cada Update.
    public void Poll()
    {
        if (_connector == null)
            _connector = UnityEngine.Object.FindAnyObjectByType<RosConnector>(FindObjectsInactive.Include);
        if (_connector == null || _connector.IsConnected == null || !_connector.IsConnected.WaitOne(0))
            return;
        RosSocket s = _connector.RosSocket;
        if (s == null || s == _socket) return;
        _socket = s;
        foreach (var setup in _setups) Run(setup, s);
    }

    void Run(Action<RosSocket> setup, RosSocket s)
    {
        try { setup(s); }
        catch (Exception e) { Debug.LogWarning("[" + _owner + "] Error al preparar tópicos ROS: " + e.Message); }
    }

    /// Publica si hay conexión; false si no se pudo.
    public bool Publish(string topic, Message msg)
    {
        if (!Connected) return false;
        try
        {
            _socket.Publish(topic, msg);
            return true;
        }
        catch (Exception)
        {
            return false;
        }
    }
}
