using System;
using System.Runtime.InteropServices;
using UnityEngine;

public static class FalconNative
{
    private const string DllName = "libfalcon_bridge";

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern bool falcon_init();

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern void falcon_update();

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern void falcon_set_force(double x, double y, double z);

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern void falcon_set_center_hold(int enabled, double x, double y, double z,
        double stiffness, double damping, double maxForce, double gravityCompN);

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern void falcon_get_pos(out double x, out double y, out double z);

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern uint falcon_get_button_mask();

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern bool falcon_is_ready();

    [DllImport(DllName, CallingConvention = CallingConvention.Cdecl)]
    public static extern void falcon_shutdown();

    public static Vector3 GetPosition(bool convertToMm)
    {
        falcon_get_pos(out double x, out double y, out double z);
        Vector3 pos = new Vector3((float)x, (float)y, (float)z);
        if (convertToMm)
        {
            // libnifalcon suele devolver en metros en muchas configuraciones; pasar a mm para compatibilidad con el sistema cartesiano del robot
            pos *= 1000f;
        }
        return pos;
    }

    public static void SetForce(Vector3 force)
    {
        if (float.IsNaN(force.x) || float.IsNaN(force.y) || float.IsNaN(force.z) ||
            float.IsInfinity(force.x) || float.IsInfinity(force.y) || float.IsInfinity(force.z))
        {
            force = Vector3.zero;
        }
        falcon_set_force(force.x, force.y, force.z);
    }

    public static void SetCenterHold(bool enabled, Vector3 centerMeters, float stiffness,
        float damping, float maxForce, float gravityCompN)
    {
        if (float.IsNaN(centerMeters.x) || float.IsNaN(centerMeters.y) || float.IsNaN(centerMeters.z) ||
            float.IsInfinity(centerMeters.x) || float.IsInfinity(centerMeters.y) || float.IsInfinity(centerMeters.z))
        {
            centerMeters = Vector3.zero;
        }
        falcon_set_center_hold(enabled ? 1 : 0, centerMeters.x, centerMeters.y, centerMeters.z,
            stiffness, damping, maxForce, gravityCompN);
    }

    public static uint GetButtonMask()
    {
        return falcon_get_button_mask() & 0x0Fu;
    }

    public static bool HasAnyButtonPressed()
    {
        return GetButtonMask() != 0u;
    }

    public static void Shutdown()
    {
        falcon_shutdown();
    }
}
