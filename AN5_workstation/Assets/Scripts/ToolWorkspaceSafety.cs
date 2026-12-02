using UnityEngine;

public static class ToolWorkspaceSafety
{
    private const float BoxCenterX = -0.00167f;
    private const float BoxBottomY = 0.89144f;   // superficie de la mesa
    private const float BoxCenterZ = -0.46142f;
    private const float BoxHalfSizeXZ = 0.20f;
    private const float BoxHeight = 0.40f;

    // Margen sobre la mesa: la punta no baja de BoxBottomY + este valor. El techo
    // de la caja no cambia (BoxBottomY + BoxHeight).
    private const float TableClearanceM = 0.05f;

    private const float MinX = BoxCenterX - BoxHalfSizeXZ;
    private const float MaxX = BoxCenterX + BoxHalfSizeXZ;
    private const float MinY = BoxBottomY + TableClearanceM;
    private const float MaxY = BoxBottomY + BoxHeight;
    // La base del robot está en Z = 0 y la caja queda hacia −Z. El borde cercano
    // original (Z = −0.261) dejaba la punta a solo 26 cm del eje de la base; ahora
    // la punta no se acerca a menos de NearEdgeFromBaseM de la base (la caja pierde
    // profundidad por el lado cercano y conserva el borde lejano).
    private const float NearEdgeFromBaseM = 0.36f;

    private const float MinZ = BoxCenterZ - BoxHalfSizeXZ;
    private const float MaxZ = -NearEdgeFromBaseM;

    private const float MaxJointSampleDeg = 2.0f;

    // Escena de prueba háptica (solo simulación): la caja se agranda hasta los
    // bordes de la mesa (X −0.33..0.31, Z −0.65..0.75) y sube el techo. Se conserva
    // la distancia mínima a la base del robot, ahora como radio en el plano XZ
    // (así la punta tampoco se acerca por los lados ni por detrás).
    private const float HapticMinX = -0.33f, HapticMaxX = 0.31f;
    private const float HapticMinZ = -0.65f, HapticMaxZ = 0.75f;
    private const float HapticMaxY = BoxBottomY + 0.60f;
    private const float BaseX = 0f, BaseZ = 0f;

    public static bool IsSafeTransition(
        float[] fromDeg,
        float[] toDeg,
        out string reason)
    {
        reason = null;

        if (!ValidJoints(fromDeg) || !ValidJoints(toDeg))
        {
            reason = "Seguridad AN5: ángulos articulares inválidos.";
            return false;
        }

        GameObject tool = GameObject.Find("tool_Link");
        if (tool == null)
        {
            reason = "Seguridad AN5: no se encuentra tool_Link.";
            return false;
        }

        Vector3 visualStart = tool.transform.position;

        float[] startPose =
            LocalForwardKinematics.CartesianFromJointsDeg(fromDeg);

        if (!ValidPose(startPose))
        {
            reason = "Seguridad AN5: no se pudo calcular la postura inicial.";
            return false;
        }

        float maxDelta = 0f;
        for (int i = 0; i < 6; i++)
            maxDelta = Mathf.Max(maxDelta, Mathf.Abs(toDeg[i] - fromDeg[i]));

        int steps = Mathf.Max(
            1, Mathf.CeilToInt(maxDelta / MaxJointSampleDeg));

        Vector3 fkStart = new Vector3(
            -startPose[0] / 1000f,
            startPose[2] / 1000f,
            -startPose[1] / 1000f);

        // Esfera de la escena de prueba háptica: adelanto de la pose ordenada
        // respecto del modelo 3D (el objetivo se calcula desde la ordenada).
        Vector3 sphereLeadUnity = Vector3.zero;
        float[] modelJoints = HapticSphereObstacle.Instance != null ? HapticSphereObstacle.ModelJointsDeg() : null;
        if (modelJoints != null && modelJoints.Length >= 6)
        {
            float[] modelPose = LocalForwardKinematics.CartesianFromJointsDeg(modelJoints);
            if (ValidPose(modelPose))
                sphereLeadUnity = fkStart - new Vector3(
                    -modelPose[0] / 1000f, modelPose[2] / 1000f, -modelPose[1] / 1000f);
        }

        // Solo en Simulación: con el robot real (o el espejo) se mantiene la caja original.
        bool wide = HapticSphereObstacle.Instance != null && RobotMode.IsSimulation;
        float minX = wide ? HapticMinX : MinX, maxX = wide ? HapticMaxX : MaxX;
        float minZ = wide ? HapticMinZ : MinZ, maxZ = wide ? HapticMaxZ : MaxZ;
        float maxY = wide ? HapticMaxY : MaxY;

        for (int step = 1; step <= steps; step++)
        {
            float t = step / (float)steps;
            float[] sample = new float[6];

            for (int j = 0; j < 6; j++)
                sample[j] = Mathf.Lerp(fromDeg[j], toDeg[j], t);

            float[] pose =
                LocalForwardKinematics.CartesianFromJointsDeg(sample);

            if (!ValidPose(pose))
            {
                reason = "Seguridad AN5: cinemática directa inválida.";
                return false;
            }

            Vector3 fkSample = new Vector3(
                -pose[0] / 1000f,
                pose[2] / 1000f,
                -pose[1] / 1000f);

            Vector3 predictedTip = visualStart + (fkSample - fkStart);

            // Escena de prueba háptica: la punta de la pinza no puede entrar en la
            // esfera (en la escena principal no hay esfera y esto no hace nada).
            var sphere = HapticSphereObstacle.Instance;
            if (sphere != null && !sphere.IsMoveAllowed(visualStart, predictedTip, sphereLeadUnity))
            {
                reason = "Movimiento bloqueado: la punta tocaría la esfera de prueba.";
                return false;
            }

            if (wide)
            {
                float dNow = Mathf.Sqrt(Mathf.Pow(visualStart.x - BaseX, 2f) + Mathf.Pow(visualStart.z - BaseZ, 2f));
                float dPred = Mathf.Sqrt(Mathf.Pow(predictedTip.x - BaseX, 2f) + Mathf.Pow(predictedTip.z - BaseZ, 2f));
                if (dPred < NearEdgeFromBaseM && dPred < dNow)
                {
                    reason = "Movimiento bloqueado: la punta se acercaría demasiado a la base del robot.";
                    return false;
                }
            }

            if (OutsideAxis(predictedTip.x, visualStart.x, minX, maxX))
            {
                reason =
                    "Movimiento bloqueado: la punta saldría de la caja de " +
                    "seguridad por el eje X. Posición prevista (X,Y,Z): " +
                    predictedTip.ToString("F3") + " m.";
                return false;
            }

            if (OutsideAxis(predictedTip.y, visualStart.y, MinY, maxY))
            {
                reason =
                    "Movimiento bloqueado: la punta saldría de la caja de " +
                    "seguridad por el eje Y. Posición prevista (X,Y,Z): " +
                    predictedTip.ToString("F3") + " m.";
                return false;
            }

            if (OutsideAxis(predictedTip.z, visualStart.z, minZ, maxZ))
            {
                reason =
                    "Movimiento bloqueado: la punta saldría de la caja de " +
                    "seguridad por el eje Z. Posición prevista (X,Y,Z): " +
                    predictedTip.ToString("F3") + " m.";
                return false;
            }
        }

        return true;
    }

    private static bool OutsideAxis(float value, float start, float min, float max)
    {
        if (start < min)
            return value < start || value > max;

        if (start > max)
            return value > start || value < min;

        return value < min || value > max;
    }

    private static bool ValidJoints(float[] q)
    {
        if (q == null || q.Length != 6)
            return false;

        for (int i = 0; i < 6; i++)
            if (float.IsNaN(q[i]) || float.IsInfinity(q[i]))
                return false;

        return true;
    }

    private static bool ValidPose(float[] p)
    {
        if (p == null || p.Length < 6)
            return false;

        for (int i = 0; i < 6; i++)
            if (float.IsNaN(p[i]) || float.IsInfinity(p[i]))
                return false;

        return true;
    }
}
