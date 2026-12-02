public enum FalconButtonMode
{
    Direccion = 0,
    Espejo = 1,
    Orientacion = 2,
    Agarre = 3
}

public static class FalconButtonMap
{
    public const int ModeCount = 4;
    public const uint ValidMask = 0x0Fu;

    private const uint DireccionMask = 0x2u;
    private const uint EspejoMask = 0x4u;
    private const uint OrientacionMask = 0x1u;
    private const uint AgarreMask = 0x8u;

    private static readonly uint[] Masks =
    {
        DireccionMask,
        EspejoMask,
        OrientacionMask,
        AgarreMask
    };

    public static readonly string[] DisplayNames =
    {
        "Modo dirección",
        "Modo espejo",
        "Modo orientación",
        "Modo agarre"
    };

    public static bool AllAssigned
    {
        get { return true; }
    }

    public static bool IsAssigned(FalconButtonMode mode)
    {
        return GetMask(mode) != 0u;
    }

    public static uint GetMask(FalconButtonMode mode)
    {
        return Masks[(int)mode] & ValidMask;
    }

    public static bool IsPressed(FalconButtonMode mode, uint mask)
    {
        uint assigned = GetMask(mode);
        return assigned != 0u && (mask & assigned) != 0u;
    }

    public static bool WasPressed(FalconButtonMode mode, uint previousMask, uint currentMask)
    {
        uint assigned = GetMask(mode);
        return assigned != 0u &&
               (previousMask & assigned) == 0u &&
               (currentMask & assigned) != 0u;
    }

    public static string MaskLabel(uint mask)
    {
        switch (mask & ValidMask)
        {
            case DireccionMask: return "botón 2 (FORWARD)";
            case EspejoMask: return "botón 4 (CENTER)";
            case OrientacionMask: return "botón 1 (PLUS)";
            case AgarreMask: return "botón 8 (MINUS)";
            default: return "sin asignar";
        }
    }

    public static string Summary()
    {
        string text = "";

        for (int i = 0; i < ModeCount; i++)
        {
            uint mask = GetMask((FalconButtonMode)i);
            if (i > 0)
                text += "\n";

            text += DisplayNames[i] + ": " + MaskLabel(mask) +
                    " (0x" + mask.ToString("X") + ")";
        }

        return text;
    }
}
