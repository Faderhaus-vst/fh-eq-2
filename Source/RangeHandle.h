#pragma once

#include <algorithm>
#include <cmath>

/** Griff der Range-Linie dynamischer Bänder in der Anzeige: Trefferprüfung und Ziehen.

    Bewusst ohne GUI-Abhängigkeit, damit der Messtest (nur DSP) dieselbe Rechnung prüft, die EqDisplay benutzt.
    Die Linie läuft senkrecht vom Bandpunkt bis zum Endpunkt "Gain + Range". Auf dem Punkt selbst gewinnt immer
    der Punkt (Frequenz/Gain ziehen wie bisher), daneben auf Linie oder Endpunkt greift man die Range. */
namespace eq2::rangeHandle
{
    constexpr float pointRadius = 9.0f;   // so nah am Punktmittelpunkt gehört die Maus dem Punkt
    constexpr float reach = 6.0f;         // so nah an Linie bzw. Endpunkt greift man die Range
    constexpr float fineFactor = 0.25f;   // Shift: Weg geviertelt (wie beim Punkt)

    /** Abstand von (px, py) zur senkrechten Strecke x = lineX zwischen y0 und y1. */
    inline float distanceToLine (float px, float py, float lineX, float y0, float y1)
    {
        const float lo = std::min (y0, y1), hi = std::max (y0, y1);
        const float dy = py < lo ? lo - py : (py > hi ? py - hi : 0.0f);
        return std::hypot (px - lineX, dy);
    }

    /** Greift die Maus bei (px, py) die Range-Linie (Punkt bei pointX/pointY, Endpunkt bei handleY)? */
    inline bool grabs (float px, float py, float pointX, float pointY, float handleY)
    {
        if (std::hypot (px - pointX, py - pointY) < pointRadius)
            return false;
        return distanceToLine (px, py, pointX, pointY, handleY) < reach;
    }

    /** Neue Range nach senkrechtem Ziehen um dyPixels (nach unten positiv), dbPerPixel aus der Ansicht. */
    inline float dragged (float startRangeDb, float dyPixels, float dbPerPixel, bool fine, float minDb, float maxDb)
    {
        const float r = startRangeDb - dyPixels * dbPerPixel * (fine ? fineFactor : 1.0f);
        return std::clamp (r, minDb, maxDb);
    }
}
