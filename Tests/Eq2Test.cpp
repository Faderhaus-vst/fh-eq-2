// Messprogramm für PB EQ 2 - läuft im Release-CI, Release nur wenn alles grün ist.
//
// Gemessen wird mit Sinustönen (Goertzel, Ausgang/Eingang im eingeschwungenen Teil) und verglichen mit
// unabhängigen Sollkurven: den analogen Prototypen (RBJ-Glocke/-Shelf, Notch, Bandpass, Butterworth),
// über die Bilinear-Transformation vorverzerrt - also nicht mit den Formeln der DSP-Klasse selbst.
#include "Analyzer.h"
#include "Eq2Dsp.h"
#include "LinearPhase.h"
#include "RangeHandle.h"
#include "PbTest.h"
#include <complex>
#include <memory>

using Type = Eq2Dsp::Type;
using Channel = Eq2Dsp::Channel;
using cd = std::complex<double>;

namespace
{
    juce::String T (const char* utf8) { return juce::String::fromUTF8 (utf8); }

    /** Report, der Meldungen als UTF-8 liest (Quelltext ist UTF-8). */
    struct Checks
    {
        pbtest::Report& report;
        bool check (bool ok, const char* what)         { return report.check (ok, T (what)); }
        bool check (bool ok, const juce::String& what) { return report.check (ok, what); }
    };

    constexpr double sr = 48000.0;
    constexpr double pi = 3.14159265358979323846;

    Eq2Dsp::Band band (Type type, float hz, float gainDb = 0.0f, float q = 0.707f, int slope = 1, Channel ch = Channel::stereo)
    {
        Eq2Dsp::Band b;
        b.used = true;
        b.on = true;
        b.type = type;
        b.freqHz = hz;
        b.gainDb = gainDb;
        b.q = q;
        b.slope = slope;
        b.channel = ch;
        return b;
    }

    /** Sollkurve in dB: analoger Prototyp an der vorverzerrten Frequenz. */
    double referenceDb (const Eq2Dsp::Band& b, double hz, double rate = sr)
    {
        const double w = std::tan (pi * hz / rate) / std::tan (pi * b.freqHz / rate);
        const cd s (0.0, w);
        const double A = std::pow (10.0, b.gainDb / 40.0), Q = b.q;
        cd h = 1.0;

        switch (b.type)
        {
            case Type::bell:      h = (s * s + (A / Q) * s + 1.0) / (s * s + s / (Q * A) + 1.0); break;
            case Type::lowShelf:  h = A * (s * s + (std::sqrt (A) / Q) * s + A) / (A * s * s + (std::sqrt (A) / Q) * s + 1.0); break;
            case Type::highShelf: h = A * (A * s * s + (std::sqrt (A) / Q) * s + 1.0) / (s * s + (std::sqrt (A) / Q) * s + A); break;
            case Type::notch:     h = (s * s + 1.0) / (s * s + s / Q + 1.0); break;
            case Type::bandPass:  h = (s / Q) / (s * s + s / Q + 1.0); break;
            case Type::lowCut:
            case Type::highCut:
            {
                // Butterworth (Q = 0,707): |H|² = 1 / (1 + w^±2n)
                const int n = Eq2Dsp::slopes[(size_t) b.slope] / 6;
                const double x = b.type == Type::highCut ? w : 1.0 / w;
                return -10.0 * std::log10 (1.0 + std::pow (x, 2.0 * n));
            }
        }
        return 20.0 * std::log10 (std::abs (h));
    }

    void run (Eq2Dsp& dsp, pbtest::Buffer& x, const Eq2Dsp::Settings& s, int block = 512)
    {
        for (int start = 0; start < x.getNumSamples(); start += block)
        {
            const int len = juce::jmin (block, x.getNumSamples() - start);
            pbtest::Buffer view (x.getArrayOfWritePointers(), x.getNumChannels(), start, len);
            dsp.process (view, s);
        }
    }

    /** Linearphasig: Stille durchschicken, bis das FIR gerechnet, übernommen und eingeblendet ist. */
    bool settle (Eq2Dsp& dsp, const Eq2Dsp::Settings& s, double rate = sr, int channels = 2)
    {
        if (! s.linearPhase)
            return true;
        auto quiet = pbtest::silence (512.0 / rate, rate, channels);
        for (int i = 0; i < 4000; ++i)
        {
            dsp.process (quiet, s);
            if (dsp.isLinearPhaseSettled())
                return true;
            juce::Thread::sleep (1);
        }
        return false;
    }

    /** Gemessener Pegel bei 'hz' in dB (Ausgang / Eingang), Kanal 0. */
    double measureDb (const Eq2Dsp::Settings& s, double hz, double rate = sr, int channels = 2)
    {
        auto dsp = std::make_unique<Eq2Dsp>();
        dsp->prepare (rate, 512, channels);
        settle (*dsp, s, rate, channels);
        const double seconds = hz < 100.0 ? 1.5 : 0.8;
        auto in = pbtest::sine (hz, seconds, rate, 0.25f, channels);
        auto out = in;
        run (*dsp, out, s);
        const int start = (int) (0.5 * rate), len = out.getNumSamples() - start;
        return pbtest::toDb (pbtest::magnitudeAt (out, hz, rate, 0, start, len))
             - pbtest::toDb (pbtest::magnitudeAt (in, hz, rate, 0, start, len));
    }

    bool closeEnough (double measured, double expected)
    {
        if (expected > -30.0) return std::abs (measured - expected) <= 0.1;
        if (expected > -60.0) return std::abs (measured - expected) <= 0.5;
        return measured < -55.0;   // sehr tiefe Dämpfung: nur "weg genug"
    }

    const char* typeName (Type t)
    {
        switch (t)
        {
            case Type::bell:      return "Bell";
            case Type::lowShelf:  return "Low Shelf";
            case Type::highShelf: return "High Shelf";
            case Type::lowCut:    return "Low Cut";
            case Type::highCut:   return "High Cut";
            case Type::notch:     return "Notch";
            case Type::bandPass:  return "Bandpass";
        }
        return "?";
    }

    /** Frequenzgang eines Bandes an vielen Punkten gegen Sollkurve und gegen die Anzeige-Formel. */
    void checkCurve (Checks& r, const Eq2Dsp::Band& b, const juce::String& label)
    {
        Eq2Dsp::Settings s;
        s.bands[0] = b;

        double worst = 0.0, worstDisplay = 0.0;
        bool ok = true;
        for (double hz : { 40.0, 80.0, 160.0, 300.0, 500.0, 700.0, 850.0, 1000.0, 1200.0, 1500.0, 2000.0, 3000.0, 5000.0, 9000.0, 15000.0 })
        {
            const double measured = measureDb (s, hz), expected = referenceDb (b, hz);
            const double shown = Eq2Dsp::responseDb (s, Channel::mid, hz, sr);
            if (! closeEnough (measured, expected))
            {
                ok = false;
                std::printf ("         %s bei %.0f Hz: gemessen %.2f dB, soll %.2f dB\n", label.toRawUTF8(), hz, measured, expected);
            }
            if (expected > -60.0)
            {
                worst = juce::jmax (worst, std::abs (measured - expected));
                worstDisplay = juce::jmax (worstDisplay, std::abs (shown - measured));
            }
        }
        r.check (ok, label + ": Frequenzgang = Sollkurve (max. Abweichung " + pbtest::fmt ((float) worst, 3) + " dB)");
        r.check (worstDisplay < 0.1, label + ": Anzeige = Messung (max. " + pbtest::fmt ((float) worstDisplay, 3) + " dB)");
    }

    float steadyStep (const pbtest::Buffer& b, int from, int len)
    {
        pbtest::Buffer part (1, len);
        part.copyFrom (0, 0, b, 0, from, len);
        return pbtest::maxStep (part);
    }
}

int main()
{
    pbtest::Report report ("PB EQ 2");
    Checks r { report };

    //--- ohne Bänder: unverändert ------------------------------------------------------------
    {
        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        Eq2Dsp::Settings s;
        auto in = pbtest::noise (0.5, sr, 0.5f);
        auto out = in;
        run (dsp, out, s);
        float diff = 0.0f;
        for (int ch = 0; ch < 2; ++ch)
            for (int i = 0; i < in.getNumSamples(); ++i)
                diff = juce::jmax (diff, std::abs (out.getSample (ch, i) - in.getSample (ch, i)));
        r.check (diff < 1.0e-6f, T ("ohne Bänder: Signal unverändert (max. Differenz ") + juce::String (diff, 9) + ")");
    }

    //--- Analyzer: Quelle, Pegel und Auflösung ------------------------------------------------
    {
        // links 1 kHz mit 0,5 (-6 dB), rechts 3 kHz mit 0,25 (-12 dB)
        juce::AudioBuffer<float> x (2, 1 << 15);
        for (int i = 0; i < x.getNumSamples(); ++i)
        {
            x.setSample (0, i, 0.5f * (float) std::sin (2.0 * pi * 1000.0 * i / sr));
            x.setSample (1, i, 0.25f * (float) std::sin (2.0 * pi * 3000.0 * i / sr));
        }
        const auto level = [&] (int source, int order, double hz)
        {
            auto a = std::make_unique<Analyzer>();
            a->setSource (source);
            a->setOrder (order);
            a->push (Analyzer::output, x);
            a->update (10.0);   // langer Schritt: sofort auf dem Zielwert
            return a->peakDb (Analyzer::output, hz * 0.99, hz * 1.01, sr);
        };
        const auto isNear = [] (float v, float want) { return std::abs (v - want) < 1.5f; };
        for (int order = Analyzer::minOrder; order <= Analyzer::maxOrder; ++order)
            r.check (isNear (level (Analyzer::left, order, 1000.0), -6.0f) && level (Analyzer::left, order, 3000.0) < -80.0f
                         && isNear (level (Analyzer::right, order, 3000.0), -12.0f) && level (Analyzer::right, order, 1000.0) < -80.0f
                         && isNear (level (Analyzer::mid, order, 1000.0), -12.0f) && isNear (level (Analyzer::side, order, 3000.0), -18.0f),
                     T ("Analyzer: Mitte/Seite/Links/Rechts mit richtigem Pegel, FFT 2^") + juce::String (order));

        for (int i = 0; i < x.getNumSamples(); ++i)   // zwei Basstöne, 40 und 50 Hz
            for (int ch = 0; ch < 2; ++ch)
                x.setSample (ch, i, 0.25f * (float) (std::sin (2.0 * pi * 40.0 * i / sr) + std::sin (2.0 * pi * 50.0 * i / sr)));
        const float dip = level (Analyzer::mid, 14, 40.0) - level (Analyzer::mid, 14, 45.0);
        r.check (dip > 6.0f, T ("Analyzer: höchste Auflösung trennt 40 und 50 Hz (Senke ") + juce::String (dip, 1) + " dB)");

        x.makeCopyOf (juce::AudioBuffer<float> (1, 1 << 15));   // mono: Seite ist still, kein Zugriff auf Kanal 2
        x.clear();
        x.setSample (0, 1 << 14, 1.0f);
        r.check (level (Analyzer::side, 12, 1000.0) < -100.0f, "Analyzer: Mono hat keine Seite");
    }

    //--- Latenz 0 --------------------------------------------------------------------------------
    {
        for (int withBands = 0; withBands < 2; ++withBands)
        {
            Eq2Dsp dsp;
            dsp.prepare (sr, 512, 2);
            Eq2Dsp::Settings s;
            if (withBands)
            {
                s.bands[0] = band (Type::bell, 2000.0f, 6.0f, 1.0f);
                s.bands[1] = band (Type::lowCut, 30.0f, 0.0f, 0.707f, 3);
                s.bands[2] = band (Type::highShelf, 8000.0f, -4.0f);
            }
            auto x = pbtest::impulse (4096, 0);
            run (dsp, x, s);
            r.check (pbtest::indexOfPeak (x) == 0, juce::String ("Latenz 0 Samples ") + (withBands ? "(mit Glocke, Low Cut, Shelf)" : "(ohne Bänder)")
                                                     + ": Impuls bei Sample " + juce::String (pbtest::indexOfPeak (x)));
        }
    }

    //--- Frequenzgang je Bandtyp gegen Sollkurve -------------------------------------------------
    checkCurve (r, band (Type::bell, 1000.0f, 9.0f, 1.5f), "Bell +9 dB, Q 1,5");
    checkCurve (r, band (Type::bell, 1000.0f, -15.0f, 4.0f), "Bell -15 dB, Q 4");
    checkCurve (r, band (Type::lowShelf, 1000.0f, 8.0f, 0.707f), "Low Shelf +8 dB");
    checkCurve (r, band (Type::lowShelf, 1000.0f, -10.0f, 1.2f), "Low Shelf -10 dB, Q 1,2");
    checkCurve (r, band (Type::highShelf, 1000.0f, -8.0f, 0.707f), "High Shelf -8 dB");
    checkCurve (r, band (Type::highShelf, 1000.0f, 12.0f, 0.5f), "High Shelf +12 dB, Q 0,5");
    checkCurve (r, band (Type::notch, 1000.0f, 0.0f, 2.0f), "Notch, Q 2");
    checkCurve (r, band (Type::bandPass, 1000.0f, 0.0f, 1.0f), "Bandpass, Q 1");

    for (int slope = 0; slope < (int) Eq2Dsp::slopes.size(); ++slope)
        for (auto type : { Type::lowCut, Type::highCut })
            checkCurve (r, band (type, 1000.0f, 0.0f, 0.707f, slope),
                        juce::String (typeName (type)) + " " + juce::String (Eq2Dsp::slopes[(size_t) slope]) + " dB/Okt");

    // Kennwerte, die man auf einen Blick erwartet
    {
        Eq2Dsp::Settings s;
        s.bands[0] = band (Type::bell, 1000.0f, 9.0f, 1.5f);
        r.check (pbtest::near ((float) measureDb (s, 1000.0), 9.0f, 0.05f), "Bell: Mitte = Gain (" + pbtest::fmt ((float) measureDb (s, 1000.0)) + " dB)");

        s.bands[0] = band (Type::lowShelf, 1000.0f, 8.0f);
        r.check (pbtest::near ((float) measureDb (s, 1000.0), 4.0f, 0.05f) && pbtest::near ((float) measureDb (s, 30.0), 8.0f, 0.1f),
                 "Low Shelf: Eckfrequenz = halber Gain, Tiefen = Gain");

        for (int slope : { 1, 3, 7 })
        {
            s.bands[0] = band (Type::highCut, 250.0f, 0.0f, 0.707f, slope);
            // Steilheit über eine Viertel-Oktave dort, wo es ~30 dB gedämpft ist (darunter misst float nicht mehr sauber)
            const int n = Eq2Dsp::slopes[(size_t) slope];
            const double f1 = 250.0 * std::pow (2.0, 30.0 / n), f2 = f1 * std::pow (2.0, 0.25);
            const double atFc = measureDb (s, 250.0), octave = 4.0 * (measureDb (s, f1) - measureDb (s, f2));
            r.check (pbtest::near ((float) atFc, -3.01f, 0.05f) && std::abs (octave - n) < 0.06 * n + 0.6,
                     "High Cut 250 Hz, " + juce::String (n) + " dB/Okt: -3 dB an der Eckfrequenz (" + pbtest::fmt ((float) atFc)
                         + "), gemessene Steilheit " + pbtest::fmt ((float) octave, 1) + " dB/Okt");
        }

        s.bands[0] = band (Type::lowCut, 100.0f, 0.0f, 4.0f, 1);
        r.check (measureDb (s, 100.0) > 11.0, "Low Cut mit Q 4: Resonanz an der Eckfrequenz (" + pbtest::fmt ((float) measureDb (s, 100.0)) + " dB)");

        s.bands[0] = band (Type::notch, 1000.0f, 0.0f, 2.0f);
        r.check (measureDb (s, 1000.0) < -60.0, T ("Notch: Eckfrequenz ausgelöscht (") + pbtest::fmt ((float) measureDb (s, 1000.0), 1) + " dB)");
    }

    // andere Abtastrate
    {
        Eq2Dsp::Settings s;
        s.bands[0] = band (Type::bell, 15000.0f, 6.0f, 2.0f);
        const double m = measureDb (s, 15000.0, 44100.0), soll = referenceDb (s.bands[0], 15000.0, 44100.0);
        r.check (std::abs (m - soll) < 0.1, "44,1 kHz, Bell 15 kHz: " + pbtest::fmt ((float) m) + " dB (soll " + pbtest::fmt ((float) soll) + ")");
    }

    //--- mehrere Bänder, Stärke, Ausgang ----------------------------------------------------------
    {
        Eq2Dsp::Settings s;
        s.bands[0] = band (Type::bell, 200.0f, 6.0f, 1.0f);
        s.bands[5] = band (Type::highShelf, 5000.0f, -6.0f);
        s.bands[11] = band (Type::lowCut, 40.0f, 0.0f, 0.707f, 3);
        bool ok = true;
        for (double hz : { 60.0, 200.0, 1000.0, 5000.0, 12000.0 })
        {
            const double soll = referenceDb (s.bands[0], hz) + referenceDb (s.bands[5], hz) + referenceDb (s.bands[11], hz);
            ok = ok && std::abs (measureDb (s, hz) - soll) < 0.1;
        }
        r.check (ok, "3 Bänder zusammen: Summe der Einzelkurven");

        s.scale = 0.0f;
        r.check (std::abs (measureDb (s, 200.0) - referenceDb (s.bands[11], 200.0)) < 0.05, "Stärke 0 %: Glocke und Shelf wirken nicht, Cut bleibt");
        s.scale = 2.0f;
        auto doubled = s.bands[0];
        doubled.gainDb = 12.0f;
        r.check (std::abs (measureDb (s, 200.0) - referenceDb (doubled, 200.0) - referenceDb (s.bands[5], 200.0) * 2.0
                           - referenceDb (s.bands[11], 200.0)) < 0.15,
                 "Stärke 200 %: Gains verdoppelt");

        Eq2Dsp::Settings o;
        o.outputDb = -6.0f;
        r.check (pbtest::near ((float) measureDb (o, 1000.0), -6.0f, 0.02f), "Ausgang -6 dB: " + pbtest::fmt ((float) measureDb (o, 1000.0)) + " dB");

        Eq2Dsp::Settings off;
        off.bands[0] = band (Type::bell, 1000.0f, 12.0f);
        off.bands[0].on = false;
        r.check (std::abs (measureDb (off, 1000.0)) < 0.01, "Band aus: wirkt nicht");
    }

    //--- Mitte / Seite -------------------------------------------------------------------------
    {
        const auto measureMs = [] (Channel bandChannel, bool sideSignal)
        {
            Eq2Dsp::Settings s;
            s.bands[0] = band (Type::bell, 1000.0f, 12.0f, 1.0f, 1, bandChannel);
            Eq2Dsp dsp;
            dsp.prepare (sr, 512, 2);
            auto in = pbtest::sine (1000.0, 0.8, sr, 0.25f);
            if (sideSignal)
                in.applyGain (1, 0, in.getNumSamples(), -1.0f);   // L = -R: reine Seite
            auto out = in;
            run (dsp, out, s);
            const int start = 24000;
            return pbtest::toDb (pbtest::magnitudeAt (out, 1000.0, sr, 0, start, out.getNumSamples() - start))
                 - pbtest::toDb (pbtest::magnitudeAt (in, 1000.0, sr, 0, start, in.getNumSamples() - start));
        };

        r.check (pbtest::near (measureMs (Channel::mid, false), 12.0f, 0.05f) && std::abs (measureMs (Channel::mid, true)) < 0.01f,
                 "Band auf Mitte: wirkt auf Mitte, Seite unberührt");
        r.check (pbtest::near (measureMs (Channel::side, true), 12.0f, 0.05f) && std::abs (measureMs (Channel::side, false)) < 0.01f,
                 "Band auf Seite: wirkt auf Seite, Mitte unberührt");
        r.check (pbtest::near (measureMs (Channel::stereo, false), 12.0f, 0.05f) && pbtest::near (measureMs (Channel::stereo, true), 12.0f, 0.05f),
                 "Band auf Stereo: wirkt auf beides");

        // Mono
        Eq2Dsp::Settings s;
        s.bands[0] = band (Type::bell, 1000.0f, 6.0f);
        s.bands[1] = band (Type::bell, 1000.0f, 6.0f, 0.707f, 1, Channel::side);
        r.check (pbtest::near ((float) measureDb (s, 1000.0, sr, 1), 6.0f, 0.05f), "Mono: Stereo-Band wirkt, Seiten-Band nicht");
    }

    const auto worstJump = [] (const Eq2Dsp::Settings& before, const Eq2Dsp::Settings& after, float& ratio)
    {
        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        auto x = pbtest::sine (440.0, 1.5, sr, 0.25f);
        const int switchAt = 24064;   // auf einer Blockgrenze
        pbtest::Buffer a (x.getArrayOfWritePointers(), 2, 0, switchAt);
        pbtest::Buffer b (x.getArrayOfWritePointers(), 2, switchAt, x.getNumSamples() - switchAt);
        run (dsp, a, before);
        run (dsp, b, after);
        const float steady = juce::jmax (steadyStep (x, switchAt - 4800, 4800), steadyStep (x, x.getNumSamples() - 4800, 4800));
        const float around = steadyStep (x, switchAt - 64, 4800);
        ratio = around / steady;
        return ratio < 1.3f && pbtest::allFinite (x);
    };

    // Stufenhöhe rund um den Wechsel im Verhältnis zum eingeschwungenen Zustand davor/danach
    const auto jump = [&] (const Eq2Dsp::Settings& before, const Eq2Dsp::Settings& after, const char* what)
    {
        float ratio = 0.0f;
        const bool ok = worstJump (before, after, ratio);
        r.check (ok, T (what) + " (Schritt x" + pbtest::fmt (ratio) + ")");
    };

    //--- Glättung: keine Sprünge --------------------------------------------------------------
    {
        Eq2Dsp::Settings a, b;
        a.bands[0] = band (Type::bell, 440.0f, 0.0f, 1.0f);
        b.bands[0] = band (Type::bell, 440.0f, 18.0f, 1.0f);
        jump (a, b, "Gain-Sprung 0 -> +18 dB geglättet");

        // (Ton 440 Hz liegt außerhalb des Weges, sonst wäre die Zwischen-Anhebung echt und kein Knackser)
        a.bands[0] = band (Type::bell, 1500.0f, 12.0f, 2.0f);
        b.bands[0] = band (Type::bell, 12000.0f, 12.0f, 2.0f);
        jump (a, b, "Frequenz-Sprung 1,5 kHz -> 12 kHz geglättet");

        a.bands[0] = band (Type::bell, 440.0f, 12.0f, 0.3f);
        b.bands[0] = band (Type::bell, 440.0f, 12.0f, 12.0f);
        jump (a, b, "Q-Sprung 0,3 -> 12 geglättet");

        a.bands[0] = band (Type::bell, 440.0f, 12.0f, 1.0f);
        b.bands[0] = band (Type::highCut, 300.0f, 0.0f, 0.707f, 7);
        jump (a, b, "Typwechsel Bell -> High Cut 96 dB überblendet");

        a.bands[0] = band (Type::lowCut, 300.0f, 0.0f, 0.707f, 0);
        b.bands[0] = band (Type::lowCut, 300.0f, 0.0f, 0.707f, 7);
        jump (a, b, "Steilheit 6 -> 96 dB/Okt überblendet");

        a.bands[0] = band (Type::bell, 440.0f, 15.0f, 1.0f);
        b.bands[0] = a.bands[0];
        b.bands[0].on = false;
        jump (a, b, "Band aus: ausgeblendet");
        jump (b, a, "Band an: eingeblendet");

        a.bands[0] = band (Type::bell, 440.0f, 12.0f, 1.0f, 1, Channel::stereo);
        b.bands[0] = band (Type::bell, 440.0f, 12.0f, 1.0f, 1, Channel::mid);
        jump (a, b, "Kanalwechsel Stereo -> Mitte überblendet");

        Eq2Dsp::Settings o1, o2;
        o2.outputDb = 12.0f;
        jump (o1, o2, "Ausgang 0 -> +12 dB geglättet");
    }

    //--- Stille, NaN, Extremwerte -----------------------------------------------------------------
    {
        Eq2Dsp::Settings s;
        for (int i = 0; i < Eq2Dsp::maxBands; ++i)
            s.bands[(size_t) i] = band ((Type) (i % 7), 20.0f * std::pow (1000.0f, i / 11.0f), (i % 2 ? 30.0f : -30.0f), 24.0f, 7,
                                        (Channel) (i % 3));

        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        auto x = pbtest::silence (1.0, sr);
        run (dsp, x, s);
        r.check (pbtest::peak (x) == 0.0f, "Stille bleibt still (12 Bänder, extreme Einstellungen)");

        auto n = pbtest::noise (2.0, sr, 1.0f);
        run (dsp, n, s);
        r.check (pbtest::allFinite (n), "lautes Rauschen, ±30 dB, Q 24, 96 dB/Okt: keine ungültigen Werte");

        auto tail = pbtest::silence (3.0, sr);
        run (dsp, tail, s);
        r.check (pbtest::allFinite (tail) && pbtest::peakDb (tail, tail.getNumSamples() - 4800) < -120.0f,
                 "danach Stille: klingt aus (" + pbtest::fmt (pbtest::peakDb (tail, tail.getNumSamples() - 4800), 0) + " dB)");

        // wilde Automation bei 44,1 kHz: jeder Block andere Werte, Frequenzen bis an Nyquist
        Eq2Dsp wild;
        wild.prepare (44100.0, 256, 2);
        juce::Random rng (7);
        auto y = pbtest::noise (4.0, 44100.0, 0.8f);
        bool finite = true;
        float maxPeak = 0.0f;
        for (int start = 0; start < y.getNumSamples(); start += 256)
        {
            for (auto& b : s.bands)
            {
                b.freqHz = 10.0f * std::pow (2205.0f, rng.nextFloat());
                b.gainDb = rng.nextFloat() * 60.0f - 30.0f;
                b.q = 0.1f * std::pow (240.0f, rng.nextFloat());
                if (rng.nextInt (20) == 0) b.type = (Type) rng.nextInt (7);
                if (rng.nextInt (20) == 0) b.slope = rng.nextInt (8);
                if (rng.nextInt (30) == 0) b.on = ! b.on;
                if (rng.nextInt (30) == 0) b.dynamic = ! b.dynamic;
                b.rangeDb = rng.nextFloat() * 48.0f - 24.0f;
                b.thresholdDb = -rng.nextFloat() * 60.0f;
                b.attackMs = 0.5f + rng.nextFloat() * 100.0f;
                b.releaseMs = 5.0f + rng.nextFloat() * 500.0f;
            }
            s.outputDb = rng.nextFloat() * 48.0f - 24.0f;
            if (rng.nextInt (40) == 0) s.linearPhase = ! s.linearPhase;
            if (rng.nextInt (20) == 0) s.solo = rng.nextInt (14) - 2;
            if (rng.nextInt (20) == 0) s.autoGain = ! s.autoGain;
            if (rng.nextInt (20) == 0) s.invert = ! s.invert;
            s.pan = rng.nextFloat() * 2.0f - 1.0f;
            const int len = juce::jmin (256, y.getNumSamples() - start);
            pbtest::Buffer view (y.getArrayOfWritePointers(), 2, start, len);
            wild.process (view, s);
            finite = finite && pbtest::allFinite (view);
            maxPeak = juce::jmax (maxPeak, pbtest::peak (view));
        }
        auto after = pbtest::silence (5.0, 44100.0);
        run (wild, after, s, 256);
        const float rest = pbtest::peakDb (after, after.getNumSamples() - 4410);
        r.check (finite && pbtest::allFinite (after) && rest < -100.0f,
                 T ("wilde Automation (44,1 kHz): keine ungültigen Werte, klingt danach aus (Spitze ")
                     + pbtest::fmt (pbtest::toDb (maxPeak), 1) + " dBFS, Rest " + pbtest::fmt (rest, 0) + " dB)");
    }

    //=== 1.1: Dynamik ============================================================================
    {
        // Bell 1 kHz, statisch 0 dB, Dynamik Range -12 dB, Threshold -30 dB: 2:1 bis zur Range
        const auto dynBand = [] (float rangeDb, float thresholdDb)
        {
            auto b = band (Type::bell, 1000.0f, 0.0f, 1.0f);
            b.dynamic = true;
            b.rangeDb = rangeDb;
            b.thresholdDb = thresholdDb;
            b.attackMs = 2.0f;
            b.releaseMs = 50.0f;
            return b;
        };
        const auto measureAt = [] (const Eq2Dsp::Settings& s, float inputDbfs)
        {
            auto dsp = std::make_unique<Eq2Dsp>();
            dsp->prepare (sr, 512, 2);
            settle (*dsp, s);
            auto in = pbtest::sine (1000.0, 1.0, sr, juce::Decibels::decibelsToGain (inputDbfs));
            auto out = in;
            run (*dsp, out, s);
            const int start = (int) (0.6 * sr), len = out.getNumSamples() - start;
            return pbtest::toDb (pbtest::magnitudeAt (out, 1000.0, sr, 0, start, len))
                 - pbtest::toDb (pbtest::magnitudeAt (in, 1000.0, sr, 0, start, len));
        };

        Eq2Dsp::Settings s;
        s.bands[0] = dynBand (-12.0f, -30.0f);
        // Detektor = Bandpass am Band (Spitze 0 dB) -> Sinus mit Spitze -10 dBFS liegt 20 dB über dem Threshold
        const float loud = measureAt (s, -10.0f), quiet = measureAt (s, -40.0f), mid = measureAt (s, -26.0f);
        r.check (pbtest::near (loud, -10.0f, 0.3f), T ("Dynamik: 20 dB über Threshold -> -10 dB (2:1), gemessen ") + pbtest::fmt (loud));
        r.check (pbtest::near (mid, -2.0f, 0.3f), T ("Dynamik: 4 dB über Threshold -> -2 dB, gemessen ") + pbtest::fmt (mid));
        r.check (std::abs (quiet) < 0.05f, T ("Dynamik: unter dem Threshold unverändert (") + pbtest::fmt (quiet) + " dB)");

        s.bands[0] = dynBand (-6.0f, -30.0f);
        const float limited = measureAt (s, -6.0f);
        r.check (pbtest::near (limited, -6.0f, 0.3f), "Dynamik: Range begrenzt auf -6 dB (gemessen " + pbtest::fmt (limited) + ")");

        s.bands[0] = dynBand (6.0f, -30.0f);
        const float up = measureAt (s, -10.0f);
        r.check (pbtest::near (up, 6.0f, 0.3f), "Dynamik nach oben: Range +6 dB (gemessen " + pbtest::fmt (up) + ")");

        s.bands[0] = dynBand (-12.0f, -30.0f);
        s.bands[0].gainDb = 4.0f;
        const float withStatic = measureAt (s, -10.0f);
        r.check (pbtest::near (withStatic, -6.0f, 0.3f), "Dynamik + statischer Gain +4 dB -> -6 dB (gemessen " + pbtest::fmt (withStatic) + ")");

        // nur der Bereich des Bandes wird gemessen: ein lauter Ton weit weg löst nichts aus
        s.bands[0] = dynBand (-12.0f, -30.0f);
        {
            auto dsp = std::make_unique<Eq2Dsp>();
            dsp->prepare (sr, 512, 2);
            auto x = pbtest::sine (100.0, 1.0, sr, juce::Decibels::decibelsToGain (-20.0f));
            run (*dsp, x, s);
            r.check (std::abs (dsp->getDynamicOffset (0)) < 0.5f, T ("Dynamik: lauter Ton bei 100 Hz löst das 1-kHz-Band kaum aus (")
                                                                    + pbtest::fmt (dsp->getDynamicOffset (0)) + " dB)");
        }

        // Zeiten: Attack 10 ms, Release 200 ms
        s.bands[0].attackMs = 10.0f;
        s.bands[0].releaseMs = 200.0f;
        {
            auto dsp = std::make_unique<Eq2Dsp>();
            dsp->prepare (sr, 48, 2);
            auto quietPart = pbtest::sine (1000.0, 0.3, sr, juce::Decibels::decibelsToGain (-50.0f));
            run (*dsp, quietPart, s, 48);
            auto loudPart = pbtest::sine (1000.0, 0.3, sr, juce::Decibels::decibelsToGain (-10.0f));
            float at3ms = 0.0f, at60ms = 0.0f;
            for (int start = 0; start < loudPart.getNumSamples(); start += 48)
            {
                pbtest::Buffer view (loudPart.getArrayOfWritePointers(), 2, start, 48);
                dsp->process (view, s);
                if (start + 48 == 144) at3ms = dsp->getDynamicOffset (0);
                if (start + 48 == 2880) at60ms = dsp->getDynamicOffset (0);
            }
            auto after = pbtest::sine (1000.0, 1.0, sr, juce::Decibels::decibelsToGain (-50.0f));
            float at100ms = 0.0f, at900ms = 0.0f;
            for (int start = 0; start < after.getNumSamples(); start += 48)
            {
                pbtest::Buffer view (after.getArrayOfWritePointers(), 2, start, 48);
                dsp->process (view, s);
                if (start + 48 == 4800) at100ms = dsp->getDynamicOffset (0);
                if (start + 48 == 43200) at900ms = dsp->getDynamicOffset (0);
            }
            r.check (at3ms > -9.0f && at3ms < -0.5f && pbtest::near (at60ms, -10.0f, 0.3f),
                     "Attack 10 ms: nach 3 ms " + pbtest::fmt (at3ms) + " dB (noch unterwegs), nach 60 ms " + pbtest::fmt (at60ms) + " dB");
            r.check (at100ms < -0.5f && std::abs (at900ms) < 0.3f,
                     "Release 200 ms: nach 100 ms " + pbtest::fmt (at100ms) + " dB (noch unterwegs), nach 900 ms " + pbtest::fmt (at900ms) + " dB");
        }

        // Dynamik auch im linearphasigen Modus
        s.bands[0] = dynBand (-12.0f, -30.0f);
        s.linearPhase = true;
        const float linLoud = measureAt (s, -10.0f), linQuiet = measureAt (s, -40.0f);
        r.check (pbtest::near (linLoud, -10.0f, 0.4f) && std::abs (linQuiet) < 0.1f,
                 "Dynamik linearphasig: -10 dB laut, " + pbtest::fmt (linQuiet) + " dB leise (laut gemessen " + pbtest::fmt (linLoud) + ")");
    }

    //=== 1.2: Dynamik - Auslöser unter dem Threshold, Auto-Release, externer Sidechain ==============
    {
        const auto dynBand = [] (float rangeDb, float thresholdDb)
        {
            auto b = band (Type::bell, 1000.0f, 0.0f, 1.0f);
            b.dynamic = true;
            b.rangeDb = rangeDb;
            b.thresholdDb = thresholdDb;
            b.attackMs = 2.0f;
            b.releaseMs = 50.0f;
            return b;
        };
        // Pegeländerung bei 1 kHz im eingeschwungenen Teil; optional mit Sidechain (1 kHz, eigener Pegel)
        const auto measureAt = [] (const Eq2Dsp::Settings& s, float inputDbfs, float sidechainDbfs = -1000.0f, bool withSidechain = false)
        {
            auto dsp = std::make_unique<Eq2Dsp>();
            dsp->prepare (sr, 512, 2);
            settle (*dsp, s);
            auto in = pbtest::sine (1000.0, 1.0, sr, juce::Decibels::decibelsToGain (inputDbfs, -1000.0f));
            auto sc = pbtest::sine (1000.0, 1.0, sr, juce::Decibels::decibelsToGain (sidechainDbfs, -1000.0f));
            auto out = in;
            for (int start = 0; start < out.getNumSamples(); start += 512)
            {
                const int len = juce::jmin (512, out.getNumSamples() - start);
                pbtest::Buffer view (out.getArrayOfWritePointers(), 2, start, len);
                pbtest::Buffer scView (sc.getArrayOfWritePointers(), 2, start, len);
                dsp->process (view, s, withSidechain ? &scView : nullptr);
            }
            const int start = (int) (0.6 * sr), len = out.getNumSamples() - start;
            return pbtest::toDb (pbtest::magnitudeAt (out, 1000.0, sr, 0, start, len))
                 - pbtest::toDb (pbtest::magnitudeAt (in, 1000.0, sr, 0, start, len));
        };

        // Auslöser "Unter": wirkt, wenn der Pegel im Band unter den Threshold fällt
        Eq2Dsp::Settings s;
        s.bands[0] = dynBand (-12.0f, -30.0f);
        s.bands[0].below = true;
        const float belowQuiet = measureAt (s, -50.0f), belowLoud = measureAt (s, -10.0f), belowNear = measureAt (s, -34.0f);
        r.check (pbtest::near (belowQuiet, -10.0f, 0.3f) && pbtest::near (belowNear, -2.0f, 0.3f) && std::abs (belowLoud) < 0.05f,
                 T ("Auslöser unter: 20 dB darunter ") + pbtest::fmt (belowQuiet) + " dB, 4 dB darunter " + pbtest::fmt (belowNear)
                     + T (" dB, darüber ") + pbtest::fmt (belowLoud) + " dB");

        // Externer Sidechain: nur er entscheidet - leiser Haupteingang + lauter Sidechain senkt, lauter Haupteingang ohne nicht
        s.bands[0] = dynBand (-12.0f, -30.0f);
        s.bands[0].external = true;
        const float extLoudSc = measureAt (s, -40.0f, -10.0f, true), extQuietSc = measureAt (s, -10.0f, -1000.0f, true);
        const float extNoSc = measureAt (s, -10.0f);
        r.check (pbtest::near (extLoudSc, -10.0f, 0.3f) && std::abs (extQuietSc) < 0.05f,
                 T ("Extern: lauter Sidechain senkt um ") + pbtest::fmt (extLoudSc) + T (" dB, lauter Eingang bei stillem Sidechain ")
                     + pbtest::fmt (extQuietSc) + " dB");
        r.check (pbtest::near (extNoSc, -10.0f, 0.3f), T ("Extern ohne Sidechain-Eingang: Detektion im Band (") + pbtest::fmt (extNoSc) + " dB)");
        s.linearPhase = true;
        const float extLinear = measureAt (s, -40.0f, -10.0f, true);
        r.check (pbtest::near (extLinear, -10.0f, 0.4f), T ("Extern linearphasig: Sidechain mit verzögert, senkt um ") + pbtest::fmt (extLinear) + " dB");
        s.linearPhase = false;

        // Auto-Release: nach kurzer Spitze schneller zurück als fest eingestellt, nach langer Passage langsamer
        const auto remaining = [] (bool autoRelease, double loudSeconds)
        {
            Eq2Dsp::Settings x;
            x.bands[0] = band (Type::bell, 1000.0f, 0.0f, 1.0f);
            x.bands[0].dynamic = true;
            x.bands[0].rangeDb = -12.0f;
            x.bands[0].thresholdDb = -30.0f;
            x.bands[0].attackMs = 1.0f;
            x.bands[0].releaseMs = 100.0f;
            x.bands[0].autoRelease = autoRelease;
            auto dsp = std::make_unique<Eq2Dsp>();
            dsp->prepare (sr, 48, 2);
            for (auto [seconds, dbfs] : { std::pair<double, float> { 0.2, -60.0f }, { loudSeconds, -10.0f }, { 0.25, -60.0f } })
            {
                auto part = pbtest::sine (1000.0, seconds, sr, juce::Decibels::decibelsToGain (dbfs));
                run (*dsp, part, x, 48);
            }
            return dsp->getDynamicOffset (0);
        };
        const float shortFixed = remaining (false, 0.02), shortAuto = remaining (true, 0.02);
        const float longFixed = remaining (false, 0.8), longAuto = remaining (true, 0.8);
        r.check (std::abs (shortAuto) < std::abs (shortFixed) * 0.7f && std::abs (longAuto) > std::abs (longFixed) * 1.5f,
                 T ("Auto-Release: 250 ms nach kurzer Spitze ") + pbtest::fmt (shortAuto) + " dB (fest " + pbtest::fmt (shortFixed)
                     + T ("), nach langer Passage ") + pbtest::fmt (longAuto) + " dB (fest " + pbtest::fmt (longFixed) + ")");

        // Ohne Dynamik ändern die neuen Schalter nichts (Bit für Bit), ein Sidechain ohne "Extern" auch nicht
        {
            Eq2Dsp::Settings plain;
            plain.bands[0] = band (Type::bell, 1000.0f, 6.0f, 1.0f);
            plain.bands[1] = band (Type::highShelf, 6000.0f, -3.0f);
            plain.bands[2] = dynBand (-6.0f, -30.0f);
            auto changed = plain;
            for (int b = 0; b < 2; ++b)
            {
                changed.bands[(size_t) b].below = true;
                changed.bands[(size_t) b].autoRelease = true;
                changed.bands[(size_t) b].external = true;
            }
            changed.linearQuality = 0;   // gilt nur linearphasig
            auto x = pbtest::noise (1.0, sr, 0.5f), y = x;
            auto sc = pbtest::noise (1.0, sr, 0.8f);
            Eq2Dsp a, b;
            a.prepare (sr, 512, 2);
            b.prepare (sr, 512, 2);
            run (a, x, plain);
            for (int start = 0; start < y.getNumSamples(); start += 512)
            {
                const int len = juce::jmin (512, y.getNumSamples() - start);
                pbtest::Buffer view (y.getArrayOfWritePointers(), 2, start, len);
                pbtest::Buffer scView (sc.getArrayOfWritePointers(), 2, start, len);
                b.process (view, changed, &scView);
            }
            bool identical = true;
            for (int ch = 0; ch < 2; ++ch)
                identical = identical && std::memcmp (x.getReadPointer (ch), y.getReadPointer (ch), sizeof (float) * (size_t) x.getNumSamples()) == 0;
            r.check (identical, T ("Neue Dynamik-Schalter an statischen Bändern, Sidechain ohne Extern: Ausgang Bit für Bit gleich"));
        }
    }

    //=== 1.1: Solo ===================================================================================
    {
        Eq2Dsp::Settings s;
        s.bands[0] = band (Type::bell, 1000.0f, 6.0f, 2.0f);
        s.solo = 0;
        const double centre = measureDb (s, 1000.0), low = measureDb (s, 100.0), high = measureDb (s, 10000.0);
        r.check (std::abs (centre - 6.0) < 0.1 && low < -20.0 && high < -20.0,
                 "Solo Bell: Mitte bleibt (" + pbtest::fmt ((float) centre) + " dB), 100 Hz " + pbtest::fmt ((float) low, 1)
                     + " dB, 10 kHz " + pbtest::fmt ((float) high, 1) + " dB");

        s.bands[0] = band (Type::lowCut, 200.0f, 0.0f, 0.707f, 3);
        r.check (measureDb (s, 200.0) > -5.0 && measureDb (s, 20.0) < -20.0 && measureDb (s, 5000.0) < -20.0, T ("Solo Low Cut: hört den Übergang an der Eckfrequenz"));

        Eq2Dsp::Settings a, b;
        a.bands[0] = band (Type::bell, 440.0f, 0.0f, 1.0f);
        b = a;
        b.solo = 0;
        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        auto x = pbtest::sine (2000.0, 0.6, sr, 0.25f);
        pbtest::Buffer p1 (x.getArrayOfWritePointers(), 2, 0, 9600);
        pbtest::Buffer p2 (x.getArrayOfWritePointers(), 2, 9600, 9600);
        pbtest::Buffer p3 (x.getArrayOfWritePointers(), 2, 19200, x.getNumSamples() - 19200);
        run (dsp, p1, a);
        run (dsp, p2, b);
        run (dsp, p3, a);
        const float steady = steadyStep (x, 0, 9000);
        r.check (pbtest::maxStep (x) < steady * 1.3f, T ("Solo an/aus überblendet (Schritt x") + pbtest::fmt (pbtest::maxStep (x) / steady) + ")");
    }

    //=== 1.1: Auto Gain ==============================================================================
    {
        const auto pinkChange = [] (const Eq2Dsp::Settings& s)
        {
            Eq2Dsp dsp;
            dsp.prepare (sr, 512, 2);
            juce::Random rng (11);
            pbtest::Buffer in (2, (int) (3.0 * sr));
            double b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;   // rosa Rauschen (P. Kellet)
            for (int i = 0; i < in.getNumSamples(); ++i)
            {
                const double w = rng.nextDouble() * 2.0 - 1.0;
                b0 = 0.99886 * b0 + w * 0.0555179; b1 = 0.99332 * b1 + w * 0.0750759; b2 = 0.96900 * b2 + w * 0.1538520;
                b3 = 0.86650 * b3 + w * 0.3104856; b4 = 0.55000 * b4 + w * 0.5329522; b5 = -0.7616 * b5 - w * 0.0168980;
                const double pink = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362) * 0.05;
                b6 = w * 0.115926;
                in.setSample (0, i, (float) pink);
                in.setSample (1, i, (float) pink);
            }
            auto out = in;
            run (dsp, out, s);
            const int start = (int) sr;
            return pbtest::rmsDb (out, start) - pbtest::rmsDb (in, start);
        };

        Eq2Dsp::Settings s;
        s.bands[0] = band (Type::bell, 1000.0f, 9.0f, 0.5f);
        s.bands[1] = band (Type::highShelf, 6000.0f, 4.0f);
        const float without = pinkChange (s);
        s.autoGain = true;
        const float with = pinkChange (s);
        r.check (without > 3.0f && std::abs (with) < 1.0f,
                 "Auto Gain: rosa Rauschen ohne " + pbtest::fmt (without, 1) + " dB, mit " + pbtest::fmt (with, 1) + " dB lauter");

        Eq2Dsp::Settings a, b;
        a.bands[0] = band (Type::bell, 440.0f, 12.0f, 1.0f);
        b = a;
        b.autoGain = true;
        jump (a, b, "Auto Gain einschalten geglättet");
    }

    //=== 1.1: Pan, Phase drehen ======================================================================
    {
        Eq2Dsp::Settings s;
        s.pan = 1.0f;
        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        auto x = pbtest::noise (0.5, sr, 0.5f);
        auto y = x;
        run (dsp, y, s);
        r.check (pbtest::peak (y, 0, -1, 0) == 0.0f && std::abs (pbtest::rmsDb (y, 0, -1, 1) - pbtest::rmsDb (x, 0, -1, 1)) < 0.01f,
                 "Pan ganz rechts: links stumm, rechts unverändert");

        s.pan = -0.5f;
        Eq2Dsp dsp2;
        dsp2.prepare (sr, 512, 2);
        y = x;
        run (dsp2, y, s);
        const float rightDb = pbtest::rmsDb (y, 0, -1, 1) - pbtest::rmsDb (x, 0, -1, 1);
        r.check (pbtest::near (rightDb, -6.02f, 0.05f) && std::abs (pbtest::rmsDb (y, 0, -1, 0) - pbtest::rmsDb (x, 0, -1, 0)) < 0.01f,
                 "Pan halb links: rechts " + pbtest::fmt (rightDb) + " dB, links unverändert");

        Eq2Dsp::Settings inv;
        inv.invert = true;
        Eq2Dsp dsp3;
        dsp3.prepare (sr, 512, 2);
        y = x;
        run (dsp3, y, inv);
        float diff = 0.0f;
        for (int ch = 0; ch < 2; ++ch)
            for (int i = 0; i < x.getNumSamples(); ++i)
                diff = juce::jmax (diff, std::abs (y.getSample (ch, i) + x.getSample (ch, i)));
        r.check (diff < 1.0e-6f, "Phase drehen: Ausgang = -Eingang");

        Eq2Dsp::Settings a, b;
        b.invert = true;
        jump (a, b, "Phase drehen geblendet (über 0)");
        a.pan = 0.0f;
        b = a;
        b.pan = 1.0f;
        jump (a, b, "Pan-Sprung geglättet");
    }

    //=== 1.1: Linearphasig ===========================================================================
    {
        const int expectedLatency = LinearPhase::lengthFor (sr) / 2;

        Eq2Dsp::Settings flat;
        flat.linearPhase = true;
        {
            Eq2Dsp dsp;
            dsp.prepare (sr, 512, 2);
            settle (dsp, flat);
            auto x = pbtest::impulse (16384, 0);
            run (dsp, x, flat);
            r.check (dsp.getLatency() == expectedLatency && pbtest::indexOfPeak (x) == expectedLatency
                         && pbtest::near (x.getSample (0, expectedLatency), 1.0f, 1.0e-3f),
                     "Linearphasig, flach: Latenz " + juce::String (dsp.getLatency()) + " Samples gemeldet, Impuls bei "
                         + juce::String (pbtest::indexOfPeak (x)) + " (" + pbtest::fmt ((float) dsp.getLatency() / 48.0f, 1) + " ms)");
        }

        Eq2Dsp::Settings s = flat;
        s.bands[0] = band (Type::bell, 1000.0f, 9.0f, 1.5f);
        s.bands[1] = band (Type::lowCut, 80.0f, 0.0f, 0.707f, 3);
        s.bands[2] = band (Type::highShelf, 8000.0f, -6.0f);
        {
            Eq2Dsp dsp;
            dsp.prepare (sr, 512, 2);
            r.check (settle (dsp, s), "Linearphasig: FIR wird im Hintergrund gerechnet und übernommen");
            auto x = pbtest::impulse (16384, 0);
            run (dsp, x, s);
            // Symmetrie um die Mitte = lineare Phase
            float asym = 0.0f, energy = 0.0f;
            for (int k = 1; k < expectedLatency; ++k)
            {
                asym = juce::jmax (asym, std::abs (x.getSample (0, expectedLatency + k) - x.getSample (0, expectedLatency - k)));
                energy = juce::jmax (energy, std::abs (x.getSample (0, expectedLatency + k)));
            }
            r.check (asym < 1.0e-4f && pbtest::indexOfPeak (x) == expectedLatency,
                     "Linearphasig: Impulsantwort symmetrisch um Sample " + juce::String (expectedLatency) + " (max. Abweichung "
                         + juce::String (asym, 7) + ")");
        }

        double worst = 0.0;
        bool ok = true;
        for (double hz : { 60.0, 80.0, 120.0, 250.0, 500.0, 800.0, 1000.0, 1300.0, 2000.0, 5000.0, 8000.0, 12000.0 })
        {
            const double soll = referenceDb (s.bands[0], hz) + referenceDb (s.bands[1], hz) + referenceDb (s.bands[2], hz);
            const double measured = measureDb (s, hz);
            const double tol = hz < 100.0 ? 0.5 : 0.15;
            worst = juce::jmax (worst, std::abs (measured - soll));
            if (std::abs (measured - soll) > tol)
            {
                ok = false;
                std::printf ("         linear bei %.0f Hz: gemessen %.2f dB, soll %.2f dB\n", hz, measured, soll);
            }
        }
        r.check (ok, "Linearphasig: Frequenzgang = Sollkurve (Bell, Low Cut 24 dB, High Shelf; max. "
                         + pbtest::fmt ((float) worst, 3) + " dB)");

        Eq2Dsp::Settings ms = flat;
        ms.bands[0] = band (Type::bell, 1000.0f, 12.0f, 1.0f, 1, Channel::side);
        {
            auto dsp = std::make_unique<Eq2Dsp>();
            dsp->prepare (sr, 512, 2);
            settle (*dsp, ms);
            auto in = pbtest::sine (1000.0, 0.8, sr, 0.25f);
            in.applyGain (1, 0, in.getNumSamples(), -1.0f);
            auto out = in;
            run (*dsp, out, ms);
            const int start = 24000, len = out.getNumSamples() - start;
            const float sideGain = pbtest::toDb (pbtest::magnitudeAt (out, 1000.0, sr, 0, start, len))
                                 - pbtest::toDb (pbtest::magnitudeAt (in, 1000.0, sr, 0, start, len));
            r.check (pbtest::near (sideGain, 12.0f, 0.15f), "Linearphasig, Band auf Seite: " + pbtest::fmt (sideGain) + " dB auf der Seite");
        }

        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        settle (dsp, s);
        auto quiet = pbtest::silence (1.0, sr);
        run (dsp, quiet, s);
        auto loud = pbtest::noise (1.0, sr, 1.0f);
        run (dsp, loud, s);
        r.check (pbtest::peak (quiet) == 0.0f && pbtest::allFinite (loud), "Linearphasig: Stille bleibt still, keine ungültigen Werte");

        Eq2Dsp::Settings back = s;
        back.linearPhase = false;
        auto x = pbtest::impulse (4096, 0);
        Eq2Dsp dsp2;
        dsp2.prepare (sr, 512, 2);
        run (dsp2, x, back);
        r.check (dsp2.getLatency() == 0 && pbtest::indexOfPeak (x) == 0, "Standard bleibt Null-Latenz: Latenz 0, Impuls bei Sample 0");
    }

    //=== 1.2: Linearphasig - Qualitätsstufen ========================================================
    {
        const char* names[] = { "Niedrig", "Mittel", "Hoch", "Maximal" };
        r.check (LinearPhase::lengthFor (sr) == LinearPhase::lengthFor (sr, LinearPhase::defaultQuality) && LinearPhase::lengthFor (sr) == 8192,
                 "Standardstufe Hoch = bisherige Filterlänge (8192 bei 48 kHz)");

        // eine DSP-Instanz, Stufe im laufenden Betrieb gewechselt: gemeldete Latenz = gemessene, Phase linear (symmetrisch)
        Eq2Dsp dsp;
        dsp.prepare (sr, 512, 2);
        for (int q : { 2, 0, 3, 1 })
        {
            Eq2Dsp::Settings s;
            s.linearPhase = true;
            s.linearQuality = q;
            s.bands[0] = band (Type::bell, 1000.0f, 9.0f, 1.5f);
            s.bands[1] = band (Type::lowCut, 120.0f, 0.0f, 0.707f, 3);
            const bool settled = settle (dsp, s);
            dsp.reset();
            const int expected = LinearPhase::lengthFor (sr, q) / 2;
            auto x = pbtest::impulse (expected * 2 + 4096, 0);
            run (dsp, x, s);
            float asym = 0.0f;
            for (int k = 1; k < expected; ++k)
                asym = juce::jmax (asym, std::abs (x.getSample (0, expected + k) - x.getSample (0, expected - k)));
            const double atBell = measureDb (s, 1000.0);
            r.check (settled && dsp.getLatency() == expected && pbtest::indexOfPeak (x) == expected && asym < 1.0e-4f
                         && std::abs (atBell - 9.0) < 0.15,
                     T ("Linearphasig ") + names[q] + ": Latenz " + juce::String (dsp.getLatency()) + " gemeldet, Impuls bei "
                         + juce::String (pbtest::indexOfPeak (x)) + " (" + pbtest::fmt ((float) expected / 48.0f, 1) + T (" ms), Asymmetrie ")
                         + juce::String (asym, 7) + ", Bell " + pbtest::fmt ((float) atBell) + " dB");
        }
    }

    //--- Range-Linie in der Anzeige (Rechnung aus RangeHandle.h, die EqDisplay benutzt) ----------------
    {
        namespace rh = eq2::rangeHandle;
        // Punkt bei (500, 200), 16 px je dB (±12-dB-Ansicht), Range -5 dB -> Endpunkt 80 px darunter
        const float px = 500.0f, py = 200.0f, dbPerPx = 1.0f / 16.0f, handle = py + 5.0f * 16.0f;
        r.check (rh::grabs (px + 2.0f, handle, px, py, handle) && rh::grabs (px - 4.0f, handle + 4.0f, px, py, handle)
                     && rh::grabs (px + 1.0f, py + 40.0f, px, py, handle),
                 "Range-Linie: Endpunkt und Linie sind greifbar");
        r.check (! rh::grabs (px, py + 3.0f, px, py, handle) && ! rh::grabs (px + 6.0f, py - 4.0f, px, py, handle),
                 "Range-Linie: auf dem Bandpunkt gewinnt der Punkt (Frequenz/Gain ziehen wie bisher)");
        r.check (! rh::grabs (px + 20.0f, handle, px, py, handle) && ! rh::grabs (px, handle + 12.0f, px, py, handle),
                 "Range-Linie: daneben greift nichts");
        r.check (! rh::grabs (px, py + 4.0f, px, py, py + 4.0f), "Range-Linie: kleine Range unter dem Punkt -> Punkt gewinnt");

        const float up = rh::dragged (-5.0f, -32.0f, dbPerPx, false, -24.0f, 24.0f);
        const float down = rh::dragged (-5.0f, 48.0f, dbPerPx, false, -24.0f, 24.0f);
        const float fine = rh::dragged (-5.0f, -32.0f, dbPerPx, true, -24.0f, 24.0f);
        r.check (pbtest::near (up, -3.0f, 1.0e-4f) && pbtest::near (down, -8.0f, 1.0e-4f),
                 "Range-Linie ziehen: 32 px hoch = +2 dB (" + pbtest::fmt (up) + "), 48 px runter = -3 dB (" + pbtest::fmt (down) + ")");
        r.check (pbtest::near (fine, -4.5f, 1.0e-4f), "Range-Linie mit Shift: Weg geviertelt (" + pbtest::fmt (fine) + " dB)");
        r.check (rh::dragged (-5.0f, 2000.0f, dbPerPx, false, -24.0f, 24.0f) == -24.0f
                     && rh::dragged (-5.0f, -2000.0f, dbPerPx, false, -24.0f, 24.0f) == 24.0f,
                 "Range-Linie ziehen: auf -24..+24 dB begrenzt");
    }

    return report.finish();
}
