#pragma once

#include <juce_audio_basics/juce_audio_basics.h>
#include <array>
#include <atomic>
#include <complex>
#include <memory>

class LinearPhase;

/** DSP von PB EQ 2 - ohne JUCE-Processor, damit der Test ihn direkt messen kann.

    Bis zu 12 Bänder. Jedes Band: Typ, Frequenz, Gain, Q, Steilheit (Cut-Filter), Kanal (Stereo / Mitte / Seite),
    optional Dynamik (Range, Threshold, Attack, Release, Auto-Release, Auslöser über/unter, Detektion im Band oder am
    externen Sidechain; Latenz 0). Verarbeitet wird bei Stereo im Mitte/Seite-Bereich - ein
    Stereo-Band wirkt auf beide, das ist für lineare Filter dasselbe wie auf Links und Rechts.

    Zwei Modi:
      - Null-Latenz (Standard): minimalphasige IIR-Filter, Latenz 0.
      - Linearphasig: die statische Kurve als FIR (Faltung, Latenz = halbe Filterlänge, wird gemeldet; vier
        Qualitätsstufen von ca. 43 bis 340 ms Filterlänge);
        der dynamische Anteil der Bänder läuft weiter als IIR dahinter.

    Danach: Solo (hört nur den Bereich eines Bandes), Auto Gain, Ausgang, Pan, Phase drehen.

    Glättung: Frequenz, Gain, Q, Stärke, Ausgang, Pan gleiten (30 ms); Typ-, Steilheits- und Kanalwechsel sowie
    An/Aus blenden das Band kurz aus und wieder ein (je 12 ms); Phase drehen blendet über 0; nichts knackt. */
class Eq2Dsp
{
public:
    Eq2Dsp();
    ~Eq2Dsp();

    static constexpr int maxBands = 12;

    enum class Type { bell, lowShelf, highShelf, lowCut, highCut, notch, bandPass };
    enum class Channel { stereo, mid, side };

    /** Steilheiten der Cut-Filter in dB/Oktave (Index = Parameterwert). */
    static constexpr std::array<int, 8> slopes { 6, 12, 18, 24, 36, 48, 72, 96 };

    static bool hasGain (Type t) noexcept  { return t == Type::bell || t == Type::lowShelf || t == Type::highShelf; }
    static bool hasSlope (Type t) noexcept { return t == Type::lowCut || t == Type::highCut; }

    struct Band
    {
        bool used = false;    // Band ist angelegt
        bool on = true;       // Band ist eingeschaltet (aus = angelegt, wirkt aber nicht)
        Type type = Type::bell;
        float freqHz = 1000.0f;
        float gainDb = 0.0f;
        float q = 0.707f;
        int slope = 1;        // Index in slopes
        Channel channel = Channel::stereo;

        // Dynamik (nur Bell/Shelf): über (bzw. unter) dem Threshold bewegt sich der Gain um bis zu 'rangeDb' (2:1)
        bool dynamic = false;
        float rangeDb = -6.0f;
        float thresholdDb = -24.0f;
        float attackMs = 10.0f;
        float releaseMs = 120.0f;
        bool below = false;         // Auslöser: false = über dem Threshold, true = unter dem Threshold
        bool autoRelease = false;   // Release passt sich an: kurze Spitzen schneller (x0,4), lange Phasen langsamer (bis x2,5)
        bool external = false;      // Detektion am externen Sidechain statt im Band selbst (ohne Sidechain: im Band)

        bool active() const noexcept { return used && on; }
        bool isDynamic() const noexcept { return active() && dynamic && hasGain (type); }
    };

    struct Settings
    {
        std::array<Band, maxBands> bands;
        float scale = 1.0f;       // Stärke: Faktor für alle Gains (0..2)
        float outputDb = 0.0f;
        bool autoGain = false;
        float pan = 0.0f;         // -1 (links) .. +1 (rechts), Balance
        bool invert = false;      // Phase drehen (beide Kanäle)
        bool linearPhase = false;
        int linearQuality = 2;    // Linearphasig: 0 Niedrig, 1 Mittel, 2 Hoch (Standard), 3 Maximal - längeres FIR, mehr Latenz
        int solo = -1;            // Band, das allein zu hören ist (-1 = keins)
    };

    void prepare (double sampleRate, int maxBlockSize, int numChannels);
    void reset();

    /** Verarbeitet den Block an Ort und Stelle (1 oder 2 Kanäle). 'sidechain' (optional, 1 oder 2 Kanäle, mindestens
        so lang) speist die Detektion der Bänder mit 'external'; linearphasig wird er um die Latenz verzögert. */
    void process (juce::AudioBuffer<float>&, const Settings&, const juce::AudioBuffer<float>* sidechain = nullptr);

    /** Latenz in Samples (0 im Null-Latenz-Modus). */
    int getLatency() const noexcept { return latency; }

    /** Linearphasig: Ist das FIR auf dem Stand der letzten Einstellungen (inkl. Überblendung)? Für Tests. */
    bool isLinearPhaseSettled() const;

    /** Aktuelle dynamische Gain-Änderung je Band in dB (für die Anzeige, jeder Thread). */
    float getDynamicOffset (int band) const noexcept { return dynamicShown[(size_t) band].load (std::memory_order_relaxed); }

    /** Aktueller Auto-Gain-Ausgleich in dB (für die Anzeige). */
    float getAutoGainDb() const noexcept { return autoGainShown.load (std::memory_order_relaxed); }

    //--- Frequenzgang (exakt dieselben Formeln wie die Verarbeitung) -----------------------
    /** Komplexer Frequenzgang eines Bandes bei gegebenem (schon skaliertem) Gain. */
    static std::complex<double> bandResponse (const Band&, double gainDb, double hz, double sampleRate);

    /** Pegel in dB aller aktiven Bänder, die auf 'channel' wirken (mid: Stereo+Mitte, side: Stereo+Seite),
        statisch (ohne Dynamik), inklusive Stärke und Ausgang (ohne Auto Gain). */
    static double responseDb (const Settings&, Channel channel, double hz, double sampleRate);

    /** Betrag (linear) eines Bandes an vielen Frequenzen auf einmal - für die Anzeige (Koeffizienten nur einmal). */
    static void bandMagnitudes (const Band&, double gainDb, double sampleRate, const double* hz, int count, double* magnitudes);

    /** Betrag der statischen Kurve (ohne Ausgang) für einen Kanal an vielen Frequenzen. */
    static void curveMagnitudes (const Settings&, Channel, double sampleRate, const double* hz, int count, double* magnitudes);

    /** Auto Gain: Ausgleich in dB, damit die Kurve im Mittel (rosa gewichtet, 20 Hz - 20 kHz) 0 dB hat. */
    static double autoGainDb (const Settings&, bool stereo, double sampleRate);

    /** Gleiche statische Kurve? (Bänder ohne Dynamik-Einstellungen, Stärke) */
    static bool sameCurve (const Settings&, const Settings&);

private:
    //==============================================================================
    /** Filterabschnitt 2. Ordnung (TPT-Zustandsvariablenfilter) oder 1. Ordnung (TPT-Einpol). */
    struct Section
    {
        enum class Mode { lowpass, highpass, bandpass, notch, peak, lowShelf, highShelf, lowpass1, highpass1 };

        void set (Mode, double hz, double q, double gainDb, double sampleRate) noexcept;
        std::complex<double> response (double hz, double sampleRate) const noexcept;

        void reset() noexcept { for (auto& s : state) s = { 0.0, 0.0 }; }

        double process (int ch, double x) noexcept
        {
            auto& st = state[(size_t) ch];
            if (firstOrder)
            {
                // TPT-Einpol: v = (x - s) * G, lp = v + s, s = lp + v
                const double v = (x - st[0]) * a1;
                const double lp = v + st[0];
                st[0] = lp + v;
                return m0 * x + m2 * lp;
            }
            const double v3 = x - st[1];
            const double v1 = a1 * st[0] + a2 * v3;
            const double v2 = st[1] + a2 * st[0] + a3 * v3;
            st[0] = 2.0 * v1 - st[0];
            st[1] = 2.0 * v2 - st[1];
            return m0 * x + m1 * v1 + m2 * v2;
        }

        bool firstOrder = false;
        double g = 0.0, k = 1.0, a1 = 1.0, a2 = 0.0, a3 = 0.0, m0 = 1.0, m1 = 0.0, m2 = 0.0;
        std::array<std::array<double, 2>, 2> state {};
    };

    /** Zerlegt ein Band in Abschnitte (Cut-Filter: Butterworth-Kaskade, Q wirkt auf den letzten Abschnitt). */
    static int buildSections (const Band&, double freqHz, double gainDb, double q, double sampleRate, Section* out);

    /** Filter, das den Bereich eines Bandes heraushört (Solo) bzw. misst (Dynamik). */
    static void setListenFilter (Section&, Type, double freqHz, double q, double sampleRate);

    struct BandState
    {
        // was gerade verarbeitet wird (Struktur) - wechselt nur, wenn das Band ausgeblendet ist
        Type type = Type::bell;
        int slope = 1;
        Channel channel = Channel::stereo;

        juce::SmoothedValue<float, juce::ValueSmoothingTypes::Multiplicative> freq { 1000.0f }, q { 0.707f };
        juce::SmoothedValue<float> gain { 0.0f };    // statischer Gain (im IIR; linearphasig 0)
        juce::SmoothedValue<float> fade { 0.0f };    // 0 = Band wirkt nicht, 1 = voll

        std::array<Section, 8> sections;
        int numSections = 0;

        // Dynamik
        Section detector;
        double envelope = 0.0;
        float offsetDb = 0.0f;
        double activeSeconds = 0.0;   // Auto-Release: wie lange das Band schon arbeitet

        void resetFilters() noexcept { for (auto& s : sections) s.reset(); detector.reset(); envelope = 0.0; offsetDb = 0.0f; activeSeconds = 0.0; }
    };

    void updateCoefficients (BandState&);

    double sampleRate = 44100.0;
    int channels = 2;
    bool fresh = true;   // erster Block nach prepare/reset bzw. Moduswechsel: Werte direkt übernehmen
    bool linearMode = false;
    int latency = 0;
    std::array<BandState, maxBands> state;
    std::array<std::atomic<float>, maxBands> dynamicShown {};

    // Solo
    Section soloFilter;
    juce::SmoothedValue<float> soloFade { 0.0f };
    int soloBand = -1;

    // Auto Gain
    Settings lastCurve;
    bool lastCurveValid = false;
    float autoGain = 0.0f;
    std::atomic<float> autoGainShown { 0.0f };

    // Ausgang
    juce::SmoothedValue<float> output { 1.0f }, panLeft { 1.0f }, panRight { 1.0f }, polarity { 1.0f };

    // Sidechain (Mitte/Seite) und seine Verzögerung um die Latenz (linearphasig)
    static constexpr int scDelaySize = 1 << 17;
    juce::AudioBuffer<float> scBuffer, scDelay;
    int scWrite = 0;

    std::unique_ptr<LinearPhase> linear;
};
