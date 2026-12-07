#include "Eq2Dsp.h"
#include "LinearPhase.h"

namespace
{
    constexpr double pi = 3.14159265358979323846;
    constexpr int subBlock = 16;           // Koeffizienten werden alle 16 Samples nachgeführt
    constexpr double smoothSeconds = 0.03, fadeSeconds = 0.012, polaritySeconds = 0.02;

    double clampHz (double hz, double sr) { return juce::jlimit (5.0, 0.49 * sr, hz); }
}

Eq2Dsp::Eq2Dsp() : linear (std::make_unique<LinearPhase>()) {}
Eq2Dsp::~Eq2Dsp() = default;

//==============================================================================
void Eq2Dsp::Section::set (Mode mode, double hz, double q, double gainDb, double sr) noexcept
{
    hz = clampHz (hz, sr);
    q = juce::jlimit (0.025, 60.0, q);
    const double A = std::pow (10.0, gainDb / 40.0);

    g = std::tan (pi * hz / sr);
    k = 1.0 / q;
    m0 = 0.0; m1 = 0.0; m2 = 0.0;
    firstOrder = mode == Mode::lowpass1 || mode == Mode::highpass1;

    switch (mode)
    {
        case Mode::lowpass:   m2 = 1.0; break;
        case Mode::highpass:  m0 = 1.0; m1 = -k; m2 = -1.0; break;
        case Mode::bandpass:  m1 = k; break;                                     // Spitze 0 dB
        case Mode::notch:     m0 = 1.0; m1 = -k; break;
        case Mode::peak:      k = 1.0 / (q * A); m0 = 1.0; m1 = k * (A * A - 1.0); break;
        case Mode::lowShelf:  g /= std::sqrt (A); m0 = 1.0; m1 = k * (A - 1.0); m2 = A * A - 1.0; break;
        case Mode::highShelf: g *= std::sqrt (A); m0 = A * A; m1 = k * (1.0 - A) * A; m2 = 1.0 - A * A; break;
        case Mode::lowpass1:  m2 = 1.0; break;
        case Mode::highpass1: m0 = 1.0; m2 = -1.0; break;
    }

    if (firstOrder)
    {
        a1 = g / (1.0 + g);
        return;
    }

    a1 = 1.0 / (1.0 + g * (g + k));
    a2 = g * a1;
    a3 = g * a2;
}

std::complex<double> Eq2Dsp::Section::response (double hz, double sr) const noexcept
{
    // Bilinear-Transformation: digitale Frequenz -> analoge, normiert auf die (vorverzerrte) Eckfrequenz
    const std::complex<double> s (0.0, std::tan (pi * std::fmin (hz, 0.4999 * sr) / sr) / g);

    if (firstOrder)
        return m0 + m2 / (s + 1.0);

    const auto d = s * s + k * s + 1.0;
    return m0 + m1 * (s / d) + m2 * (1.0 / d);
}

int Eq2Dsp::buildSections (const Band& band, double hz, double gainDb, double q, double sr, Section* out)
{
    using M = Section::Mode;

    switch (band.type)
    {
        case Type::bell:      out[0].set (M::peak, hz, q, gainDb, sr); return 1;
        case Type::lowShelf:  out[0].set (M::lowShelf, hz, q, gainDb, sr); return 1;
        case Type::highShelf: out[0].set (M::highShelf, hz, q, gainDb, sr); return 1;
        case Type::notch:     out[0].set (M::notch, hz, q, 0.0, sr); return 1;
        case Type::bandPass:  out[0].set (M::bandpass, hz, q, 0.0, sr); return 1;
        case Type::lowCut:
        case Type::highCut:   break;
    }

    // Butterworth der Ordnung n als Kaskade; Q (Standard 0,707) hebt/senkt die Resonanz des letzten Paares
    const bool high = band.type == Type::lowCut;   // Low Cut = Hochpass
    const int n = slopes[(size_t) juce::jlimit (0, (int) slopes.size() - 1, band.slope)] / 6;
    const int pairs = n / 2;
    int count = 0;

    if (n % 2 == 1)
        out[count++].set (high ? M::highpass1 : M::lowpass1, hz, 0.707, 0.0, sr);

    for (int p = 1; p <= pairs; ++p)
    {
        const double theta = (n % 2 == 0) ? (2 * p - 1) * pi / (2.0 * n) : p * pi / n;
        double sectionQ = 1.0 / (2.0 * std::cos (theta));
        if (p == pairs)
            sectionQ *= q / std::sqrt (0.5);
        out[count++].set (high ? M::highpass : M::lowpass, hz, sectionQ, 0.0, sr);
    }

    return count;
}

void Eq2Dsp::setListenFilter (Section& s, Type type, double hz, double q, double sr)
{
    using M = Section::Mode;
    switch (type)
    {
        case Type::lowShelf:  s.set (M::lowpass, hz, 0.707, 0.0, sr); break;    // was der Shelf bearbeitet
        case Type::highShelf: s.set (M::highpass, hz, 0.707, 0.0, sr); break;
        case Type::lowCut:                                                       // Übergang an der Eckfrequenz
        case Type::highCut:   s.set (M::bandpass, hz, 0.707, 0.0, sr); break;
        case Type::bell:
        case Type::notch:
        case Type::bandPass:  s.set (M::bandpass, hz, juce::jmax (0.3, q), 0.0, sr); break;
    }
}

std::complex<double> Eq2Dsp::bandResponse (const Band& band, double gainDb, double hz, double sr)
{
    std::array<Section, 8> sections;
    const int count = buildSections (band, band.freqHz, gainDb, band.q, sr, sections.data());

    std::complex<double> h (1.0, 0.0);
    for (int i = 0; i < count; ++i)
        h *= sections[(size_t) i].response (hz, sr);
    return h;
}

void Eq2Dsp::bandMagnitudes (const Band& band, double gainDb, double sr, const double* hz, int count, double* magnitudes)
{
    std::array<Section, 8> sections;
    const int numSections = buildSections (band, band.freqHz, gainDb, band.q, sr, sections.data());

    for (int i = 0; i < count; ++i)
    {
        std::complex<double> h (1.0, 0.0);
        for (int k = 0; k < numSections; ++k)
            h *= sections[(size_t) k].response (hz[i], sr);
        magnitudes[i] = std::abs (h);
    }
}

void Eq2Dsp::curveMagnitudes (const Settings& s, Channel channel, double sr, const double* hz, int count, double* magnitudes)
{
    if (channel == Channel::stereo)
        channel = Channel::mid;

    std::fill (magnitudes, magnitudes + count, 1.0);
    std::vector<double> band ((size_t) count);
    for (const auto& b : s.bands)
    {
        if (! b.active() || ! (b.channel == Channel::stereo || b.channel == channel))
            continue;
        bandMagnitudes (b, hasGain (b.type) ? b.gainDb * s.scale : 0.0, sr, hz, count, band.data());
        for (int i = 0; i < count; ++i)
            magnitudes[i] *= band[(size_t) i];
    }
}

double Eq2Dsp::responseDb (const Settings& s, Channel channel, double hz, double sr)
{
    double magnitude = 1.0;
    curveMagnitudes (s, channel, sr, &hz, 1, &magnitude);
    return 20.0 * std::log10 (juce::jmax (1.0e-10, magnitude)) + s.outputDb;
}

double Eq2Dsp::autoGainDb (const Settings& s, bool stereo, double sr)
{
    // 48 Punkte, logarithmisch 20 Hz - 20 kHz (gleich viele je Oktave = rosa gewichtet), Mittel der Leistung
    constexpr int points = 48;
    std::array<double, points> hz {}, mag {};
    for (int i = 0; i < points; ++i)
        hz[(size_t) i] = juce::jmin (0.45 * sr, 20.0 * std::pow (1000.0, i / (points - 1.0)));

    double power = 0.0;
    int count = 0;
    for (auto ch : { Channel::mid, Channel::side })
    {
        if (ch == Channel::side && ! stereo)
            break;
        curveMagnitudes (s, ch, sr, hz.data(), points, mag.data());
        for (auto m : mag)
            power += m * m;
        count += points;
    }
    return juce::jlimit (-24.0, 24.0, -10.0 * std::log10 (juce::jmax (1.0e-12, power / count)));
}

bool Eq2Dsp::sameCurve (const Settings& a, const Settings& b)
{
    if (a.scale != b.scale)
        return false;
    for (size_t i = 0; i < a.bands.size(); ++i)
    {
        const auto& x = a.bands[i];
        const auto& y = b.bands[i];
        if (x.active() != y.active())
            return false;
        if (! x.active())
            continue;
        if (x.type != y.type || x.freqHz != y.freqHz || x.q != y.q || x.channel != y.channel
            || (hasGain (x.type) && x.gainDb != y.gainDb) || (hasSlope (x.type) && x.slope != y.slope))
            return false;
    }
    return true;
}

//==============================================================================
void Eq2Dsp::prepare (double sr, int maxBlockSize, int numChannels)
{
    sampleRate = sr;
    channels = juce::jlimit (1, 2, numChannels);

    for (auto& st : state)
    {
        st.freq.reset (sr, smoothSeconds);
        st.q.reset (sr, smoothSeconds);
        st.gain.reset (sr, smoothSeconds);
        st.fade.reset (sr, fadeSeconds);
    }
    soloFade.reset (sr, fadeSeconds);
    output.reset (sr, smoothSeconds);
    panLeft.reset (sr, smoothSeconds);
    panRight.reset (sr, smoothSeconds);
    polarity.reset (sr, polaritySeconds);

    scBuffer.setSize (2, juce::jmax (1, maxBlockSize));
    scDelay.setSize (2, scDelaySize);

    linear->prepare (sr, maxBlockSize);
    reset();
}

void Eq2Dsp::reset()
{
    for (auto& st : state)
    {
        st.resetFilters();
        st.fade.setCurrentAndTargetValue (0.0f);
    }
    soloFilter.reset();
    soloFade.setCurrentAndTargetValue (0.0f);
    soloBand = -1;
    lastCurveValid = false;
    scDelay.clear();
    scWrite = 0;
    linear->reset();
    fresh = true;
}

bool Eq2Dsp::isLinearPhaseSettled() const { return linear->settled(); }

void Eq2Dsp::updateCoefficients (BandState& st)
{
    Band b;
    b.type = st.type;
    b.slope = st.slope;
    st.numSections = buildSections (b, st.freq.getCurrentValue(), st.gain.getCurrentValue() + st.offsetDb, st.q.getCurrentValue(),
                                    sampleRate, st.sections.data());
    setListenFilter (st.detector, st.type, st.freq.getCurrentValue(), st.q.getCurrentValue(), sampleRate);
}

void Eq2Dsp::process (juce::AudioBuffer<float>& buffer, const Settings& s, const juce::AudioBuffer<float>* sidechain)
{
    juce::ScopedNoDenormals noDenormals;

    const int numChannels = juce::jmin (2, buffer.getNumChannels());
    const int numSamples = buffer.getNumSamples();
    if (numChannels == 0 || numSamples == 0)
        return;

    // Moduswechsel: Latenz ändert sich, alles neu einrasten
    if (s.linearPhase != linearMode)
    {
        linearMode = s.linearPhase;
        linear->reset();
        for (auto& st : state)
            st.resetFilters();
        fresh = true;
    }
    if (linearMode)
        linear->request (s);
    latency = linearMode ? linear->latency() : 0;

    const bool first = fresh;

    // Zielwerte je Band. Linearphasig wirkt im IIR nur noch der dynamische Anteil der Dynamik-Bänder.
    struct Target { float freq, gain, q, fade; bool structureChanged; };
    std::array<Target, maxBands> targets;

    for (int b = 0; b < maxBands; ++b)
    {
        const auto& band = s.bands[(size_t) b];
        auto& st = state[(size_t) b];

        auto& t = targets[(size_t) b];
        t.freq = (float) juce::jlimit (5.0, 0.49 * sampleRate, (double) band.freqHz);
        t.gain = hasGain (band.type) && ! linearMode ? band.gainDb * s.scale : 0.0f;
        t.q = juce::jlimit (0.025f, 60.0f, band.q);
        t.fade = band.active() && (! linearMode || band.isDynamic()) ? 1.0f : 0.0f;
        t.structureChanged = band.type != st.type || band.channel != st.channel
                          || (hasSlope (band.type) && band.slope != st.slope);

        if (fresh || st.fade.getCurrentValue() <= 0.0f)
        {
            // stumm: alles direkt übernehmen, Filter leeren
            const bool wasSilent = st.fade.getCurrentValue() <= 0.0f;
            st.type = band.type;
            st.slope = band.slope;
            st.channel = band.channel;
            st.freq.setCurrentAndTargetValue (t.freq);
            st.gain.setCurrentAndTargetValue (t.gain);
            st.q.setCurrentAndTargetValue (t.q);
            if (wasSilent || t.structureChanged)
                st.resetFilters();
            if (fresh)
                st.fade.setCurrentAndTargetValue (t.fade);
            else
                st.fade.setTargetValue (t.fade);
            t.structureChanged = false;
            updateCoefficients (st);
            continue;
        }

        st.freq.setTargetValue (t.freq);
        st.gain.setTargetValue (t.gain);
        st.q.setTargetValue (t.q);
        st.fade.setTargetValue (t.structureChanged ? 0.0f : t.fade);
    }
    fresh = false;

    // Solo
    const int wantSolo = (s.solo >= 0 && s.solo < maxBands && s.bands[(size_t) s.solo].used) ? s.solo : -1;
    if (wantSolo >= 0 && wantSolo != soloBand)
    {
        if (soloBand < 0 || soloFade.getCurrentValue() <= 0.0f)
            soloFilter.reset();
        soloBand = wantSolo;
    }
    soloFade.setTargetValue (wantSolo >= 0 ? 1.0f : 0.0f);

    // Stereo -> Mitte/Seite
    float* data[2] = { buffer.getWritePointer (0), numChannels > 1 ? buffer.getWritePointer (1) : nullptr };
    if (numChannels == 2)
        for (int i = 0; i < numSamples; ++i)
        {
            const float l = data[0][i], r = data[1][i];
            data[0][i] = 0.5f * (l + r);
            data[1][i] = 0.5f * (l - r);
        }

    if (linearMode)
        linear->process (buffer, numChannels);

    // Externer Sidechain -> Mitte/Seite (mono: dasselbe Signal für beide), linearphasig um die Latenz verzögert,
    // damit er zum (verzögerten) Hauptsignal passt
    const float* scData[2] = { nullptr, nullptr };
    if (sidechain != nullptr && sidechain->getNumChannels() > 0 && sidechain->getNumSamples() >= numSamples)
    {
        if (scBuffer.getNumSamples() < numSamples)
            scBuffer.setSize (2, numSamples, false, false, true);   // nur, wenn der Host größere Blöcke schickt als angekündigt
        const float* l = sidechain->getReadPointer (0);
        const float* r = sidechain->getNumChannels() > 1 ? sidechain->getReadPointer (1) : nullptr;
        float* m = scBuffer.getWritePointer (0);
        float* sd = scBuffer.getWritePointer (1);
        const int delay = juce::jlimit (0, scDelaySize - 1, latency);
        float* dm = scDelay.getWritePointer (0);
        float* ds = scDelay.getWritePointer (1);
        for (int i = 0; i < numSamples; ++i)
        {
            const float mid = r != nullptr ? 0.5f * (l[i] + r[i]) : l[i];
            const float side = r != nullptr ? 0.5f * (l[i] - r[i]) : l[i];
            if (delay == 0)
            {
                m[i] = mid;
                sd[i] = side;
                continue;
            }
            dm[scWrite] = mid;
            ds[scWrite] = side;
            const int read = (scWrite - delay + scDelaySize) & (scDelaySize - 1);
            m[i] = dm[read];
            sd[i] = ds[read];
            scWrite = (scWrite + 1) & (scDelaySize - 1);
        }
        scData[0] = m;
        scData[1] = sd;
    }

    for (int start = 0; start < numSamples; start += subBlock)
    {
        const int len = juce::jmin (subBlock, numSamples - start);

        for (int b = 0; b < maxBands; ++b)
        {
            auto& st = state[(size_t) b];
            auto& t = targets[(size_t) b];
            const auto& band = s.bands[(size_t) b];

            // Strukturwechsel: erst wenn das Band ausgeblendet ist, dann neu aufbauen und wieder einblenden
            if (t.structureChanged && st.fade.getCurrentValue() <= 0.0f)
            {
                st.type = band.type;
                st.slope = band.slope;
                st.channel = band.channel;
                st.freq.setCurrentAndTargetValue (t.freq);
                st.gain.setCurrentAndTargetValue (t.gain);
                st.q.setCurrentAndTargetValue (t.q);
                st.resetFilters();
                updateCoefficients (st);
                st.fade.setTargetValue (t.fade);
                t.structureChanged = false;
            }

            if (st.fade.getCurrentValue() <= 0.0f && st.fade.getTargetValue() <= 0.0f)
                continue;

            int firstCh = 0, lastCh = numChannels - 1;
            if (numChannels == 2 && st.channel == Channel::mid)  lastCh = 0;
            if (numChannels == 2 && st.channel == Channel::side) firstCh = 1;
            if (numChannels == 1 && st.channel == Channel::side)
            {
                st.fade.skip (len);   // Mono: es gibt keine Seite
                continue;
            }

            bool recalc = false;
            if (st.freq.isSmoothing() || st.gain.isSmoothing() || st.q.isSmoothing())
            {
                st.freq.skip (len);
                st.gain.skip (len);
                st.q.skip (len);
                recalc = true;
            }

            // Dynamik: Spitzenpegel im Bereich des Bandes messen (vor dem Band, sofort hoch, kurz gehalten),
            // daraus die Gain-Änderung (2:1 bis zur Range), die mit Attack/Release gleitet
            if (band.isDynamic() && hasGain (st.type))
            {
                // Detektion im Band selbst oder (falls vorhanden) am externen Sidechain - derselbe Bandfilter
                const float* const* detect = band.external && scData[0] != nullptr ? static_cast<const float* const*> (scData)
                                                                                   : static_cast<const float* const*> (data);
                const double peakRelease = juce::jlimit (5.0, 30.0, (double) band.releaseMs);
                const double decay = std::exp (-1.0 / (peakRelease * 0.001 * sampleRate));
                for (int i = start; i < start + len; ++i)
                {
                    double level = 0.0;
                    for (int ch = firstCh; ch <= lastCh; ++ch)
                        level = juce::jmax (level, std::abs (st.detector.process (ch, detect[ch][i])));
                    st.envelope = juce::jmax (level, st.envelope * decay);
                }
                const double levelDb = 20.0 * std::log10 (juce::jmax (1.0e-9, st.envelope));
                const double over = band.below ? band.thresholdDb - levelDb : levelDb - band.thresholdDb;
                const float range = band.rangeDb;
                const float target = over > 0.0 ? (range < 0.0f ? -1.0f : 1.0f) * (float) juce::jmin ((double) std::abs (range), over * 0.5) : 0.0f;
                const bool attacking = std::abs (target) > std::abs (st.offsetDb);

                // Auto-Release: je länger das Band schon arbeitet, desto langsamer lässt es los (x0,4 .. x2,5)
                double releaseMs = band.releaseMs;
                if (band.autoRelease)
                {
                    if (target != 0.0f)
                        st.activeSeconds = juce::jmin (2.0, st.activeSeconds + len / sampleRate);
                    else if (std::abs (st.offsetDb) < 0.05f)
                        st.activeSeconds = 0.0;
                    releaseMs *= juce::jlimit (0.4, 2.5, 0.4 + st.activeSeconds * 4.0);
                }
                const double time = juce::jmax (0.05, attacking ? (double) band.attackMs : releaseMs) * 0.001;
                const float offset = st.offsetDb + (float) (1.0 - std::exp (-len / (time * sampleRate))) * (target - st.offsetDb);
                if (std::abs (offset - st.offsetDb) > 1.0e-5f)
                {
                    st.offsetDb = offset;
                    recalc = true;
                }
            }
            else if (st.offsetDb != 0.0f || st.envelope != 0.0)
            {
                st.offsetDb = 0.0f;
                st.envelope = 0.0;
                recalc = true;
            }

            if (recalc)
                updateCoefficients (st);

            const int numSections = st.numSections;
            for (int i = start; i < start + len; ++i)
            {
                const double w = st.fade.getNextValue();
                for (int ch = firstCh; ch <= lastCh; ++ch)
                {
                    const double x = data[ch][i];
                    double y = x;
                    for (int k = 0; k < numSections; ++k)
                        y = st.sections[(size_t) k].process (ch, y);
                    data[ch][i] = (float) (x + w * (y - x));
                }
            }

            if (st.fade.getCurrentValue() <= 0.0f && st.fade.getTargetValue() <= 0.0f && ! t.structureChanged)
                st.resetFilters();
        }

        // Solo: nur der Bereich des Bandes (Filter folgt Frequenz/Q des Bandes)
        if (soloBand >= 0 && (soloFade.isSmoothing() || soloFade.getTargetValue() > 0.0f))
        {
            const auto& sb = state[(size_t) soloBand];
            setListenFilter (soloFilter, s.bands[(size_t) soloBand].type, sb.freq.getCurrentValue(), sb.q.getCurrentValue(), sampleRate);
            for (int i = start; i < start + len; ++i)
            {
                const double w = soloFade.getNextValue();
                for (int ch = 0; ch < numChannels; ++ch)
                {
                    const double x = data[ch][i];
                    data[ch][i] = (float) (x + w * (soloFilter.process (ch, x) - x));
                }
            }
        }
        else if (soloBand >= 0)
        {
            soloBand = -1;
        }
    }

    for (int b = 0; b < maxBands; ++b)
        dynamicShown[(size_t) b].store (state[(size_t) b].offsetDb, std::memory_order_relaxed);

    // Auto Gain: nur neu rechnen, wenn sich die Kurve geändert hat
    if (s.autoGain)
    {
        if (! lastCurveValid || ! sameCurve (s, lastCurve))
        {
            lastCurve = s;
            lastCurveValid = true;
            autoGain = (float) autoGainDb (s, numChannels == 2, sampleRate);
        }
    }
    autoGainShown.store (s.autoGain ? autoGain : 0.0f, std::memory_order_relaxed);

    // Ausgang: Gain (+ Auto Gain), Pan (Balance), Phase; Mitte/Seite -> Stereo
    const float outGain = juce::Decibels::decibelsToGain (s.outputDb + (s.autoGain ? autoGain : 0.0f), -200.0f);
    const float pan = juce::jlimit (-1.0f, 1.0f, s.pan);
    const float left = pan > 0.0f ? 1.0f - pan : 1.0f, right = pan < 0.0f ? 1.0f + pan : 1.0f;
    const float sign = s.invert ? -1.0f : 1.0f;
    if (first)
    {
        output.setCurrentAndTargetValue (outGain);
        panLeft.setCurrentAndTargetValue (left);
        panRight.setCurrentAndTargetValue (right);
        polarity.setCurrentAndTargetValue (sign);
    }
    else
    {
        output.setTargetValue (outGain);
        panLeft.setTargetValue (left);
        panRight.setTargetValue (right);
        polarity.setTargetValue (sign);
    }

    for (int i = 0; i < numSamples; ++i)
    {
        const float gain = output.getNextValue() * polarity.getNextValue();
        const float gl = panLeft.getNextValue(), gr = panRight.getNextValue();
        if (numChannels == 2)
        {
            const float m = data[0][i], sd = data[1][i];
            data[0][i] = gain * gl * (m + sd);
            data[1][i] = gain * gr * (m - sd);
        }
        else
        {
            data[0][i] *= gain;
        }
    }
}
