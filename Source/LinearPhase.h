#pragma once

#include <juce_dsp/juce_dsp.h>
#include "Eq2Dsp.h"

/** Linearphasiger Teil von PB EQ 2: die statische Kurve (Mitte und Seite) als symmetrisches FIR, gefaltet mit
    juce::dsp::Convolution (ohne zusätzliche Puffer-Latenz). Latenz = halbe Filterlänge.

    Vier Qualitätsstufen (Settings::linearQuality): Filterlänge ca. 43 / 85 / 170 (Standard) / 340 ms - längere
    Filter lösen tiefe Frequenzen genauer auf, kosten aber Latenz und Rechenzeit. FFT und Fenster aller Stufen
    werden in prepare() angelegt, ein Stufenwechsel braucht auf dem Audio-Thread also keinen Speicher.

    Die Impulsantworten rechnet ein eigener Thread (nie der Audio-Thread): Betrag der Kurve an N/2+1 Frequenzen,
    Phase 0, inverse FFT, um N/2 verschoben, Blackman-Fenster. Der Audio-Thread übernimmt das fertige FIR
    sperrfrei (try-lock + Verschieben, keine Speicheranforderung); die Faltung blendet alt -> neu über 50 ms. */
class LinearPhase : private juce::Thread
{
public:
    LinearPhase() : juce::Thread ("PB EQ 2 Linearphase") {}
    ~LinearPhase() override { stopThread (4000); }

    static constexpr int numQualities = 4;
    static constexpr int defaultQuality = 2;

    /** Filterlänge einer Stufe: Hoch = ca. 170 ms (8192 bei 44,1/48 kHz, 16384 bei 88,2/96 kHz, ...),
        jede Stufe darunter halb so lang, Maximal doppelt so lang. */
    static int lengthFor (double sampleRate, int quality = defaultQuality)
    {
        const double seconds = 0.17 * std::pow (2.0, juce::jlimit (0, numQualities - 1, quality) - defaultQuality);
        int n = 1024;
        while (n < sampleRate * seconds && n < (1 << 16))
            n *= 2;
        return n;
    }

    void prepare (double sr, int maxBlockSize)
    {
        stopThread (4000);
        sampleRate = sr;

        for (int q = 0; q < numQualities; ++q)
        {
            auto& size = sizes[(size_t) q];
            size.n = lengthFor (sr, q);
            size.fft = std::make_unique<juce::dsp::FFT> (juce::roundToInt (std::log2 ((double) size.n)));

            // Maßstab der inversen FFT einmal bestimmen (flaches Spektrum -> Einheitsimpuls)
            std::vector<float> data ((size_t) size.n * 2, 0.0f);
            for (int k = 0; k <= size.n / 2; ++k)
                data[(size_t) k * 2] = 1.0f;
            size.fft->performRealOnlyInverseTransform (data.data());
            size.scale = data[0] != 0.0f ? 1.0f / data[0] : 1.0f;

            size.window.resize ((size_t) size.n);
            for (int i = 0; i < size.n; ++i)
            {
                const double x = juce::MathConstants<double>::twoPi * i / size.n;
                size.window[(size_t) i] = (float) (0.42 - 0.5 * std::cos (x) + 0.08 * std::cos (2.0 * x));   // Blackman, Mitte bei n/2
            }
        }

        // Start: flache Kurve (reiner Versatz um n/2) in der Standardstufe - sofort aktiv
        Eq2Dsp::Settings flat;
        juce::AudioBuffer<float> ir (2, sizes[(size_t) defaultQuality].n);
        design (flat, ir);
        convolution.loadImpulseResponse (std::move (ir), sr, juce::dsp::Convolution::Stereo::yes,
                                         juce::dsp::Convolution::Trim::no, juce::dsp::Convolution::Normalise::no);
        convolution.prepare ({ sr, (juce::uint32) juce::jmax (1, maxBlockSize), 2 });

        {
            const juce::SpinLock::ScopedLockType lock (pendingLock);
            requested = flat;
            pending = flat;
            hasPending = false;
            ready = {};
            hasReady = false;
        }
        requestedValid = true;
        quality = defaultQuality;
        startThread (juce::Thread::Priority::low);
    }

    /** Latenz der zuletzt angeforderten Stufe. */
    int latency() const noexcept { return sizes[(size_t) quality].n / 2; }

    void reset() noexcept { convolution.reset(); }

    /** Audio-Thread: neue Einstellungen melden (nur wenn sich Kurve oder Stufe geändert haben). */
    void request (const Eq2Dsp::Settings& s)
    {
        const int q = juce::jlimit (0, numQualities - 1, s.linearQuality);
        if (requestedValid && q == quality && Eq2Dsp::sameCurve (s, requested))
            return;
        if (q != quality)
        {
            quality = q;   // die Latenz gilt ab sofort; das passende FIR folgt, sobald es gerechnet ist
            requestedValid = false;
        }

        const juce::SpinLock::ScopedTryLockType lock (pendingLock);
        if (! lock.isLocked())
            return;   // nächster Block versucht es wieder

        pending = s;
        pending.linearQuality = q;
        hasPending = true;
        requested = pending;
        requestedValid = true;
        busy.store (true);
        notify();
    }

    /** Audio-Thread: fertiges FIR übernehmen und falten (Mitte/Seite-Puffer, 1 oder 2 Kanäle). */
    void process (juce::AudioBuffer<float>& buffer, int numChannels)
    {
        {
            const juce::SpinLock::ScopedTryLockType lock (pendingLock);
            if (lock.isLocked() && hasReady)
            {
                convolution.loadImpulseResponse (std::move (ready), sampleRate, juce::dsp::Convolution::Stereo::yes,
                                                 juce::dsp::Convolution::Trim::no, juce::dsp::Convolution::Normalise::no);
                hasReady = false;
                samplesSinceLoad = 0;
            }
        }

        juce::dsp::AudioBlock<float> block (buffer.getArrayOfWritePointers(), (size_t) numChannels, (size_t) buffer.getNumSamples());
        convolution.process (juce::dsp::ProcessContextReplacing<float> (block));
        samplesSinceLoad += buffer.getNumSamples();
    }

    /** Alles gerechnet, übernommen und eingeblendet (Überblendung 50 ms + Reserve)? */
    bool settled() const
    {
        const juce::SpinLock::ScopedLockType lock (pendingLock);
        return requestedValid && ! busy.load() && ! hasPending && ! hasReady && samplesSinceLoad > (int) (sampleRate * 0.12);
    }

private:
    void run() override
    {
        while (! threadShouldExit())
        {
            wait (-1);

            while (! threadShouldExit())
            {
                Eq2Dsp::Settings s;
                {
                    const juce::SpinLock::ScopedLockType lock (pendingLock);
                    if (! hasPending)
                        break;
                    s = pending;
                    hasPending = false;
                }

                juce::AudioBuffer<float> ir (2, sizes[(size_t) s.linearQuality].n);
                design (s, ir);

                const juce::SpinLock::ScopedLockType lock (pendingLock);
                ready = std::move (ir);   // ein evtl. noch nicht übernommenes älteres FIR wird ersetzt
                hasReady = true;
                if (! hasPending)
                    busy.store (false);
            }
        }
    }

    /** Symmetrisches FIR (Mitte in Kanal 0, Seite in Kanal 1) aus dem Betrag der statischen Kurve. */
    void design (const Eq2Dsp::Settings& s, juce::AudioBuffer<float>& ir) const
    {
        const auto& size = sizes[(size_t) juce::jlimit (0, numQualities - 1, s.linearQuality)];
        const int n = size.n;
        const int bins = n / 2 + 1;
        std::vector<double> hz ((size_t) bins), mag ((size_t) bins);
        for (int k = 0; k < bins; ++k)
            hz[(size_t) k] = juce::jmax (0.01, k * sampleRate / n);

        std::vector<float> data ((size_t) n * 2);
        for (int ch = 0; ch < 2; ++ch)
        {
            Eq2Dsp::curveMagnitudes (s, ch == 0 ? Eq2Dsp::Channel::mid : Eq2Dsp::Channel::side, sampleRate,
                                     hz.data(), bins, mag.data());
            std::fill (data.begin(), data.end(), 0.0f);
            for (int k = 0; k < bins; ++k)
                data[(size_t) k * 2] = (float) mag[(size_t) k];
            size.fft->performRealOnlyInverseTransform (data.data());

            auto* out = ir.getWritePointer (ch);
            for (int i = 0; i < n; ++i)
                out[i] = data[(size_t) ((i - n / 2 + n) % n)] * size.scale * size.window[(size_t) i];
        }
    }

    struct Size
    {
        int n = 8192;
        float scale = 1.0f;
        std::unique_ptr<juce::dsp::FFT> fft;
        std::vector<float> window;
    };

    double sampleRate = 48000.0;
    std::array<Size, numQualities> sizes;
    int quality = defaultQuality;   // nur Audio-Thread

    juce::dsp::Convolution convolution;

    mutable juce::SpinLock pendingLock;
    Eq2Dsp::Settings pending, requested;
    bool hasPending = false, requestedValid = false;
    juce::AudioBuffer<float> ready;
    bool hasReady = false;
    std::atomic<bool> busy { false };
    int samplesSinceLoad = 0;
};
