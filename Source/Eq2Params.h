#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include "Eq2Dsp.h"

/** Parameter-IDs und das Auslesen der Einstellungen - von Processor (Audio-Thread) und Anzeige (GUI) benutzt. */
namespace eq2
{
    constexpr float minHz = 10.0f, maxHz = 30000.0f, maxGainDb = 30.0f, minQ = 0.1f, maxQ = 24.0f;

    inline const juce::StringArray& typeNames()
    {
        static const juce::StringArray names { "Bell", "Low Shelf", "High Shelf", "Low Cut", "High Cut", "Notch", "Bandpass" };
        return names;
    }

    inline const juce::StringArray& slopeNames()
    {
        // Schlüssel (Anzeige über pb::tr), einer je Eintrag in Eq2Dsp::slopes
        static const juce::StringArray names { "choice.slope.6", "choice.slope.12", "choice.slope.18", "choice.slope.24",
                                               "choice.slope.36", "choice.slope.48", "choice.slope.72", "choice.slope.96" };
        static_assert (Eq2Dsp::slopes.size() == 8, "slopeNames an Eq2Dsp::slopes anpassen");
        return names;
    }

    inline const juce::StringArray& channelNames()
    {
        static const juce::StringArray names { "Stereo", "choice.chan.mid", "choice.chan.side" };
        return names;
    }

    /** Auslöser der Dynamik: wirkt über bzw. unter dem Threshold. */
    inline const juce::StringArray& triggerNames()
    {
        static const juce::StringArray names { "choice.trig.above", "choice.trig.below" };
        return names;
    }

    /** "b3_freq" für Band 3 (Index 2). */
    inline juce::String id (int band, const char* what) { return "b" + juce::String (band + 1) + "_" + what; }

    /** Zugriff auf die rohen Parameterwerte (atomar, auf jedem Thread lesbar). */
    struct Values
    {
        static constexpr int perBand = 16;
        // used, on, type, freq, gain, q, slope, chan, dyn, range, thresh, att, rel, trig, autorel, ext
        struct BandValues { std::atomic<float>* p[perBand] {}; };
        std::array<BandValues, Eq2Dsp::maxBands> bands;
        std::atomic<float>* scale = nullptr;
        std::atomic<float>* output = nullptr;
        std::atomic<float>* analyzer = nullptr;
        std::atomic<float>* autoGain = nullptr;
        std::atomic<float>* pan = nullptr;
        std::atomic<float>* invert = nullptr;
        std::atomic<float>* mode = nullptr;
        std::atomic<float>* quality = nullptr;

        explicit Values (juce::AudioProcessorValueTreeState& params)
        {
            static const char* names[] = { "used", "on", "type", "freq", "gain", "q", "slope", "chan",
                                           "dyn", "range", "thresh", "att", "rel", "trig", "autorel", "ext" };
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                for (int k = 0; k < perBand; ++k)
                    bands[(size_t) b].p[k] = params.getRawParameterValue (id (b, names[k]));
            scale = params.getRawParameterValue ("scale");
            output = params.getRawParameterValue ("output");
            analyzer = params.getRawParameterValue ("analyzer");
            autoGain = params.getRawParameterValue ("autogain");
            pan = params.getRawParameterValue ("pan");
            invert = params.getRawParameterValue ("invert");
            mode = params.getRawParameterValue ("phase");
            quality = params.getRawParameterValue ("lpq");
        }

        Eq2Dsp::Band band (int b) const
        {
            const auto& v = bands[(size_t) b].p;
            Eq2Dsp::Band x;
            x.used = v[0]->load() > 0.5f;
            x.on = v[1]->load() > 0.5f;
            x.type = (Eq2Dsp::Type) juce::jlimit (0, 6, juce::roundToInt (v[2]->load()));
            x.freqHz = v[3]->load();
            x.gainDb = v[4]->load();
            x.q = v[5]->load();
            x.slope = juce::jlimit (0, (int) Eq2Dsp::slopes.size() - 1, juce::roundToInt (v[6]->load()));
            x.channel = (Eq2Dsp::Channel) juce::jlimit (0, 2, juce::roundToInt (v[7]->load()));
            x.dynamic = v[8]->load() > 0.5f;
            x.rangeDb = v[9]->load();
            x.thresholdDb = v[10]->load();
            x.attackMs = v[11]->load();
            x.releaseMs = v[12]->load();
            x.below = juce::roundToInt (v[13]->load()) == 1;
            x.autoRelease = v[14]->load() > 0.5f;
            x.external = v[15]->load() > 0.5f;
            return x;
        }

        /** Einstellungen ohne Solo (das ist kein Parameter, sondern ein Abhörschalter des Editors). */
        Eq2Dsp::Settings settings() const
        {
            Eq2Dsp::Settings s;
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                s.bands[(size_t) b] = band (b);
            s.scale = scale->load() / 100.0f;
            s.outputDb = output->load();
            s.autoGain = autoGain->load() > 0.5f;
            s.pan = pan->load() / 100.0f;
            s.invert = invert->load() > 0.5f;
            s.linearPhase = juce::roundToInt (mode->load()) == 1;
            s.linearQuality = juce::roundToInt (quality->load());
            return s;
        }
    };
}
