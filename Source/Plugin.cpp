#include "PbPlugin.h"
#include "Eq2Dsp.h"
#include "Eq2Params.h"
#include "Analyzer.h"
#include "ProEditor.h"
#include "LinearPhase.h"

using namespace juce;

namespace
{
    /** Parameter eines Bandes: Name ist ein Schlüssel mit Platzhalter {0} = Bandnummer ("Band {0} Freq").
        pb::Translated kennt keine Platzhalter, deshalb diese Hülle; Bereich, Standard, Wertetext und Eingabe
        kommen unverändert vom Kit-Parameter (proto). */
    template <typename Base>
    struct BandNamed : Base
    {
        template <typename... Args>
        BandNamed (int number, Args&&... args) : Base (std::forward<Args> (args)...), bandNumber (number) {}
        String getName (int maximumStringLength) const override { return pb::tr (this->name, bandNumber).substring (0, maximumStringLength); }
        String getLabel() const override                        { return pb::tr (this->label); }
        const int bandNumber;
    };

    std::unique_ptr<RangedAudioParameter> bandParam (int b, std::unique_ptr<AudioParameterFloat> proto)
    {
        std::shared_ptr<AudioParameterFloat> p (std::move (proto));
        std::shared_ptr<AudioProcessorParameter> r = p;   // getText & Co. sind in den Unterklassen privat
        return std::make_unique<BandNamed<AudioParameterFloat>> (
            b + 1, ParameterID { p->getParameterID(), 1 }, p->name, p->getNormalisableRange(), p->convertFrom0to1 (r->getDefaultValue()),
            AudioParameterFloatAttributes()
                .withLabel (p->label)
                .withStringFromValueFunction ([p, r] (float v, int length) { return r->getText (p->convertTo0to1 (v), length); })
                .withValueFromStringFunction ([p, r] (const String& text) { return p->convertFrom0to1 (r->getValueForText (text)); }));
    }

    std::unique_ptr<RangedAudioParameter> bandParam (int b, std::unique_ptr<AudioParameterChoice> proto)
    {
        std::shared_ptr<AudioParameterChoice> p (std::move (proto));
        std::shared_ptr<AudioProcessorParameter> r = p;   // getText & Co. sind in den Unterklassen privat
        return std::make_unique<BandNamed<AudioParameterChoice>> (
            b + 1, ParameterID { p->getParameterID(), 1 }, p->name, p->choices, roundToInt (p->convertFrom0to1 (r->getDefaultValue())),
            AudioParameterChoiceAttributes()
                .withStringFromValueFunction ([p, r] (int index, int length) { return r->getText (p->convertTo0to1 ((float) index), length); })
                .withValueFromStringFunction ([p, r] (const String& text) { return roundToInt (p->convertFrom0to1 (r->getValueForText (text))); }));
    }

    std::unique_ptr<RangedAudioParameter> bandParam (int b, std::unique_ptr<AudioParameterBool> proto)
    {
        std::shared_ptr<AudioParameterBool> p (std::move (proto));
        std::shared_ptr<AudioProcessorParameter> r = p;   // getText & Co. sind in den Unterklassen privat
        return std::make_unique<BandNamed<AudioParameterBool>> (
            b + 1, ParameterID { p->getParameterID(), 1 }, p->name, r->getDefaultValue() >= 0.5f,
            AudioParameterBoolAttributes()
                .withStringFromValueFunction ([r] (bool v, int length) { return r->getText (v ? 1.0f : 0.0f, length); })
                .withValueFromStringFunction ([r] (const String& text) { return r->getValueForText (text) >= 0.5f; }));
    }
}

/** FH EQ 2: großer EQ mit bis zu 12 Bändern, Analyzer und Mitte/Seite. Null-Latenz (Standard) oder linearphasig. */
class Eq2Processor : public pb::Processor
{
public:
    Eq2Processor() : pb::Processor (createLayout()), values (params)
    {
        // zweiter Eingang als Sidechain für dynamische Bänder (das Kit legt nur Haupt-Ein/Ausgang an)
        addingSidechain = true;
        addBus (true);
        addingSidechain = false;
    }

    static pb::Layout createLayout()
    {
        pb::Layout layout;

        for (int b = 0; b < Eq2Dsp::maxBands; ++b)
        {
            // Standard-Frequenzen über das Spektrum verteilt (wirken erst, wenn das Band angelegt wird)
            const float defHz = 30.0f * std::pow (2.0f, (float) b * 0.85f);

            layout.add (bandParam (b, pb::boolParam (eq2::id (b, "used"), "param.band.used", false)));
            layout.add (bandParam (b, pb::boolParam (eq2::id (b, "on"), "param.band.on", true)));
            layout.add (bandParam (b, pb::choiceParam (eq2::id (b, "type"), "param.band.type", eq2::typeNames(), 0)));
            layout.add (bandParam (b, pb::hzParam (eq2::id (b, "freq"), "param.band.freq", eq2::minHz, eq2::maxHz, jmin (defHz, 18000.0f))));
            layout.add (bandParam (b, pb::dbParam (eq2::id (b, "gain"), "param.band.gain", -eq2::maxGainDb, eq2::maxGainDb, 0.0f)));
            layout.add (bandParam (b, pb::floatParam (eq2::id (b, "q"), "param.band.q", eq2::minQ, eq2::maxQ, 1.0f, {}, 1.0f, 2)));
            layout.add (bandParam (b, pb::choiceParam (eq2::id (b, "slope"), "param.band.slope", eq2::slopeNames(), 1)));
            layout.add (bandParam (b, pb::choiceParam (eq2::id (b, "chan"), "param.band.chan", eq2::channelNames(), 0)));
            layout.add (bandParam (b, pb::boolParam (eq2::id (b, "dyn"), "param.band.dyn", false)));
            layout.add (bandParam (b, pb::dbParam (eq2::id (b, "range"), "param.band.range", -24.0f, 24.0f, -6.0f)));
            layout.add (bandParam (b, pb::dbParam (eq2::id (b, "thresh"), "param.band.thresh", -60.0f, 0.0f, -24.0f)));
            layout.add (bandParam (b, pb::msParam (eq2::id (b, "att"), "param.band.att", 0.5f, 200.0f, 10.0f)));
            layout.add (bandParam (b, pb::msParam (eq2::id (b, "rel"), "param.band.rel", 5.0f, 2000.0f, 120.0f)));
            layout.add (bandParam (b, pb::choiceParam (eq2::id (b, "trig"), "param.band.trig", eq2::triggerNames(), 0)));
            layout.add (bandParam (b, pb::boolParam (eq2::id (b, "autorel"), "param.band.autorel", false)));
            layout.add (bandParam (b, pb::boolParam (eq2::id (b, "ext"), "param.band.ext", false)));
        }

        layout.add (pb::floatParam ("scale", "param.scale", 0.0f, 200.0f, 100.0f, "%", 0.0f, 0));
        layout.add (pb::dbParam ("output", "param.output", -24.0f, 24.0f, 0.0f));
        layout.add (pb::panParam ("pan", "param.pan"));   // "L 40 / C / R 40"
        layout.add (pb::boolParam ("autogain", "param.autogain", false));
        layout.add (pb::boolParam ("invert", "param.invert", false));
        layout.add (pb::choiceParam ("phase", "param.phase", { "choice.phase.zeroLatency", "choice.phase.linear" }, 0));
        layout.add (pb::choiceParam ("lpq", "param.lpq", { "choice.lpq.low", "choice.lpq.medium", "choice.lpq.high", "choice.lpq.max" }, LinearPhase::defaultQuality));
        layout.add (pb::choiceParam ("analyzer", "param.analyzer", { "choice.analyzer.off", "choice.analyzer.output", "choice.analyzer.inOut" }, 2));
        return layout;
    }

    /** Band-Regler b<n>_<was> ausgegraut (7e.1): Gain nur bei Glocke/Shelf, Q nicht bei 6-dB-Flanke,
        Dynamik-Regler nur mit Dynamik an. */
    bool isControlActive (const String& id) const override
    {
        const int sep = id.indexOfChar ('_');
        if (! id.startsWithChar ('b') || sep < 2)
            return true;
        const auto band = id.substring (0, sep + 1);
        const auto what = id.substring (sep + 1);
        const auto value = [this] (const String& pid) { auto* v = params.getRawParameterValue (pid); return v != nullptr ? v->load() : 0.0f; };
        const auto type = (Eq2Dsp::Type) jlimit (0, 6, roundToInt (value (band + "type")));
        if (what == "gain")
            return Eq2Dsp::hasGain (type);
        if (what == "q")
            return ! (Eq2Dsp::hasSlope (type) && roundToInt (value (band + "slope")) == 0);
        if (what == "range" || what == "thresh" || what == "att" || what == "rel")
            return Eq2Dsp::hasGain (type) && value (band + "dyn") > 0.5f;
        return true;
    }

    StringArray getEditorParameters() const override { return {}; }   // eigener Editor (createEditor)

    // Akzent der Profi-Linie (palette.json): FH EQ 2
    Colour getPluginColour() const override { return pb::pro::accentFor ("EQ 2").dark; }

    // Werks-Presets: je Kategorie von zurückhaltend bis extrem. Nur die benutzten Bänder (der Rest bleibt aus).
    // Typ: 0 Bell, 1 Low Shelf, 2 High Shelf, 3 Low Cut, 4 High Cut, 5 Notch, 6 Bandpass.
    // Steilheit: 0 = 6, 1 = 12, 2 = 18, 3 = 24, 4 = 36, 5 = 48 dB/Okt. Kanal: 0 Stereo, 1 Mitte, 2 Seite.
    // Dynamik: Range = größte Änderung (negativ = absenken, sobald der Pegel im Band über den Threshold geht).
    struct PresetBand { int type; float freq, gain = 0.0f, q = 1.0f; int slope = 1, chan = 0; bool dyn = false;
                        float range = -6.0f, thresh = -24.0f, att = 10.0f, rel = 120.0f; };

    std::vector<pb::Preset> getFactoryPresets() const override
    {
        struct Entry { const char* id; float value; };   // Aggregat: ganze Zahlen ohne Umwandlungs-Warnung
        using KV = std::initializer_list<Entry>;
        const auto make = [] (const char* category, const char* name, std::initializer_list<PresetBand> bands, KV global = {})
        {
            pb::Preset p { category, name, {} };
            int b = 0;
            for (auto& x : bands)
            {
                const auto add = [&] (const char* what, float v) { p.values.emplace_back (eq2::id (b, what).toRawUTF8(), v); };
                add ("used", 1); add ("type", (float) x.type); add ("freq", x.freq); add ("gain", x.gain); add ("q", x.q);
                add ("slope", (float) x.slope); add ("chan", (float) x.chan);
                if (x.dyn)
                {
                    add ("dyn", 1); add ("range", x.range); add ("thresh", x.thresh); add ("att", x.att); add ("rel", x.rel);
                }
                ++b;
            }
            for (auto& [id, v] : global)
                p.values.emplace_back (id, v);
            return p;
        };
        // Kurzschreibweise: { Typ, Hz, dB, Q, Steilheit, Kanal, Dynamik, Range, Threshold, Attack, Release }
        return {
            make ("Gesang", "Gesang aufräumen",
                  { { 3, 90, 0, 1, 2 }, { 0, 300, -2, 1.2f }, { 0, 3000, 1.5f, 0.8f }, { 2, 12000, 2, 0.7f } }),
            make ("Gesang", "Gesang präsent",
                  { { 3, 100, 0, 1, 2 }, { 0, 250, -2.5f, 1 }, { 0, 2200, 2, 0.8f }, { 2, 10000, 3, 0.7f },
                    { 0, 6500, 0, 3, 1, 0, true, -6, -30, 2, 60 } }),
            make ("Gesang", "Gesang entschärfen",
                  { { 0, 7000, 0, 2.5f, 1, 0, true, -8, -36, 1, 50 } }),

            make ("Drums", "Snare frisch",
                  { { 3, 80, 0, 1, 1 }, { 0, 200, 2, 1.4f }, { 0, 900, -2, 2 }, { 2, 8000, 3, 0.7f } }),
            make ("Drums", "Kick Punch",
                  { { 3, 30, 0, 1, 3 }, { 0, 60, 4, 1.2f }, { 0, 350, -4, 1.5f }, { 0, 3500, 3, 1 } }),
            make ("Drums", "Becken zähmen",
                  { { 3, 300, 0, 1, 2 }, { 0, 4000, 0, 1.5f, 1, 0, true, -4, -30, 5, 120 } }),
            make ("Drums", "Drumbus Druck",
                  { { 1, 80, 2, 0.7f }, { 0, 400, -1.5f, 0.9f }, { 2, 10000, 2, 0.7f } }),

            make ("Bass", "Bass definiert",
                  { { 3, 30, 0, 1, 3 }, { 0, 80, 2, 1 }, { 0, 250, -3, 1.4f }, { 0, 1200, 2.5f, 1.2f } }),
            make ("Bass", "Tiefbass ruhig",
                  { { 3, 25, 0, 1, 5 }, { 0, 200, 0, 1.2f, 1, 0, true, -5, -30, 10, 150 } }),
            make ("Bass", "Bass weicht Kick",   // Kick an den Sidechain: der Bass macht unten kurz Platz
                  { { 0, 70, 0, 1.0f, 1, 0, true, -6, -30, 2, 90 } }, { { "b1_ext", 1 }, { "b1_autorel", 1 } }),

            make ("Bus", "Mixbus entschlammen",
                  { { 0, 130, -1.5f, 1, 1, 0, true, -2, -30, 10, 150 } }),
            make ("Bus", "Seiten aufhellen",
                  { { 3, 150, 0, 1, 2, 2 }, { 2, 8000, 3, 0.7f, 1, 2 } }),
            make ("Bus", "Master Glanz",
                  { { 3, 20, 0, 1, 3 }, { 1, 60, 1, 0.7f }, { 0, 300, -1, 0.8f }, { 2, 12000, 1.5f, 0.6f } }, { { "phase", 1 } }),

            make ("Kreativ", "Telefon",
                  { { 3, 400, 0, 1, 3 }, { 4, 3200, 0, 1, 3 }, { 0, 1500, 4, 1 } }),
            make ("Kreativ", "Altes Radio",
                  { { 3, 300, 0, 1, 4 }, { 4, 4500, 0, 1, 4 }, { 0, 1800, 6, 2 } }),
            make ("Kreativ", "Badewanne",
                  { { 1, 80, 6, 0.7f }, { 0, 800, -6, 0.6f }, { 2, 8000, 6, 0.7f } }, { { "output", -2 } }),
        };
    }

    // Editor der FH Profi-Linie (Source/ProEditor.h). Editor-Bild ohne Host (PB_DEMO=1, alt PB_EQ2_DEMO=1):
    // Beispielbänder wie im Mockup, Analyzer mit rosa Rauschen gefüllt, Band 3 gewählt.
    AudioProcessorEditor* createEditor() override
    {
        const bool demo = SystemStats::getEnvironmentVariable ("PB_DEMO", {}).isNotEmpty()
                       || SystemStats::getEnvironmentVariable ("PB_EQ2_DEMO", {}) == "1";
        if (demo)
            loadDemo();
        // zweites Editor-Bild: PB_DEMO_VIEW=cut wählt Band 1 (Low Cut mit Steilheit, ohne Dynamik)
        const int band = ! demo ? -1 : SystemStats::getEnvironmentVariable ("PB_DEMO_VIEW", {}) == "cut" ? 0 : 2;
        return new eq2ui::Editor (*this, analyzer, dsp, solo, [this] { return getProcessingSampleRate(); }, band, demo);
    }

    //--- Sidechain-Bus (wie PB Gate 2) ----------------------------------------------------
    bool isBusesLayoutSupported (const BusesLayout& layouts) const override
    {
        const auto& out = layouts.getMainOutputChannelSet();
        if (! (out == AudioChannelSet::mono() || out == AudioChannelSet::stereo()) || layouts.getMainInputChannelSet() != out)
            return false;
        if (layouts.inputBuses.size() > 1)
        {
            const auto& sc = layouts.inputBuses.getReference (1);
            if (! (sc.isDisabled() || sc == AudioChannelSet::mono() || sc == AudioChannelSet::stereo()))
                return false;
        }
        return true;
    }

    bool canAddBus (bool isInput) const override    { return isInput && addingSidechain; }
    bool canRemoveBus (bool) const override         { return false; }

    bool canApplyBusCountChange (bool isInput, bool isAdding, BusProperties& props) override
    {
        if (! (isInput && isAdding && addingSidechain))
            return false;
        props.busName = "Sidechain";
        props.defaultLayout = AudioChannelSet::stereo();
        props.isActivatedByDefault = true;
        return true;
    }

    void processBlock (AudioBuffer<float>& buffer, MidiBuffer& midi) override
    {
        // Sidechain-Kanäle merken und dem Kit nur den Hauptbus geben (es löscht sonst alles über Kanal 2)
        const int n = buffer.getNumSamples();
        sidechain = nullptr;
        if (getBusCount (true) > 1)
            if (auto* bus = getBus (true, 1); bus != nullptr && bus->isEnabled() && bus->getNumberOfChannels() > 0)
            {
                const int first = bus->getChannelIndexInProcessBlockBuffer (0);
                const int count = jmin (2, bus->getNumberOfChannels(), buffer.getNumChannels() - first);
                if (count > 0)
                {
                    sidechainView.setDataToReferTo (buffer.getArrayOfWritePointers() + first, count, n);
                    sidechain = &sidechainView;
                }
            }

        const int mainChannels = jmax (getMainBusNumInputChannels(), getMainBusNumOutputChannels());
        AudioBuffer<float> main (buffer.getArrayOfWritePointers(), jmin (mainChannels, buffer.getNumChannels()), n);
        pb::Processor::processBlock (main, midi);
        sidechain = nullptr;
    }
    using pb::Processor::processBlock;

    void prepareDsp (double newSampleRate, int maxBlockSize, int numChannels) override
    {
        dsp.prepare (newSampleRate, maxBlockSize, numChannels);
        // Latenz schon vor dem ersten Block melden (linearphasig: halbe FIR-Länge der gewählten Qualität)
        const auto s = values.settings();
        setDspLatency (s.linearPhase ? LinearPhase::lengthFor (newSampleRate, s.linearQuality) / 2 : 0);
    }

    void resetDsp() override { dsp.reset(); }

    void processDsp (AudioBuffer<float>& buffer) override
    {
        const int mode = roundToInt (values.analyzer->load());
        if (mode == 2)
            analyzer.push (Analyzer::input, buffer);

        auto s = values.settings();
        s.solo = solo.load();
        dsp.process (buffer, s, sidechain);
        setDspLatency (dsp.getLatency());

        if (mode >= 1)
            analyzer.push (Analyzer::output, buffer);
    }

private:
    void loadDemo()
    {
        const auto set = [this] (const String& id, float v)
        {
            if (auto* p = params.getParameter (id))
                p->setValueNotifyingHost (p->convertTo0to1 (v));
        };
        struct Demo { int type; float hz, db, q; int slope, chan; };
        // wie im Mockup: Low Cut 32 Hz 24 dB/Okt, Glocke 180 Hz, Glocke 2,6 kHz Mitte dynamisch, High Shelf 9,5 kHz Seite
        const Demo demo[] = { { 3, 32.0f, 0.0f, 0.71f, 3, 0 }, { 0, 180.0f, -3.5f, 1.4f, 1, 0 }, { 0, 2600.0f, 4.0f, 0.9f, 1, 1 },
                              { 2, 9500.0f, 2.5f, 0.7f, 1, 2 } };
        for (int b = 0; b < (int) std::size (demo); ++b)
        {
            set (eq2::id (b, "used"), 1.0f);
            set (eq2::id (b, "type"), (float) demo[b].type);
            set (eq2::id (b, "freq"), demo[b].hz);
            set (eq2::id (b, "gain"), demo[b].db);
            set (eq2::id (b, "q"), demo[b].q);
            set (eq2::id (b, "slope"), (float) demo[b].slope);
            set (eq2::id (b, "chan"), (float) demo[b].chan);
        }
        set (eq2::id (2, "dyn"), 1.0f);   // Band 3 dynamisch
        set (eq2::id (2, "range"), -6.0f);
        set (eq2::id (2, "thresh"), -24.0f);

        // rosa-ähnliches Rauschen durch den EQ schicken, damit der Analyzer etwas zeigt
        const double sr = getProcessingSampleRate() > 0.0 ? getProcessingSampleRate() : 48000.0;
        Eq2Dsp demoDsp;
        demoDsp.prepare (sr, 4096, 2);
        Random rng (3);
        float b0 = 0, b1 = 0, b2 = 0;
        AudioBuffer<float> buffer (2, 4096);
        for (int round = 0; round < 24; ++round)
        {
            for (int i = 0; i < buffer.getNumSamples(); ++i)
            {
                const float white = rng.nextFloat() * 2.0f - 1.0f;   // Pinking-Filter nach P. Kellet (vereinfacht)
                b0 = 0.99765f * b0 + white * 0.0990460f;
                b1 = 0.96300f * b1 + white * 0.2965164f;
                b2 = 0.57000f * b2 + white * 1.0526913f;
                const float pink = 0.12f * (b0 + b1 + b2 + white * 0.1848f);
                buffer.setSample (0, i, pink);
                buffer.setSample (1, i, pink * 0.8f + 0.2f * (rng.nextFloat() * 2.0f - 1.0f) * 0.1f);
            }
            analyzer.push (Analyzer::input, buffer);
            demoDsp.process (buffer, values.settings());
            analyzer.push (Analyzer::output, buffer);
            analyzer.update();
        }
    }

    eq2::Values values;
    Eq2Dsp dsp;
    Analyzer analyzer;
    std::atomic<int> solo { -1 };   // Abhörschalter des Editors, kein Parameter (wird nicht gespeichert)
    bool addingSidechain = false;
    AudioBuffer<float> sidechainView;
    const AudioBuffer<float>* sidechain = nullptr;
};

AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Eq2Processor(); }
