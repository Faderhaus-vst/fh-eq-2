#pragma once

// FH EQ 2 im Look der FH Profi-Linie (kit/FhPro.h). Vorlage: profi-linie-handoff, Abschnitt "FH EQ 2",
// mockups/quelle/EQ2.dc.html (Maße in Design-Pixeln des Inhalts 960 x 520).
//
//   Anzeige   füllt den ganzen Inhalt: Analyzer In (Fläche) + Out (Linie), Gesamtkurve in Akzent mit Lichtsaum und
//             Fläche zur 0-dB-Linie, nummerierte Bandpunkte (ziehen = Frequenz/Gain, Mausrad = Q, Doppelklick ins Leere =
//             neues Band, Rechtsklick = mehr), dynamische Bänder mit Bewegungsbereich (Rand senkrecht ziehbar = Range),
//             Skala ±6/12/24/36 dB, Freeze, Heatmap und Ansicht (Menü) als Chips oben links; ganz oben
//             Noten und Bereichsnamen
//   Konsole   (204 hoch) Band n · Typ, An/Aus, Löschen, Typ-Symbole, Channel, Bandauswahl 1…12 + "+",
//             Gain als Ring (Cut/Notch/Bandpass: Frequency), Frequency und Q, Slope bei Cut-Filtern,
//             DYNAMIC mit Range/Threshold/Attack/Release, Trigger Above/Below, AUTO REL, EXT SC
//   Fuß       Mode, Quality, Analyzer, Scale, Pan, Output, Auto Gain, Invert Phase

#include "FhPro.h"
#include "Eq2Dsp.h"
#include "Eq2Params.h"
#include "Analyzer.h"
#include "FhSmooth.h"
#include "RangeHandle.h"
#include <functional>
#include <memory>
#include <vector>

namespace eq2ui
{
    namespace pro = pb::pro;
    using Type = Eq2Dsp::Type;

    //==============================================================================
    // Geometrie der Anzeige (EQ2.dc.html renderVals): 10 Hz .. 30 kHz über 960, 0 dB bei y 172, ±Skala = 120 px

    constexpr float W = 960.0f, H = (float) pro::Editor::contentH, Z = 172.0f, consoleH = 204.0f;
    constexpr float consoleTop = H - consoleH;

    // Spektrum: steht auf der Oberkante der Konsole (nicht dahinter), floorDb (negativ) unten, 0 dB bei specTop
    constexpr float specTop = 36.0f;
    inline float specY (float db, float floorDb)    { return juce::jmin (consoleTop, specTop + db / floorDb * (consoleTop - specTop)); }

    /** Notenname (C4 = Mittel-C, 261,6 Hz) und Frequenz einer MIDI-Note. */
    inline juce::String noteName (int midi)   { return juce::MidiMessage::getMidiNoteName (midi % 12, true, false, 4) + juce::String (midi / 12 - 1); }
    inline float noteHz (int midi)            { return (float) (440.0 * std::pow (2.0, (midi - 69) / 12.0)); }
    inline int nearestNote (float hz)         { return juce::roundToInt (69.0 + 12.0 * std::log2 (hz / 440.0)); }

    /** Farbe der Heatmap für 0..1 (leise bis laut): Violett, Magenta, Orange, helles Gelb. Hebt sich von der Kurve ab. */
    inline juce::Colour heatColour (float t, bool dark)
    {
        struct Stop { float at; juce::uint32 dark, light; };
        static const Stop stops[] = { { 0.0f,  0x003a2a8c, 0x00b9a8f0 }, { 0.25f, 0x803d2f9e, 0x70a994ee }, { 0.5f, 0xc0a02c86, 0xb0d873b8 },
                                      { 0.75f, 0xe8ee4b4b, 0xd8f2705c }, { 0.9f,  0xf8ff9a3c, 0xf0f79a2e }, { 1.0f, 0xfffff0a8, 0xffffc414 } };
        t = juce::jlimit (0.0f, 1.0f, t);
        for (size_t i = 1; i < std::size (stops); ++i)
            if (t <= stops[i].at)
            {
                const auto& a = stops[i - 1];
                const auto& b = stops[i];
                return juce::Colour (dark ? a.dark : a.light).interpolatedWith (juce::Colour (dark ? b.dark : b.light), (t - a.at) / (b.at - a.at));
            }
        return juce::Colour (dark ? stops[5].dark : stops[5].light);
    }

    /** Einstellungen der Anzeige, im Zustand des Plugins gespeichert (keine Host-Parameter, ändern nie den Klang). */
    struct View
    {
        enum HeatPos { full = 0, top, bottom };
        juce::ValueTree& state;

        int get (const char* id, int fallback) const    { return (int) state.getProperty (id, fallback); }
        void set (const char* id, int v)                { state.setProperty (id, v, nullptr); }

        bool heat() const         { return get ("heat", 0) != 0; }
        int heatPos() const       { return juce::jlimit (0, 2, get ("heatPos", full)); }
        bool ruler() const        { return get ("ruler", 1) != 0; }
        int source() const        { return juce::jlimit (0, 3, get ("specSource", 0)); }
        int speed() const         { return juce::jlimit (0, 3, get ("specSpeed", 1)); }
        int order() const         { return juce::jlimit (Analyzer::minOrder, Analyzer::maxOrder, get ("specOrder", Analyzer::minOrder)); }
        float floorDb() const     { return -(float) juce::jlimit (60, 120, get ("specRange", 90)); }
        float tilt() const        { return (float) juce::jlimit (0, 60, get ("specTilt", 45)) * 0.1f; }   // Zehntel dB je Oktave

        void apply (Analyzer& a) const
        {
            static const float ms[][2] = { { 15.0f, 80.0f }, { 35.0f, 170.0f }, { 90.0f, 500.0f }, { 1200.0f, 1200.0f } };
            a.setSource (source());
            a.setSpeed (ms[speed()][0], ms[speed()][1]);
            a.setOrder (order());
        }

        juce::PopupMenu menu (std::function<void()> changed)
        {
            juce::PopupMenu m;
            const auto choice = [this, changed] (juce::PopupMenu& sub, const juce::String& text, const char* id, int value, int current)
            {
                sub.addItem (text, true, value == current, [this, changed, id, value] { set (id, value); changed(); });
            };
            const auto toggle = [this, changed, &m] (const char* key, const char* id, bool on)
            {
                m.addItem (pb::tr (key), true, on, [this, changed, id, on] { set (id, on ? 0 : 1); changed(); });
            };
            toggle ("label.heatmap", "heat", heat());
            juce::PopupMenu pos, src, spd, res, rng, tlt;
            choice (pos, pb::tr ("menu.heatFull"), "heatPos", full, heatPos());
            choice (pos, pb::tr ("menu.heatTop"), "heatPos", top, heatPos());
            choice (pos, pb::tr ("menu.heatBottom"), "heatPos", bottom, heatPos());
            m.addSubMenu (pb::tr ("menu.heatPos"), pos);
            toggle ("menu.ruler", "ruler", ruler());
            m.addSectionHeader (pb::tr ("param.analyzer"));
            choice (src, pb::tr ("choice.chan.mid"), "specSource", Analyzer::mid, source());
            choice (src, pb::tr ("choice.chan.side"), "specSource", Analyzer::side, source());
            choice (src, pb::tr ("menu.left"), "specSource", Analyzer::left, source());
            choice (src, pb::tr ("menu.right"), "specSource", Analyzer::right, source());
            m.addSubMenu (pb::tr ("menu.source"), src);
            choice (spd, pb::tr ("menu.fast"), "specSpeed", 0, speed());
            choice (spd, pb::tr ("menu.normal"), "specSpeed", 1, speed());
            choice (spd, pb::tr ("menu.slow"), "specSpeed", 2, speed());
            choice (spd, pb::tr ("menu.average"), "specSpeed", 3, speed());
            m.addSubMenu (pb::tr ("menu.speed"), spd);
            choice (res, pb::tr ("menu.normal"), "specOrder", 12, order());
            choice (res, pb::tr ("choice.lpq.high"), "specOrder", 13, order());
            choice (res, pb::tr ("choice.lpq.max"), "specOrder", 14, order());
            m.addSubMenu (pb::tr ("menu.resolution"), res);
            for (int d : { 60, 90, 120 })
                choice (rng, juce::String (d) + " dB", "specRange", d, juce::roundToInt (-floorDb()));
            m.addSubMenu (pb::tr ("menu.specRange"), rng);
            for (int t : { 0, 15, 30, 45, 60 })
                choice (tlt, pb::tr ("value.perOct", juce::String (t * 0.1, t % 10 == 0 ? 0 : 1)), "specTilt", t, juce::roundToInt (tilt() * 10.0f));
            m.addSubMenu (pb::tr ("menu.tilt"), tlt);
            return m;
        }
    };

    inline float xFor (double hz)    { return (float) ((std::log (hz) - std::log (10.0)) / std::log (3000.0) * W); }
    inline double hzFor (float x)    { return std::exp (std::log (10.0) + (double) x / W * std::log (3000.0)); }

    /** Typ-Namen (Anzeige, übersetzt) und Symbole (20 x 12) in der Reihenfolge von Eq2Dsp::Type. */
    inline juce::String typeName (int t)
    {
        static const char* keys[] = { "label.type.bell", "label.type.lowShelf", "label.type.highShelf", "label.type.lowCut",
                                      "label.type.highCut", "label.type.notch", "label.type.bandPass" };
        return pb::tr (keys[juce::jlimit (0, 6, t)]);
    }

    inline const juce::Path& typeIcon (int t)
    {
        static const juce::Path icons[] = {
            juce::Drawable::parseSVGPath ("M1 9C6 9 7 2 10 2S14 9 19 9"),
            juce::Drawable::parseSVGPath ("M1 3C6 3 7 3 10 6S14 9 19 9"),
            juce::Drawable::parseSVGPath ("M1 9C6 9 7 9 10 6S14 3 19 3"),
            juce::Drawable::parseSVGPath ("M1 11C4 4 7 3 10 3H19"),
            juce::Drawable::parseSVGPath ("M1 3H10C13 3 16 4 19 11"),
            juce::Drawable::parseSVGPath ("M1 3H8L10 11L12 3H19"),
            juce::Drawable::parseSVGPath ("M1 11C5 3 8 2 10 2S15 3 19 11") };
        return icons[juce::jlimit (0, 6, t)];
    }

    inline juce::Path powerIcon()   { return juce::Drawable::parseSVGPath ("M8 2v5.5M4.4 4.6a5 5 0 1 0 7.2 0"); }
    inline juce::Path trashIcon()   { return juce::Drawable::parseSVGPath ("M3 4.5h10M6.5 4.5V3h3v1.5M4.5 4.5l.6 8.5h5.8l.6-8.5"); }

    /** SVG-Symbol (Viewbox vb x vb) in box zeichnen, Strich in Viewbox-Einheiten. */
    inline void strokeIcon (juce::Graphics& g, const juce::Path& p, float viewBoxW, float viewBoxH, juce::Rectangle<float> box,
                            float strokeW, juce::Colour c)
    {
        auto path = p;
        path.applyTransform (juce::AffineTransform::scale (box.getWidth() / viewBoxW, box.getHeight() / viewBoxH)
                                 .translated (box.getX(), box.getY()));
        g.setColour (c);
        g.strokePath (path, juce::PathStrokeType (strokeW * box.getWidth() / viewBoxW, juce::PathStrokeType::curved,
                                                  juce::PathStrokeType::rounded));
    }

    /** Text-Kapsel der Anzeige (Skala, Freeze, Hinweis). */
    inline juce::Rectangle<float> capsule (juce::Graphics* g, juce::Point<float> topLeft, const juce::String& text, float h, float padX,
                                           const juce::Font& f, juce::Colour fill, juce::Colour border, juce::Colour textC)
    {
        const auto r = juce::Rectangle<float> (topLeft.x, topLeft.y, std::ceil (pro::textWidth (f, text) + 2.0f * padX), h);
        if (g != nullptr)
        {
            g->setColour (fill);
            g->fillRoundedRectangle (r, h * 0.5f);
            if (! border.isTransparent())
            {
                g->setColour (border);
                g->drawRoundedRectangle (r.reduced (0.5f), h * 0.5f - 0.5f, 1.0f);
            }
            pro::drawText (*g, text, r, f, textC);
        }
        return r;
    }

    //==============================================================================
    /** Gemeinsamer Zustand: Parameter, gewähltes Band, Band anlegen/löschen. */
    struct Model
    {
        Model (juce::AudioProcessorValueTreeState& p, std::atomic<int>& soloBand) : params (p), values (p), solo (soloBand) {}

        juce::AudioProcessorValueTreeState& params;
        eq2::Values values;
        std::atomic<int>& solo;
        int selected = -1;
        std::function<void()> selectionChanged;

        Eq2Dsp::Band band (int b) const   { return values.band (b); }

        void select (int b)
        {
            if (b == selected)
                return;
            selected = b;
            if (selectionChanged)
                selectionChanged();
        }

        void set (const juce::String& id, float plain)
        {
            if (auto* p = params.getParameter (id))
            {
                p->beginChangeGesture();
                p->setValueNotifyingHost (p->convertTo0to1 (plain));
                p->endChangeGesture();
            }
        }

        int createBand (Type t, float hz, float db)
        {
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
            {
                if (band (b).used)
                    continue;
                set (eq2::id (b, "type"), (float) (int) t);
                set (eq2::id (b, "freq"), juce::jlimit (eq2::minHz, eq2::maxHz, hz));
                set (eq2::id (b, "gain"), Eq2Dsp::hasGain (t) ? juce::jlimit (-eq2::maxGainDb, eq2::maxGainDb, std::round (db * 2.0f) / 2.0f) : 0.0f);
                set (eq2::id (b, "q"), Eq2Dsp::hasSlope (t) ? 0.707f : 1.0f);
                set (eq2::id (b, "slope"), 1.0f);
                set (eq2::id (b, "chan"), 0.0f);
                set (eq2::id (b, "dyn"), 0.0f);
                set (eq2::id (b, "on"), 1.0f);
                set (eq2::id (b, "used"), 1.0f);
                select (b);
                return b;
            }
            return -1;
        }

        void deleteBand (int b)
        {
            if (b < 0)
                return;
            if (solo.load() == b)
                solo.store (-1);
            set (eq2::id (b, "used"), 0.0f);
            if (selected == b)
                select (firstUsed());
        }

        void toggleOn (int b)       { if (b >= 0) set (eq2::id (b, "on"), band (b).on ? 0.0f : 1.0f); }
        void toggleSolo (int b)     { solo.store (solo.load() == b ? -1 : b); }

        int firstUsed() const
        {
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                if (band (b).used)
                    return b;
            return -1;
        }

        int numUsed() const
        {
            int n = 0;
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                n += band (b).used ? 1 : 0;
            return n;
        }

        void showBandMenu (juce::Component& target, int b, juce::Point<float> pos)
        {
            juce::PopupMenu menu;
            const auto hz = (float) hzFor (pos.x);
            if (b < 0)
            {
                menu.addSectionHeader (pb::tr ("menu.newBand"));
                for (int t = 0; t < 7; ++t)
                    menu.addItem (typeName (t), [this, t, hz] { createBand ((Type) t, hz, 0.0f); });
            }
            else
            {
                const auto x = band (b);
                menu.addSectionHeader (pb::tr ("label.band", b + 1));
                for (int t = 0; t < 7; ++t)
                    menu.addItem (typeName (t), true, (int) x.type == t, [this, b, t] { set (eq2::id (b, "type"), (float) t); });
                if (Eq2Dsp::hasSlope (x.type))
                {
                    juce::PopupMenu slopes;
                    for (int s = 0; s < eq2::slopeNames().size(); ++s)
                        slopes.addItem (pb::tr (eq2::slopeNames()[s]), true, x.slope == s, [this, b, s] { set (eq2::id (b, "slope"), (float) s); });
                    menu.addSubMenu (pb::tr ("label.slope"), slopes);
                }
                juce::PopupMenu notes;
                const int nearest = nearestNote (x.freqHz);
                for (int octave = 0; octave <= 9; ++octave)
                {
                    juce::PopupMenu sub;
                    for (int n = 12 * (octave + 1); n < 12 * (octave + 2); ++n)
                        sub.addItem (noteName (n), noteHz (n) >= eq2::minHz && noteHz (n) <= eq2::maxHz, n == nearest,
                                     [this, b, n] { set (eq2::id (b, "freq"), noteHz (n)); });
                    notes.addSubMenu (noteName (12 * (octave + 1)) + " - " + noteName (12 * (octave + 2) - 1), sub, true, nullptr,
                                      nearest / 12 == octave + 1);
                }
                menu.addSubMenu (pb::tr ("menu.toNote"), notes);
                juce::PopupMenu channels;
                for (int c = 0; c < eq2::channelNames().size(); ++c)
                    channels.addItem (pb::tr (eq2::channelNames()[c]), true, (int) x.channel == c, [this, b, c] { set (eq2::id (b, "chan"), (float) c); });
                menu.addSubMenu (pb::tr ("label.channel"), channels);
                menu.addSeparator();
                menu.addItem (pb::tr ("label.dynamic"), Eq2Dsp::hasGain (x.type), x.dynamic,
                              [this, b, on = x.dynamic] { set (eq2::id (b, "dyn"), on ? 0.0f : 1.0f); });
                menu.addItem (pb::tr ("menu.solo"), true, solo.load() == b, [this, b] { toggleSolo (b); });
                menu.addItem (pb::tr (x.on ? "menu.bandOff" : "menu.bandOn"), [this, b] { toggleOn (b); });
                menu.addItem (pb::tr ("menu.deleteBand"), [this, b] { deleteBand (b); });
            }
            menu.setLookAndFeel (&target.getLookAndFeel());
            menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (&target)
                                    .withTargetScreenArea (juce::Rectangle<int> (1, 1).withPosition (target.localPointToGlobal (pos.toInt()))));
        }
    };

    //==============================================================================
    /** Anzeige über den ganzen Inhalt (die Konsole liegt darüber; Klicks unterhalb von consoleTop gehen an die Konsole). */
    class Display : public juce::Component, public juce::SettableTooltipClient
    {
    public:
        Display (Model& m, Analyzer& a, const Eq2Dsp& d, std::function<double()> sr)
            : model (m), analyzer (a), dsp (d), view { m.params.state }, sampleRate (std::move (sr))
        {
            setWantsKeyboardFocus (true);
            setMouseClickGrabsKeyboardFocus (true);
            if (! model.params.state.hasProperty (rangeProperty))
                model.params.state.setProperty (rangeProperty, 12, nullptr);
        }

        bool frozen = false;

        bool hitTest (int, int y) override   { return (float) y < consoleTop; }

        float viewRange() const
        {
            const float r = (float) model.params.state.getProperty (rangeProperty, 12);
            return r <= 6.0f ? 6.0f : r <= 12.0f ? 12.0f : r <= 24.0f ? 24.0f : 36.0f;
        }

        float yFor (double db) const   { return Z - (float) db / viewRange() * 120.0f; }
        double dbFor (float y) const   { return (Z - y) / 120.0f * viewRange(); }

        void paint (juce::Graphics& g) override
        {
            const auto& look = pro::lookOf (*this);
            const auto& T = look.tokens();
            const auto acc = look.acc();
            const float R = viewRange();
            const auto settings = model.values.settings();
            const double sr = rate();

            const int mode = juce::roundToInt (model.values.analyzer->load());
            const bool heat = mode >= 1 && view.heat();
            view.apply (analyzer);
            if (heat)
                paintHeat (g, look.dark, sr);

            //--- Raster ------------------------------------------------------------------
            static const double gridHz[] = { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
            for (double f : gridHz)
            {
                g.setColour (f == 100 || f == 1000 || f == 10000 ? T.grid2 : T.grid);
                g.fillRect (juce::Rectangle<float> (xFor (f) - 0.5f, 0.0f, 1.0f, H));
            }
            for (int i = -3; i <= 3; ++i)
            {
                g.setColour (i == 0 ? T.grid2 : T.grid);
                g.fillRect (juce::Rectangle<float> (0.0f, yFor (R * (float) i / 3.0f) - 0.5f, W, 1.0f));
            }

            //--- Analyzer: Eingang als Fläche, Ausgang als Linie ----------------------------
            if (mode >= 1)
            {
                const auto specC = heat && view.heatPos() == View::full ? (look.dark ? juce::Colours::white : juce::Colour (0xff3a3f47))
                                 : look.dark ? juce::Colour (0xff9aa3ae) : juce::Colour (0xff7a818a);
                auto fill = spectrumPath (mode == 2 ? Analyzer::input : Analyzer::output, sr, true);
                const auto fb = fill.getBounds();
                g.setGradientFill (juce::ColourGradient::vertical (specC.withAlpha (heat && view.heatPos() == View::full ? 0.12f : look.dark ? 0.30f : 0.26f), fb.getY(),
                                                                   specC.withAlpha (look.dark ? 0.05f : 0.04f), juce::jmax (fb.getY() + 1.0f, consoleTop)));
                g.fillPath (fill);
                // Linie läuft zum Boden hin aus, damit ohne Klang kein Strich stehen bleibt
                g.setGradientFill (juce::ColourGradient::vertical (specC.withAlpha (look.dark ? 0.60f : 0.65f), consoleTop - 40.0f,
                                                                   specC.withAlpha (0.0f), consoleTop));
                g.strokePath (spectrumPath (Analyzer::output, sr, false),
                              juce::PathStrokeType (1.2f, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
            }

            //--- Kurven -----------------------------------------------------------------
            const int n = (int) xs.size();
            std::vector<double> total ((size_t) n, 1.0), side ((size_t) n, 1.0), mag ((size_t) n), edge ((size_t) n);
            bool anyMs = false;
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
            {
                const auto band = settings.bands[(size_t) b];
                if (! band.active())
                    continue;
                const double gainDb = Eq2Dsp::hasGain (band.type) ? band.gainDb * settings.scale : 0.0;
                const double live = band.isDynamic() ? dsp.getDynamicOffset (b) : 0.0;
                Eq2Dsp::bandMagnitudes (band, gainDb + live, sr, hzs.data(), n, mag.data());
                for (int i = 0; i < n; ++i)
                {
                    if (band.channel != Eq2Dsp::Channel::side) total[(size_t) i] *= mag[(size_t) i];
                    if (band.channel != Eq2Dsp::Channel::mid)  side[(size_t) i] *= mag[(size_t) i];
                }
                anyMs = anyMs || band.channel != Eq2Dsp::Channel::stereo;
            }

            const auto curve = curvePath (total, -4.0f, H);

            // Fläche zwischen Kurve und 0 dB (nach unten höchstens 120 px)
            juce::Path area;
            for (int i = 0; i < n; ++i)
            {
                const float y = juce::jmin (Z + 120.0f, curveY (total[(size_t) i], -4.0f, H));
                if (i == 0) area.startNewSubPath (xs[(size_t) i], y); else area.lineTo (xs[(size_t) i], y);
            }
            area.lineTo (W, Z);
            area.lineTo (0.0f, Z);
            area.closeSubPath();
            const auto ab = area.getBounds();
            g.setGradientFill (juce::ColourGradient::vertical (acc.withAlpha (look.dark ? 0.30f : 0.22f), ab.getY(),
                                                               acc.withAlpha (0.0f), juce::jmax (ab.getY() + 1.0f, ab.getBottom())));
            g.fillPath (area);

            // Bewegungsbereich des gewählten dynamischen Bandes: statisch .. statisch + Range
            const int sel = model.selected;
            if (sel >= 0 && settings.bands[(size_t) sel].isDynamic())
            {
                const auto band = settings.bands[(size_t) sel];
                const double gainDb = band.gainDb * settings.scale;
                Eq2Dsp::bandMagnitudes (band, gainDb, sr, hzs.data(), n, mag.data());
                Eq2Dsp::bandMagnitudes (band, gainDb + band.rangeDb, sr, hzs.data(), n, edge.data());
                juce::Path dyn;
                for (int i = 0; i < n; ++i)
                {
                    const float y = curveY (mag[(size_t) i], -4.0f, H + 4.0f);
                    if (i == 0) dyn.startNewSubPath (xs[(size_t) i], y); else dyn.lineTo (xs[(size_t) i], y);
                }
                for (int i = n; --i >= 0;)
                    dyn.lineTo (xs[(size_t) i], curveY (edge[(size_t) i], -4.0f, H + 4.0f));
                dyn.closeSubPath();
                g.setColour (look.A (0.3f));
                g.fillPath (dyn);
            }

            // Seite (nur wenn Bänder auf Mitte/Seite liegen): gestrichelt
            if (anyMs)
            {
                juce::Path dashed;
                const float dashes[] = { 5.0f, 4.0f };
                juce::PathStrokeType (1.3f).createDashedStroke (dashed, curvePath (side, -4.0f, H), dashes, 2);
                g.setColour (T.muted.withAlpha (0.7f));
                g.fillPath (dashed);
            }

            const auto stroke = [&] (float w, juce::Colour c)
            {
                g.setColour (c);
                g.strokePath (curve, juce::PathStrokeType (w, juce::PathStrokeType::curved, juce::PathStrokeType::rounded));
            };
            stroke (12.0f, acc.withAlpha (look.dark ? 0.10f : 0.07f));
            stroke (5.0f, acc.withAlpha (look.dark ? 0.22f : 0.14f));
            stroke (2.0f, curveColour (look));

            //--- Range-Griff des gewählten dynamischen Bandes --------------------------------
            if (sel >= 0 && settings.bands[(size_t) sel].isDynamic())
            {
                const auto band = settings.bands[(size_t) sel];
                const auto c = pointFor (band);
                const float yr = rangeY (band);
                juce::Path line, dl;
                line.startNewSubPath (c.x, c.y);
                line.lineTo (c.x, yr);
                const float dots[] = { 2.0f, 3.0f };
                juce::PathStrokeType (rangeHot || rangeDrag ? 1.6f : 1.2f).createDashedStroke (dl, line, dots, 2);
                g.setColour (look.A (0.7f));
                g.fillPath (dl);
                const auto grip = juce::Rectangle<float> (rangeHot || rangeDrag ? 16.0f : 12.0f, rangeHot || rangeDrag ? 6.0f : 4.0f)
                                      .withCentre ({ c.x, yr });
                g.setColour (acc);
                g.fillRoundedRectangle (grip, grip.getHeight() * 0.5f);
            }

            //--- Bandpunkte -------------------------------------------------------------
            const int soloed = model.solo.load();
            for (int pass = 0; pass < 2; ++pass)   // gewähltes Band zuletzt (oben)
                for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                {
                    const auto band = settings.bands[(size_t) b];
                    if (! band.used || (pass == 1) != (b == sel))
                        continue;
                    const auto c = pointFor (band);
                    const bool isSel = b == sel;
                    const float grow = (b == hovered || b == dragging) ? pro::interact::hoverGrow : 1.0f;
                    if (isSel)
                    {
                        g.setColour (look.A (look.dark ? 0.18f : 0.14f));
                        g.fillEllipse (juce::Rectangle<float> (44.0f, 44.0f).withCentre (c));
                    }
                    if (band.dynamic && Eq2Dsp::hasGain (band.type))
                    {
                        juce::Path ring, dashed;
                        ring.addEllipse (juce::Rectangle<float> (38.0f, 38.0f).withCentre (c));
                        const float d[] = { 3.0f, 3.0f };
                        juce::PathStrokeType (1.2f).createDashedStroke (dashed, ring, d, 2);
                        g.setColour (acc);
                        g.fillPath (dashed);
                    }
                    const auto dot = juce::Rectangle<float> (20.0f * grow, 20.0f * grow).withCentre (c);
                    const auto fill = isSel ? acc : band.on ? (look.dark ? juce::Colour (0xff1c1f24) : juce::Colours::white)
                                                            : (look.dark ? juce::Colour (0xff15171a) : juce::Colour (0xffeef0f2));
                    const auto edgeC = isSel ? curveColour (look) : band.on ? acc : T.faint;
                    g.setColour (fill);
                    g.fillEllipse (dot);
                    g.setColour (edgeC);
                    g.drawEllipse (dot.reduced (0.75f), 1.5f);
                    pro::drawText (g, juce::String (b + 1), dot.withSizeKeepingCentre (20.0f, 14.0f), pro::font (11.0f, pro::Weight::bold, 0.0f, true),
                                   isSel ? T.ink : band.on ? T.text : T.faint);
                    if (band.channel != Eq2Dsp::Channel::stereo)
                        pro::drawText (g, band.channel == Eq2Dsp::Channel::mid ? "M" : "S",
                                       juce::Rectangle<float> (16.0f, 12.0f).withCentre (c.translated (0.0f, -24.0f)),
                                       pro::font (10.0f, pro::Weight::bold), T.muted);
                    if (b == soloed)
                        pro::drawText (g, "S", juce::Rectangle<float> (14.0f, 14.0f).withCentre (c.translated (16.0f, -14.0f)),
                                       pro::font (10.0f, pro::Weight::bold), look.accText());
                }

            //--- Skalen -----------------------------------------------------------------
            const auto sf = pro::font (10.0f, pro::Weight::semiBold, 0.0f, true);
            static const char* gridText[] = { "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k" };
            for (int i = 0; i < 10; ++i)
                pro::drawText (g, gridText[i], { xFor (gridHz[i]) + 4.0f, Z + 128.0f, 40.0f, pro::lineHeight (10.0f) }, sf, T.faint,
                               juce::Justification::centredLeft);
            for (int i = -3; i <= 3; ++i)
            {
                const float db = R * (float) i / 3.0f;
                const auto text = i == 0 ? juce::String ("0") : pro::fmt::realMinus ((i > 0 ? "+" : "-") + juce::String (juce::roundToInt (std::abs (db))));
                pro::drawText (g, text, { W - 12.0f - 40.0f, yFor (db) - 15.0f, 40.0f, pro::lineHeight (10.0f) }, sf, T.faint,
                               juce::Justification::centredRight);
            }

            if (view.ruler())
                paintRuler (g, T);

            //--- Chips oben ---------------------------------------------------------------
            const float chipY = chipTop();
            const auto cf = pro::font (11.5f, pro::Weight::bold, 0.0f, true);
            scaleChip = capsule (&g, { 14.0f, chipY }, pb::tr ("label.viewRange", juce::roundToInt (R)), 24.0f, 10.0f, cf, T.ctrl, T.line2, T.text);
            freezeChip = capsule (&g, { scaleChip.getRight() + 6.0f, chipY }, pb::tr ("label.freeze"), 24.0f, 10.0f, cf,
                                  frozen ? look.A (0.16f) : T.ctrl, frozen ? acc : T.line2,
                                  frozen ? (look.dark ? acc : T.text) : T.muted);
            heatChip = capsule (&g, { freezeChip.getRight() + 6.0f, chipY }, pb::tr ("label.heatmap"), 24.0f, 10.0f, cf,
                                heat ? look.A (0.16f) : T.ctrl, heat ? acc : T.line2, heat ? (look.dark ? acc : T.text) : T.muted);
            viewChip = capsule (&g, { heatChip.getRight() + 6.0f, chipY }, pb::tr ("label.view"), 24.0f, 10.0f, cf, T.ctrl, T.line2, T.muted);
            if (soloed >= 0)
                capsule (&g, { viewChip.getRight() + 6.0f, chipY }, pb::tr ("label.soloBand", soloed + 1), 24.0f, 10.0f, cf,
                         look.A (0.16f), acc, look.dark ? acc : T.text);

            const auto hf = pro::font (11.5f, pro::Weight::semiBold, 0.0f, true);
            const auto hint = pb::tr ("hint.display");
            const float hw = std::ceil (pro::textWidth (hf, hint) + 18.0f);
            capsule (&g, { W - (view.ruler() ? 56.0f : 14.0f) - hw, chipY }, hint, 22.0f, 9.0f, hf, T.ctrl, juce::Colours::transparentBlack, T.muted);
        }

        //--- Maus --------------------------------------------------------------------
        void mouseMove (const juce::MouseEvent& e) override
        {
            const bool r = onRange (e.position);
            const int h = r ? -1 : hitBand (e.position);
            if (h != hovered || r != rangeHot)
            {
                hovered = h;
                rangeHot = r;
                repaint();
            }
            setMouseCursor (r ? juce::MouseCursor::UpDownResizeCursor
                              : h >= 0 ? juce::MouseCursor::DraggingHandCursor : juce::MouseCursor::CrosshairCursor);
        }

        void mouseExit (const juce::MouseEvent&) override   { hovered = -1; rangeHot = false; repaint(); }

        void mouseDown (const juce::MouseEvent& e) override
        {
            if (scaleChip.contains (e.position))
            {
                const float R = viewRange();
                model.params.state.setProperty (rangeProperty, R <= 6.0f ? 12 : R <= 12.0f ? 24 : R <= 24.0f ? 36 : 6, nullptr);
                repaint();
                return;
            }
            if (freezeChip.contains (e.position))
            {
                frozen = ! frozen;
                repaint();
                return;
            }
            if (heatChip.contains (e.position) && ! e.mods.isPopupMenu())
            {
                const bool on = ! view.heat();
                view.set ("heat", on ? 1 : 0);
                if (on && juce::roundToInt (model.values.analyzer->load()) == 0)   // ohne Analyzer gäbe es nichts zu sehen
                    model.set ("analyzer", 2.0f);
                repaint();
                return;
            }
            if (viewChip.contains (e.position) || heatChip.contains (e.position))
            {
                auto menu = view.menu ([safe = juce::Component::SafePointer<Display> (this)] { if (safe != nullptr) safe->repaint(); });
                menu.setLookAndFeel (&getLookAndFeel());
                menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (this)
                                    .withTargetScreenArea (localAreaToGlobal (viewChip.toNearestInt())));
                return;
            }

            const bool r = onRange (e.position);
            const int b = r ? model.selected : hitBand (e.position);
            if (e.mods.isPopupMenu())
            {
                if (b >= 0)
                    model.select (b);
                model.showBandMenu (*this, b, e.position);
                return;
            }
            if (r)
            {
                rangeDrag = true;
                rangeStartY = e.position.y;
                rangeStartDb = model.band (b).rangeDb;
                param (eq2::id (b, "range"))->beginChangeGesture();
                return;
            }
            if (b < 0)
                return;

            model.select (b);
            dragging = b;
            const auto band = model.band (b);
            dragHasGain = Eq2Dsp::hasGain (band.type);
            dragStart = e.position;
            startHz = band.freqHz;
            startDb = band.gainDb;
            dragOffset = pointFor (band) - e.position;
            param (eq2::id (b, "freq"))->beginChangeGesture();
            if (dragHasGain)
                param (eq2::id (b, "gain"))->beginChangeGesture();
        }

        void mouseDrag (const juce::MouseEvent& e) override
        {
            const bool fine = e.mods.isShiftDown();
            if (rangeDrag)
            {
                auto* p = param (eq2::id (model.selected, "range"));
                const auto& nr = p->getNormalisableRange();
                const float db = eq2::rangeHandle::dragged (rangeStartDb, e.position.y - rangeStartY, viewRange() / 120.0f, fine, nr.start, nr.end);
                p->setValueNotifyingHost (p->convertTo0to1 (db));
                repaint();
                return;
            }
            if (dragging < 0)
                return;

            float hz, db;
            if (fine)
            {
                const auto d = (e.position - dragStart) * pro::interact::fineFactor;
                hz = (float) (startHz * std::pow (3000.0, d.x / W));
                db = startDb - d.y / 120.0f * viewRange();
            }
            else
            {
                const auto pos = e.position + dragOffset;
                hz = (float) hzFor (juce::jlimit (0.0f, W, pos.x));
                db = (float) dbFor (pos.y);
            }
            setValue (eq2::id (dragging, "freq"), juce::jlimit (eq2::minHz, eq2::maxHz, hz));
            if (dragHasGain)
                setValue (eq2::id (dragging, "gain"), juce::jlimit (-eq2::maxGainDb, eq2::maxGainDb, std::round (db * 10.0f) / 10.0f));
            repaint();
        }

        void mouseUp (const juce::MouseEvent&) override
        {
            if (rangeDrag)
            {
                param (eq2::id (model.selected, "range"))->endChangeGesture();
                rangeDrag = false;
            }
            if (dragging >= 0)
            {
                param (eq2::id (dragging, "freq"))->endChangeGesture();
                if (dragHasGain)
                    param (eq2::id (dragging, "gain"))->endChangeGesture();
                dragging = -1;
            }
            repaint();
        }

        void mouseDoubleClick (const juce::MouseEvent& e) override
        {
            if (e.mods.isPopupMenu() || scaleChip.contains (e.position) || freezeChip.contains (e.position)
                || heatChip.contains (e.position) || viewChip.contains (e.position))
                return;
            if (onRange (e.position))
            {
                auto* p = param (eq2::id (model.selected, "range"));
                if (rangeDrag)
                    p->setValueNotifyingHost (p->getDefaultValue());
                else
                    model.set (eq2::id (model.selected, "range"), p->convertFrom0to1 (p->getDefaultValue()));
                return;
            }
            if (const int b = hitBand (e.position); b >= 0)
            {
                model.toggleOn (b);
                return;
            }
            model.createBand (Type::bell, (float) hzFor (e.position.x), (float) dbFor (e.position.y));
        }

        void mouseWheelMove (const juce::MouseEvent& e, const juce::MouseWheelDetails& w) override
        {
            int b = hitBand (e.position);
            if (b < 0)
                b = model.selected;
            if (b < 0 || ! model.band (b).used)
                return;
            const float delta = (std::abs (w.deltaY) > std::abs (w.deltaX) ? w.deltaY : -w.deltaX) * (w.isReversed ? -1.0f : 1.0f);
            const float factor = std::exp (delta * (e.mods.isShiftDown() ? 0.5f : 2.0f));
            model.set (eq2::id (b, "q"), juce::jlimit (eq2::minQ, eq2::maxQ, model.band (b).q * factor));
            model.select (b);
        }

        bool keyPressed (const juce::KeyPress& key) override
        {
            if ((key == juce::KeyPress::deleteKey || key == juce::KeyPress::backspaceKey) && model.selected >= 0)
            {
                model.deleteBand (model.selected);
                return true;
            }
            return false;
        }

        juce::String getTooltip() override
        {
            return rangeHot || rangeDrag ? pb::tr ("tip.rangeLine") : juce::String();
        }

        void resized() override
        {
            xs.clear();
            hzs.clear();
            for (float x = 0.0f; x <= W + 0.01f; x += 2.0f)
            {
                xs.push_back (x);
                hzs.push_back (hzFor (x));
            }
        }

    private:
        static constexpr const char* rangeProperty = "viewRange";

        double rate() const   { const auto r = sampleRate(); return r > 0.0 ? r : 48000.0; }

        static juce::Colour curveColour (const pro::Look& look)
        {
            return look.dark ? juce::Colour (0xffb8fbfc) : look.acc();   // Mockup curveC
        }

        juce::RangedAudioParameter* param (const juce::String& id) const   { return model.params.getParameter (id); }

        void setValue (const juce::String& id, float plain)
        {
            if (auto* p = param (id))
                p->setValueNotifyingHost (p->convertTo0to1 (plain));
        }

        float curveY (double magnitude, float lo, float hi) const
        {
            return juce::jlimit (lo, hi, yFor (20.0 * std::log10 (juce::jmax (1.0e-9, magnitude))));
        }

        juce::Path curvePath (const std::vector<double>& m, float lo, float hi) const
        {
            juce::Path p;
            for (size_t i = 0; i < xs.size(); ++i)
            {
                const float y = curveY (m[i], lo, hi);
                if (i == 0) p.startNewSubPath (xs[i], y); else p.lineTo (xs[i], y);
            }
            return p;
        }

        juce::Point<float> pointFor (const Eq2Dsp::Band& b) const
        {
            const float R = viewRange();
            const float y = Eq2Dsp::hasGain (b.type) ? yFor (juce::jlimit (-R, R, b.gainDb * model.values.scale->load() / 100.0f)) : Z;
            return { juce::jlimit (0.0f, W, xFor (b.freqHz)), y };
        }

        float rangeY (const Eq2Dsp::Band& b) const
        {
            const float R = viewRange();
            return yFor (juce::jlimit (-R, R, b.gainDb * model.values.scale->load() / 100.0f + b.rangeDb));
        }

        bool onRange (juce::Point<float> p) const
        {
            const int s = model.selected;
            if (s < 0 || ! model.band (s).isDynamic())
                return false;
            const auto band = model.band (s);
            const auto c = pointFor (band);
            return eq2::rangeHandle::grabs (p.x, p.y, c.x, c.y, rangeY (band));
        }

        int hitBand (juce::Point<float> p) const
        {
            int best = -1;
            float bestDist = 13.0f;
            for (int pass = 0; pass < 2; ++pass)   // gewähltes Band zuerst
                for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                {
                    if ((pass == 0) != (b == model.selected))
                        continue;
                    const auto band = model.band (b);
                    if (! band.used)
                        continue;
                    const float d = pointFor (band).getDistanceFrom (p);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        best = b;
                    }
                }
            return best;
        }

        float chipTop() const   { return view.ruler() ? 34.0f : 12.0f; }

        /** Heatmap: je Frequenz ein senkrechter Strich, die Farbe zeigt den Pegel. Ganze Fläche (unter der Klangkurve
            kräftiger) oder als Streifen oben bzw. unten. */
        void paintHeat (juce::Graphics& g, bool dark, double sr)
        {
            constexpr int columns = 1920;   // zwei je Design-Pixel, damit einzelne Töne schmal bleiben
            if (heatRow.isNull())
            {
                heatRow = juce::Image (juce::Image::ARGB, columns, 1, true, juce::SoftwareImageType());
                for (int i = 0; i <= columns; ++i)
                    heatHz.push_back (hzFor ((float) i * W / (float) columns));
            }
            const auto stream = Analyzer::output;
            const float floorDb = view.floorDb(), tilt = view.tilt(), lo = floorDb * 0.78f, hi = -20.0f;
            {
                juce::Image::BitmapData row (heatRow, juce::Image::BitmapData::writeOnly);
                for (int i = 0; i < columns; ++i)
                {
                    const double a = heatHz[(size_t) i], b = heatHz[(size_t) i + 1];
                    const float db = b >= sr * 0.5 ? -200.0f
                                                   : analyzer.peakDb (stream, a, b, sr) + tilt * (float) std::log2 (a / 1000.0);
                    row.setPixelColour (i, 0, heatColour ((db - lo) / (hi - lo), dark));
                }
            }

            const juce::Graphics::ScopedSaveState save (g);
            const auto draw = [&] (juce::Rectangle<float> r, float alpha)
            {
                g.setOpacity (alpha);
                g.drawImage (heatRow, r, juce::RectanglePlacement::stretchToFit);
            };
            switch (view.heatPos())
            {
                case View::top:     draw ({ 0.0f, chipTop() + 30.0f, W, 26.0f }, 0.95f); break;
                case View::bottom:  draw ({ 0.0f, consoleTop - 44.0f, W, 26.0f }, 0.95f); break;
                default:
                    draw ({ 0.0f, 0.0f, W, consoleTop }, dark ? 0.58f : 0.50f);
                    g.reduceClipRegion (spectrumPath (stream, sr, true));
                    draw ({ 0.0f, 0.0f, W, consoleTop }, dark ? 0.50f : 0.45f);
                    break;
            }
        }

        /** Ganz oben: Oktaven (C1..C10) und darunter die Namen der Frequenzbereiche. */
        static void paintRuler (juce::Graphics& g, const pro::Tokens& T)
        {
            const auto f = pro::font (9.5f, pro::Weight::semiBold, 0.0f, true);
            const float h = pro::lineHeight (9.5f);
            for (int octave = 0; octave <= 10; ++octave)
            {
                const float x = xFor (noteHz (12 * (octave + 1)));
                g.setColour (T.line2);
                g.fillRect (juce::Rectangle<float> (x - 0.5f, 0.0f, 1.0f, 13.0f));
                pro::drawText (g, noteName (12 * (octave + 1)), { x + 4.0f, 1.0f, 30.0f, h }, f, T.muted, juce::Justification::centredLeft);
            }
            struct Region { float lo, hi; const char* key; };
            static const Region regions[] = { { 20, 60, "region.sub" }, { 60, 250, "region.bass" }, { 250, 500, "region.lowMid" },
                                              { 500, 2000, "region.mid" }, { 2000, 4000, "region.highMid" }, { 4000, 6000, "region.presence" },
                                              { 6000, 20000, "region.treble" } };
            const auto rf = pro::font (9.0f, pro::Weight::bold, 0.06f);
            for (const auto& r : regions)
            {
                const juce::Rectangle<float> box (xFor (r.lo) + 1.0f, 14.0f, xFor (r.hi) - xFor (r.lo) - 2.0f, 14.0f);
                g.setColour (T.ctrl);
                g.fillRoundedRectangle (box, 3.0f);
                pro::drawText (g, pro::upper (pb::tr (r.key)), box, rf, T.muted);
            }
        }

        juce::Path spectrumPath (Analyzer::Stream s, double sr, bool closed) const
        {
            // Pegel mit Neigung (3 dB/Okt: rosa Rauschen liegt waagrecht), Höhe siehe specY
            juce::Path path;
            const double nyquist = sr * 0.5;
            levels.clear();
            const float floorDb = view.floorDb(), tilt = view.tilt();
            for (size_t i = 0; i < xs.size(); ++i)
            {
                const double hz = hzs[i];
                if (hz >= nyquist)
                    break;
                const double width = hz * 0.1;   // etwa 1/7 Oktave
                const float db = analyzer.levelDb (s, hz, width, sr) + tilt * (float) std::log2 (hz / 1000.0);
                levels.push_back (specY (db, floorDb));
            }
            if (levels.empty())
                return path;

            pb::smooth::gaussian (levels, 3.0f, scratch);   // Punkte liegen 2 px auseinander
            specPts.resize (levels.size());
            for (size_t i = 0; i < levels.size(); ++i)
                specPts[i] = { xs[i], levels[i] };

            if (closed)
                path.startNewSubPath (specPts.front().x, consoleTop);
            pb::smooth::addCurve (path, specPts, ! closed);
            if (closed)
            {
                path.lineTo (specPts.back().x, consoleTop);
                path.closeSubPath();
            }
            return path;
        }

        Model& model;
        Analyzer& analyzer;
        const Eq2Dsp& dsp;
        View view;
        std::function<double()> sampleRate;
        juce::Image heatRow;
        std::vector<double> heatHz;
        std::vector<float> xs;
        std::vector<double> hzs;
        mutable std::vector<float> levels, scratch;
        mutable std::vector<juce::Point<float>> specPts;
        mutable juce::Rectangle<float> scaleChip, freezeChip, heatChip, viewChip;
        int hovered = -1, dragging = -1;
        bool rangeHot = false, rangeDrag = false, dragHasGain = false;
        juce::Point<float> dragStart, dragOffset;
        float startHz = 1000.0f, startDb = 0.0f, rangeStartY = 0.0f, rangeStartDb = 0.0f;
    };

    //==============================================================================
    /** Linker Block der Konsole: Band n · Typ, An/Aus, Löschen, Typ-Symbole, Channel (Pillen als Kind), Bandauswahl. */
    class Strip : public juce::Component, public juce::SettableTooltipClient
    {
    public:
        explicit Strip (Model& m) : model (m) {}

        static constexpr int width = 236, height = 120;
        static constexpr float row1 = 0.0f, row2 = 31.0f, row3 = 64.0f, row4 = 95.0f;

        /** Pillen "Channel" für das gewählte Band (neu bei Bandwechsel). */
        void rebind()
        {
            channel.reset();
            const int b = model.selected;
            if (b < 0)
                return;
            channel = std::make_unique<pro::Pills> (model.params, eq2::id (b, "chan"), 22, 9, 11.0f);
            addAndMakeVisible (*channel);
            layoutChannel();
        }

        void layoutChannel()
        {
            if (channel != nullptr)
            {
                const float cw = pro::textWidth (capFont(), pro::upper (pb::tr ("label.channel")));
                channel->setBounds ((int) std::ceil (cw + 8.0f), (int) row3, channel->preferredSize().x, 22);
            }
        }

        void paint (juce::Graphics& g) override
        {
            const auto& look = pro::lookOf (*this);
            const auto& T = look.tokens();
            const auto acc = look.acc();
            const int b = model.selected;
            const bool has = b >= 0 && model.band (b).used;
            const auto band = has ? model.band (b) : Eq2Dsp::Band();

            // Zeile 1: BAND n  Typ ............ [An/Aus] [Löschen]
            const auto cap = pro::upper (pb::tr ("label.band", has ? juce::String (b + 1) : juce::String::charToString ((juce::juce_wchar) 0x2013)));
            const float cw = pro::textWidth (capFont(), cap);
            pro::drawText (g, cap, { 0.0f, row1, cw + 1.0f, 22.0f }, capFont(), T.muted, juce::Justification::centredLeft);
            pro::drawText (g, has ? typeName ((int) band.type) : pb::tr ("label.noBand"), { cw + 10.0f, row1 - 1.0f, 150.0f, 24.0f },
                           pro::font (17.0f, pro::Weight::bold), T.text, juce::Justification::centredLeft);
            if (! has)
            {
                drawTabs (g, look, -1);
                return;
            }
            drawButton (g, look, onBox(), band.on, powerIcon(), 1.9f);
            drawButton (g, look, deleteBox(), false, trashIcon(), 1.6f);

            // Zeile 2: Typ-Symbole
            for (int t = 0; t < 7; ++t)
            {
                const auto r = typeBox (t);
                const bool on = (int) band.type == t;
                g.setColour (on ? look.A (look.dark ? 0.18f : 0.12f) : T.ctrl);
                g.fillRoundedRectangle (r, 6.0f);
                if (on)
                {
                    g.setColour (acc);
                    g.drawRoundedRectangle (r.reduced (0.5f), 5.5f, 1.0f);
                }
                strokeIcon (g, typeIcon (t), 20.0f, 12.0f, r.withSizeKeepingCentre (20.0f, 12.0f), 1.7f,
                            on ? (look.dark ? acc : T.text) : (hoverType == t ? T.text : T.muted));
            }

            // Zeile 3: CHANNEL (Pillen sind ein Kind)
            pro::drawText (g, pro::upper (pb::tr ("label.channel")), { 0.0f, row3, 120.0f, 22.0f }, capFont(), T.muted,
                           juce::Justification::centredLeft);

            // Zeile 4: Bandauswahl
            drawTabs (g, look, b);
        }

        void mouseMove (const juce::MouseEvent& e) override
        {
            int t = -1;
            for (int i = 0; i < 7; ++i)
                if (typeBox (i).contains (e.position))
                    t = i;
            if (t != hoverType)
            {
                hoverType = t;
                repaint();
            }
        }

        void mouseExit (const juce::MouseEvent&) override   { hoverType = -1; repaint(); }

        void mouseUp (const juce::MouseEvent& e) override
        {
            if (! e.mouseWasClicked())
                return;
            const auto p = e.position;
            const int b = model.selected;
            const bool has = b >= 0 && model.band (b).used;
            if (has && onBox().contains (p))       { model.toggleOn (b); repaint(); return; }
            if (has && deleteBox().contains (p))   { model.deleteBand (b); repaint(); return; }
            if (has)
                for (int t = 0; t < 7; ++t)
                    if (typeBox (t).contains (p))
                    {
                        model.set (eq2::id (b, "type"), (float) t);
                        repaint();
                        return;
                    }
            for (auto& [box, band] : tabs())
                if (box.contains (p))
                {
                    if (band >= 0)
                        model.select (band);
                    else
                        model.createBand (Type::bell, 1000.0f, 0.0f);
                    repaint();
                    return;
                }
        }

        juce::String getTooltip() override
        {
            const auto p = getMouseXYRelative().toFloat();
            if (onBox().contains (p))       return pb::tr ("tip.bandOnOff");
            if (deleteBox().contains (p))   return pb::tr ("tip.deleteBand");
            for (int t = 0; t < 7; ++t)
                if (typeBox (t).contains (p))
                    return typeName (t);
            return {};
        }

    private:
        static juce::Font capFont()   { return pro::font (10.5f, pro::Weight::bold, 0.13f); }
        static juce::Rectangle<float> onBox()          { return { (float) width - 24.0f - 10.0f - 24.0f, row1, 24.0f, 22.0f }; }
        static juce::Rectangle<float> deleteBox()      { return { (float) width - 24.0f, row1, 24.0f, 22.0f }; }
        static juce::Rectangle<float> typeBox (int t)  { return { (float) t * 31.0f, row2, 28.0f, 24.0f }; }

        /** Reiter der angelegten Bänder (17 x 22, Abstand 4) und "+" (Band -1). */
        std::vector<std::pair<juce::Rectangle<float>, int>> tabs() const
        {
            std::vector<std::pair<juce::Rectangle<float>, int>> list;
            float x = 0.0f;
            for (int b = 0; b < Eq2Dsp::maxBands; ++b)
                if (model.band (b).used)
                {
                    list.push_back ({ { x, row4, 17.0f, 22.0f }, b });
                    x += 21.0f;
                }
            if (model.numUsed() < Eq2Dsp::maxBands)
                list.push_back ({ { x, row4, 17.0f, 22.0f }, -1 });
            return list;
        }

        void drawTabs (juce::Graphics& g, const pro::Look& look, int sel) const
        {
            const auto& T = look.tokens();
            for (auto& [box, b] : tabs())
            {
                const auto r = box.reduced (0.0f, 1.0f);
                if (b < 0)
                {
                    juce::Path p, dashed;
                    p.addRoundedRectangle (r.reduced (0.5f), 4.5f);
                    const float d[] = { 3.0f, 2.0f };
                    juce::PathStrokeType (1.0f).createDashedStroke (dashed, p, d, 2);
                    g.setColour (T.line2);
                    g.fillPath (dashed);
                    pro::drawText (g, "+", r, pro::font (12.0f, pro::Weight::bold), T.muted);
                    continue;
                }
                const bool on = b == sel;
                if (on)
                {
                    g.setColour (look.acc());
                    g.fillRoundedRectangle (r, 5.0f);
                }
                else
                {
                    g.setColour (T.line2);
                    g.drawRoundedRectangle (r.reduced (0.5f), 4.5f, 1.0f);
                }
                pro::drawText (g, juce::String (b + 1), r, pro::font (10.0f, pro::Weight::bold, 0.0f, true), on ? T.ink : T.muted);
            }
        }

        static void drawButton (juce::Graphics& g, const pro::Look& look, juce::Rectangle<float> r, bool on, const juce::Path& icon, float sw)
        {
            const auto& T = look.tokens();
            if (on)
            {
                g.setColour (look.A (look.dark ? 0.18f : 0.12f));
                g.fillRoundedRectangle (r, 6.0f);
            }
            g.setColour (on ? look.acc() : T.line2);
            g.drawRoundedRectangle (r.reduced (0.5f), 5.5f, 1.0f);
            strokeIcon (g, icon, 16.0f, 16.0f, r.withSizeKeepingCentre (12.0f, 12.0f), sw, on ? (look.dark ? look.acc() : T.text) : T.muted);
        }

        Model& model;
        std::unique_ptr<pro::Pills> channel;
        int hoverType = -1;
    };

    //==============================================================================
    /** Trennlinie der Konsole und Beschriftung "Trigger". */
    class ConsoleDeco : public juce::Component
    {
    public:
        ConsoleDeco()                    { setInterceptsMouseClicks (false, false); }
        float triggerAlpha = 1.0f;
        juce::Rectangle<float> triggerCaption;

        void paint (juce::Graphics& g) override
        {
            const auto& look = pro::lookOf (*this);
            const auto& T = look.tokens();
            g.setColour (T.line);
            g.fillRect (juce::Rectangle<float> (640.0f, 14.0f, 1.0f, consoleH - 28.0f));
            if (! triggerCaption.isEmpty())
                pro::drawText (g, pro::upper (pb::tr ("label.trigger")), triggerCaption, pro::font (10.5f, pro::Weight::bold, 0.13f),
                               T.muted.withMultipliedAlpha (triggerAlpha));
        }
    };

    //==============================================================================
    /** Steilheit der Cut-Filter (Mockup "fields"): Beschriftung oben, Kapsel mit dem Wert; Klick öffnet die Liste,
        Mausrad schaltet eine Stufe weiter. */
    class SlopeField : public juce::Component,
                       public juce::SettableTooltipClient,
                       private juce::AudioProcessorParameter::Listener,
                       private juce::AsyncUpdater
    {
    public:
        SlopeField (juce::AudioProcessorValueTreeState& p, const juce::String& id) : param (p, id)
        {
            if (param.get() != nullptr)
                param.get()->addListener (this);
            setMouseCursor (juce::MouseCursor::PointingHandCursor);
        }

        ~SlopeField() override
        {
            cancelPendingUpdate();
            if (param.get() != nullptr)
                param.get()->removeListener (this);
        }

        static constexpr int width = 150, height = 50;

        void paint (juce::Graphics& g) override
        {
            const auto& look = pro::lookOf (*this);
            const auto& T = look.tokens();
            pro::drawText (g, pro::upper (pb::tr ("label.slope")), { 0.0f, 0.0f, (float) width, capH() }, pro::font (10.0f, pro::Weight::bold, 0.14f),
                           T.muted);
            const auto r = capsuleBox();
            g.setColour (isMouseOver() ? T.ctrlHi : T.ctrl);
            g.fillRoundedRectangle (r, 13.0f);
            g.setColour (T.line2);
            g.drawRoundedRectangle (r.reduced (0.5f), 12.5f, 1.0f);
            pro::drawText (g, param.text(), r.reduced (10.0f, 0.0f), valueFont(), T.text);
        }

        bool hitTest (int x, int y) override   { return capsuleBox().contains ((float) x, (float) y); }
        void mouseEnter (const juce::MouseEvent&) override   { repaint(); }
        void mouseExit (const juce::MouseEvent&) override    { repaint(); }

        void mouseUp (const juce::MouseEvent& e) override
        {
            if (! e.mouseWasClicked())
                return;
            juce::PopupMenu menu;
            const auto items = param.choices();
            const int current = juce::roundToInt (param.plain());
            for (int i = 0; i < items.size(); ++i)
                menu.addItem (i + 1, items[i], true, i == current);
            juce::Component::SafePointer<SlopeField> self (this);
            menu.showMenuAsync (juce::PopupMenu::Options().withTargetComponent (this), [self] (int r)
            {
                if (self != nullptr && r > 0)
                    self->param.setOncePlain ((float) (r - 1));
            });
        }

        void mouseWheelMove (const juce::MouseEvent&, const juce::MouseWheelDetails& w) override
        {
            const int n = param.numChoices();
            const int step = (w.deltaY < 0.0f) != w.isReversed ? 1 : -1;
            param.setOncePlain ((float) juce::jlimit (0, n - 1, juce::roundToInt (param.plain()) + step));
        }

    private:
        static float capH()                 { return pro::lineHeight (10.0f); }
        static juce::Font valueFont()       { return pro::font (12.0f, pro::Weight::bold, 0.0f, true); }
        juce::Rectangle<float> capsuleBox() const
        {
            const float w = juce::jmax (110.0f, std::ceil (pro::textWidth (valueFont(), param.text()) + 22.0f));
            return { ((float) width - w) * 0.5f, capH() + 6.0f, w, 26.0f };
        }
        void parameterValueChanged (int, float) override   { triggerAsyncUpdate(); }
        void parameterGestureChanged (int, bool) override  {}
        void handleAsyncUpdate() override                   { repaint(); }

        pro::ParamRef param;
    };

    //==============================================================================
    class Editor : public pro::Editor
    {
    public:
        Editor (pb::Processor& p, Analyzer& a, const Eq2Dsp& dsp, std::atomic<int>& solo, std::function<double()> sampleRate,
                int initialBand, bool demo)
            : pro::Editor (p, pro::accentFor ("EQ 2")), processor (p), analyzer (a), model (p.params, solo),
              display (model, a, dsp, std::move (sampleRate)), strip (model), dspRef (dsp), demoStill (demo)
        {
            auto& c = content();
            c.addAndMakeVisible (display);
            c.addAndMakeVisible (shade);
            c.addAndMakeVisible (deco);
            c.addAndMakeVisible (strip);

            model.selectionChanged = [this] { rebuildBand(); };
            model.selected = initialBand >= 0 ? initialBand : model.firstUsed();

            setFooterItems ({ { "phase" }, { "lpq" }, { "analyzer" }, { "scale" }, { "pan" }, { "output" },
                              { "autogain", {}, true }, { "invert", {}, true } });

            rebuildBand();
            layoutContent();
            tick();
            demoStill = false;
            clock = std::make_unique<pb::smooth::FrameClock> (display, [this] (double dt)
            {
                if (! analyzing())
                    return;
                analyzer.update (dt);
                display.repaint();
            });
        }

    protected:
        void layoutContent() override
        {
            const int top = (int) consoleTop;
            display.setBounds (0, 0, designW, contentH);
            shade.setBounds (0, top, designW, (int) consoleH);
            deco.setBounds (0, top, designW, (int) consoleH);
            strip.setBounds (18, top + 12, Strip::width, Strip::height);
            strip.layoutChannel();

            if (ring != nullptr)        ring->setTopCentre (448, top + 11);
            if (freq != nullptr)        freq->setTopCentre (330, top + 30);
            if (q != nullptr)           q->setTopCentre (566, top + 30);
            if (slope != nullptr)       slope->setBounds (330 - SlopeField::width / 2, top + 56, SlopeField::width, SlopeField::height);
            const int arcX[] = { 700, 804, 700, 804 }, arcTop[] = { 52, 52, 122, 122 };
            for (int i = 0; i < 4; ++i)
                if (arcs[(size_t) i] != nullptr)
                    arcs[(size_t) i]->setTopCentre (arcX[i], top + arcTop[i]);
            if (dyn != nullptr)         dyn->setTopCentre (700, top + 12);
            if (autoRel != nullptr)     autoRel->setTopCentre (900, top + 80);
            if (ext != nullptr)         ext->setTopCentre (900, top + 110);

            deco.triggerCaption = {};
            if (trigger != nullptr)
            {
                const auto f = pro::font (10.5f, pro::Weight::bold, 0.13f);
                const auto cap = pro::upper (pb::tr ("label.trigger"));
                const float capW = std::ceil (pro::textWidth (f, cap)) + 2.0f;
                const int pw = trigger->preferredSize().x;
                const float blockW = juce::jmax (capW, (float) pw);
                const float cx = 836.0f + blockW * 0.5f;
                deco.triggerCaption = { cx - capW * 0.5f, 6.0f, capW, pro::lineHeight (10.5f) };
                trigger->setBounds (juce::roundToInt (cx - (float) pw * 0.5f), top + 23, pw, 20);
            }
        }

        void tick() override
        {
            if (model.selected >= 0 && ! model.band (model.selected).used)
                model.select (model.firstUsed());
            else if (model.selected < 0 && model.firstUsed() >= 0)
                model.select (model.firstUsed());

            if (group() != builtGroup || model.selected != builtBand)
                rebuildBand();

            // Bedienbarkeit wie Eq2Processor::isControlActive
            const int b = model.selected;
            if (b >= 0)
            {
                const auto band = model.band (b);
                const bool canDyn = Eq2Dsp::hasGain (band.type);
                const bool dynOn = canDyn && band.dynamic;
                if (q != nullptr)
                    q->setActive (processor.isControlActive (eq2::id (b, "q")));
                for (auto& a : arcs)
                    if (a != nullptr)
                        a->setActive (dynOn);
                const auto dim = [] (juce::Component* comp, bool on)
                {
                    if (comp == nullptr)
                        return;
                    comp->setAlpha (on ? 1.0f : 0.4f);
                    comp->setEnabled (on);
                };
                dim (dyn.get(), canDyn);
                dim (autoRel.get(), dynOn);
                dim (ext.get(), dynOn);
                dim (trigger.get(), dynOn);
                deco.triggerAlpha = dynOn ? 1.0f : 0.4f;
                if (ring != nullptr)
                    ring->setActivityDb (band.isDynamic() && canDyn && Eq2Dsp::hasGain (band.type) && ringIsGain
                                             ? std::abs (dspRef.getDynamicOffset (b)) : 0.0f);
            }

            if (! analyzing())   // sonst zeichnet der Bildtakt
                display.repaint();
            strip.repaint();
            deco.repaint();
        }

    private:
        bool analyzing() const
        {
            return juce::roundToInt (model.values.analyzer->load()) >= 1 && ! display.frozen && ! demoStill;
        }

        /** Welche Bauteile das Band braucht: 0 Glocke/Shelf, 1 Cut (Slope), 2 Notch/Bandpass, -1 kein Band. */
        int group() const
        {
            if (model.selected < 0 || ! model.band (model.selected).used)
                return -1;
            const auto t = model.band (model.selected).type;
            return Eq2Dsp::hasGain (t) ? 0 : Eq2Dsp::hasSlope (t) ? 1 : 2;
        }

        void rebuildBand()
        {
            for (juce::Component* comp : std::initializer_list<juce::Component*> { ring.get(), freq.get(), q.get(), slope.get(), dyn.get(),
                                                                                   autoRel.get(), ext.get(), trigger.get() })
                if (comp != nullptr)
                    content().removeChildComponent (comp);
            for (auto& a : arcs)
                if (a != nullptr)
                    content().removeChildComponent (a.get());
            ring.reset(); freq.reset(); q.reset(); slope.reset(); dyn.reset(); autoRel.reset(); ext.reset(); trigger.reset();
            for (auto& a : arcs)
                a.reset();

            builtBand = model.selected;
            builtGroup = group();
            strip.rebind();
            if (builtGroup < 0)
            {
                layoutContent();
                return;
            }

            auto& params = processor.params;
            const int b = builtBand;
            const auto id = [b] (const char* what) { return eq2::id (b, what); };
            auto& c = content();

            ringIsGain = builtGroup == 0;
            ring = std::make_unique<pro::RingKnob> (params, id (ringIsGain ? "gain" : "freq"));
            ring->setCaptionKey (ringIsGain ? "label.gain" : "label.freq");
            c.addAndMakeVisible (*ring);
            if (ringIsGain)
            {
                freq = std::make_unique<pro::Knob> (params, id ("freq"), 62);
                freq->setCaptionKey ("label.freq");
                c.addAndMakeVisible (*freq);
            }
            if (builtGroup == 1)
            {
                slope = std::make_unique<SlopeField> (params, id ("slope"));
                c.addAndMakeVisible (*slope);
            }
            q = std::make_unique<pro::Knob> (params, id ("q"), 62);
            q->setCaptionKey ("label.q");
            c.addAndMakeVisible (*q);

            static const char* arcIds[] = { "range", "thresh", "att", "rel" };
            static const char* arcKeys[] = { "label.range", "label.threshold", "label.attack", "label.release" };
            for (int i = 0; i < 4; ++i)
            {
                arcs[(size_t) i] = std::make_unique<pro::ArcSlider> (params, id (arcIds[i]), 78);
                arcs[(size_t) i]->setCaptionKey (arcKeys[i]);
                c.addAndMakeVisible (*arcs[(size_t) i]);
            }
            dyn = std::make_unique<pro::GlowTag> (params, id ("dyn"), "label.dynamic");
            autoRel = std::make_unique<pro::GlowTag> (params, id ("autorel"), "label.autoRel");
            ext = std::make_unique<pro::GlowTag> (params, id ("ext"), "label.extSc");
            autoRel->setTooltipKey ("tip.autoRel");
            ext->setTooltipKey ("tip.external");
            trigger = std::make_unique<pro::Pills> (params, id ("trig"), 20, 8, 10.5f);
            trigger->setTooltipKey ("tip.trigger");
            for (juce::Component* comp : std::initializer_list<juce::Component*> { dyn.get(), autoRel.get(), ext.get(), trigger.get() })
                c.addAndMakeVisible (comp);

            layoutContent();
        }

        pb::Processor& processor;
        Analyzer& analyzer;
        Model model;
        Display display;
        pro::ConsoleShade shade;
        ConsoleDeco deco;
        Strip strip;
        const Eq2Dsp& dspRef;
        bool demoStill = false, ringIsGain = true;
        int builtBand = -2, builtGroup = -2;

        std::unique_ptr<pro::RingKnob> ring;
        std::unique_ptr<pro::Knob> freq, q;
        std::unique_ptr<SlopeField> slope;
        std::array<std::unique_ptr<pro::ArcSlider>, 4> arcs;
        std::unique_ptr<pro::GlowTag> dyn, autoRel, ext;
        std::unique_ptr<pro::Pills> trigger;
        std::unique_ptr<pb::smooth::FrameClock> clock;   // nach display, wird zuerst gelöscht
    };
}
