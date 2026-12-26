// Jamiro - an 8-voice, 3-oscillator virtual-analogue synth for the MPC, by Yann.
//
// SPDX-License-Identifier: MIT
//
// A recreation of the "KS" synth engine of the Novation X-Station (shared with the
// KS4/KS5/KS Rack/K-Station): same layout, same 0..127 / -64..+63 parameter numbers,
// so patches translate one to one. No sounds ship with the plugin: KS/X-Station
// .syx banks dropped into Content/Banks/ are converted at start-up (ks_import.h).
// Not affiliated with or endorsed by Novation.
//
// Signal flow
// -----------
//   per voice (8 voices, unison stacks voices on one note):
//     Osc 1 ─┐  (sync 1>2)       sine/tri/saw(+double saw)/pulse/4 noises/9 tables
//     Osc 2 ─┼─ FM 2>3 ─ Osc 3   pitch: octave, semi, cent, LFO1, mod env, bend, glide
//     Noise ─┤                   PW / double-saw width: position, LFO2, mod env
//     Ring 1*2┘
//       └─> Mixer ─> Filter (LP/BP/HP, 12 or 24 dB, overdrive, Q normalise)
//                     cutoff + mod env + LFO2 + key track + wheel/aftertouch
//              ─> Amp envelope x velocity
//   all voices ─> Mix level ─> Distortion ─> Tilt EQ ─> Pan (+auto-pan)
//              ─> Chorus/Phaser ─> Delay (send) ─> Reverb (send) ─> Volume
//
//   Arpeggiator (internal, follows the MPC tempo): Up, Down, Up/Down 1 & 2,
//   As played, Random, Chord; 1-4 octaves; gate; latch.

#include "mpc_plugin.h"
#include "dsp/math.h"
#include "dsp/svf.h"
#include "dsp/adsr.h"
#include "dsp/midi_cc.h"
#include "dsp/noise.h"
#include "dsp/smoother.h"
#include "dsp/biquad.h"

#include "jamiro_dsp.h"
#include "jamiro_oversample.h"

using namespace mpc::dsp;
using namespace jamiro;

namespace {

// Parameter order is PERMANENT (saved projects refer to it). Append only.
enum Param
{
    // Voice / global
    kVolume,      // master volume, dB (parameter 0: harmless, the MPC nudges it)
    kMixLevel,    // mixer output level 0..30 dB (pre effects)
    kVoiceMode,   // Mono, Mono AG (auto-glide), Poly 1, Poly 2
    kUnison,      // voices per note 1..8
    kUniDetune,   // spread between unison voices
    kDrift,       // slow random detune per voice ("VCO drift")
    kPorta,       // portamento time
    kBendRange,   // pitch bend semitones
    kSync,        // osc 1 > 2 hard sync

    // Oscillators: 9 parameters each, repeated for osc 1, 2, 3
    kO1Wave, kO1Oct, kO1Semi, kO1Cent, kO1Lfo, kO1Env, kO1Pw, kO1PwLfo, kO1PwEnv,
    kO2Wave, kO2Oct, kO2Semi, kO2Cent, kO2Lfo, kO2Env, kO2Pw, kO2PwLfo, kO2PwEnv,
    kO3Wave, kO3Oct, kO3Semi, kO3Cent, kO3Lfo, kO3Env, kO3Pw, kO3PwLfo, kO3PwEnv,

    // Mixer
    kO1Lvl, kO2Lvl, kO3Lvl, kNoiseLvl, kRingLvl,
    // FM (osc 2 modulates osc 3) with its own AD envelope
    kFmLvl, kFmEnv, kFmAtk, kFmDec,

    // Filter
    kFType, kFSlope, kCutoff, kReso, kDrive, kQNorm, kKeyTrack, kFEnv, kFLfo,

    // Envelopes
    kAAtk, kADec, kASus, kARel, kAVel,
    kMAtk, kMDec, kMSus, kMRel, kMVel,

    // LFOs
    kL1Wave, kL1Speed, kL1Delay, kL1Sync, kL1Key,
    kL2Wave, kL2Speed, kL2Delay, kL2Sync, kL2Key,

    // Mod wheel / aftertouch routings
    kMwVib, kMwFilt, kMwFLfo, kAtVib, kAtFilt,

    // Arpeggiator
    kArpOn, kArpMode, kArpOct, kArpRate, kArpGate, kArpLatch, kArpTempo,

    // Effects
    kDist, kEqLevel, kEqFreq,
    kChSend, kChType, kChRate, kChDepth, kChFb,
    kDlSend, kDlTime, kDlSync, kDlFb, kDlWidth,
    kRvSend, kRvType, kRvDecay,
    kPan, kPanDepth, kPanRate,

    // Added after the first draft (kept at the end so the order never changes)
    kMixL1O1,     // LFO1 -> osc 1 level
    kMixL2O1,     // LFO2 -> osc 1 level
    kMixL2O2,     // LFO2 -> osc 2 level
    kMixAdO3,     // FM (AD) envelope -> osc 3 level
    kFiltVel,     // velocity -> cutoff
    kL1Uni,       // LFO1 unipolar (0..+1 instead of -1..+1)
    kL2Uni,       // LFO2 unipolar
    kL1OneShot,   // LFO1 plays its shape once per note (an extra envelope)
    kL2OneShot,
    kL1Common,    // LFO1 shared by all voices (X-Station "Common" / lock)
    kL2Common,
    kL1Phase,     // LFO1 start point when KeySync restarts it (0..127 = 0..360 degrees)
    kL2Phase,
    kL1Velo,      // velocity -> LFO1 amount (-64..63)
    kL2Velo,
    // 1.2.1: the X-Station's own effects stage, measured on the hardware (2026-11-30)
    kCompGain,    // compressor gain before the distortion (X-Station extension byte 86), 0..127
    kDistComp,    // distortion level compensation (program byte 99), 0..127
    kOutLevel,    // effects output level, dB (extension byte 82, 64 = 0 dB, 1 dB per step)
    kEqBass,      // 3-band EQ (extension bytes 83 / 85 / 84), -64..63
    kEqMid,
    kEqTreble,
    kCompThresh,  // compressor threshold (extension byte 92), 127 = off
    kCompRatio,   // compressor ratio byte (extension byte 87)
    // 1.3.1: legato envelope trigger in Mono / Mono AG (program byte 80, bit 0 = amp, bit 1 = mod)
    kAmpRetrig,   // Auto (Mono yes, Mono AG no: the behaviour before 1.3.1) / Off / On
    kModRetrig,
    // 1.4.1: a Pitch knob (like the pitch wheel, but it stays where it is left; adds to the wheel)
    kPitch,       // -12..+12 semitones, smoothed so it glides without clicks
    kPitchMode,   // Glide (continuous) / Semi (jumps by whole semitones, with a few ms of glide)

    kNumParams
};

constexpr int kOscStride = kO2Wave - kO1Wave;
// Filter calibration against the X-Station (white-noise tests): 24 dB resonance depth and the
// pass-band loss of Q Normalise at full setting (dB), see updateVoice().
constexpr float kReso24A1 = 1.75f, kReso24A2 = 1.35f, kReso24Curve = 3.4f;
constexpr float kQNormDb = 14.8f;
constexpr float kFmMaxCycles = 4.07f;   // FM index at level 127, in cycles (measured)
// Distortion: signal level of one voice at full level (= kVoiceGain), the saturator's unit.
constexpr float kDistRef = 0.28f;
// Compressor reference: RMS of one full-level saw voice at the effects input (0.28 x 0.577), dB.
constexpr float kCompRefDb = -12.5f;   // fitted: puts the 3:1 curve on the hardware measurements
// Two-state settings shown as OFF / ON boxes on the screen (same 0 / 1 values as a switch).
inline std::vector<std::string> offOn() { return {"OFF", "ON"}; }

enum OscField { fWave, fOct, fSemi, fCent, fLfo, fEnv, fPw, fPwLfo, fPwEnv };

} // namespace

#include "ks_import.h"

class Jamiro : public mpc::Plugin
{
public:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Jamiro";
        i.vendor = "Yann";
        i.uniqueId = MPC_FOURCC('Y', 'A', 'U', 'p');   // == "uid" in plugin.json. Never change.
        i.version = 1450;
        i.isInstrument = true;
        i.numInputs = 0;
        i.numOutputs = 2;
        return i;
    }

    Jamiro() : mpc::Plugin(makeInfo())
    {
        using mpc::floatParam; using mpc::intParam; using mpc::boolParam; using mpc::choiceParam;
        // Whole steps, like the hardware's 0..127 and -64..+63 values. Since 1.3.2 the bipolar knobs
        // run -64..+64 so that the middle of the knob is exactly 0: with -64..+63 the centre was
        // -0.5 and the MPC showed "-1" (and the sound was half a step off). Saved projects keep
        // their values (the state stores plain values).
        auto u7  = [](const char* id, const char* name, float def) { return intParam(id, name, 0, 127, (int)def); };
        auto bip = [](const char* id, const char* name, float def) { return intParam(id, name, -64, 64, (int)def); };

        addParam(floatParam("vol", "Volume", -40.0f, 6.0f, -6.0f, "dB", 1));
        addParam(floatParam("mixlvl", "Mix Level", 0.0f, 30.0f, 0.0f, "dB", 0));
        addParam(choiceParam("voicemode", "Voice Mode", {"Mono", "Mono AG", "Poly 1", "Poly 2"}, 2));
        addParam(intParam("unison", "Unison", 1, 8, 1));
        addParam(u7("unidet", "Uni Detune", 25.0f));
        addParam(u7("drift", "VCO Drift", 0.0f));
        addParam(u7("porta", "Portamento", 0.0f));
        addParam(intParam("bend", "Bend Range", 0, 12, 2, "st"));
        addParam(boolParam("sync", "Osc Sync", false));

        static const char* kIds[3][9] = {
            {"o1wave", "o1oct", "o1semi", "o1cent", "o1lfo", "o1env", "o1pw", "o1pwlfo", "o1pwenv"},
            {"o2wave", "o2oct", "o2semi", "o2cent", "o2lfo", "o2env", "o2pw", "o2pwlfo", "o2pwenv"},
            {"o3wave", "o3oct", "o3semi", "o3cent", "o3lfo", "o3env", "o3pw", "o3pwlfo", "o3pwenv"} };
        static const char* kNames[3][9] = {
            {"O1 Wave", "O1 Octave", "O1 Semi", "O1 Cent", "O1 LFO1", "O1 ModEnv", "O1 PW", "O1 PW LFO2", "O1 PW Env"},
            {"O2 Wave", "O2 Octave", "O2 Semi", "O2 Cent", "O2 LFO1", "O2 ModEnv", "O2 PW", "O2 PW LFO2", "O2 PW Env"},
            {"O3 Wave", "O3 Octave", "O3 Semi", "O3 Cent", "O3 LFO1", "O3 ModEnv", "O3 PW", "O3 PW LFO2", "O3 PW Env"} };
        for (int o = 0; o < 3; ++o)
        {
            addParam(choiceParam(kIds[o][0], kNames[o][0], oscWaveNames(), kSaw));
            addParam(intParam(kIds[o][1], kNames[o][1], -3, 3, 0, "oct"));   // -3..+3 (KS patches use -1..+2)
            addParam(intParam(kIds[o][2], kNames[o][2], -12, 12, 0, "st"));
            addParam(floatParam(kIds[o][3], kNames[o][3], -50.0f, 50.0f, 0.0f, "ct", 0));
            addParam(bip(kIds[o][4], kNames[o][4], 0.0f));
            addParam(bip(kIds[o][5], kNames[o][5], 0.0f));
            addParam(bip(kIds[o][6], kNames[o][6], 0.0f));
            addParam(bip(kIds[o][7], kNames[o][7], 0.0f));
            addParam(bip(kIds[o][8], kNames[o][8], 0.0f));
        }

        addParam(u7("o1lvl", "Osc1 Level", 127.0f));
        addParam(u7("o2lvl", "Osc2 Level", 0.0f));
        addParam(u7("o3lvl", "Osc3 Level", 0.0f));
        addParam(u7("noiselvl", "Noise Level", 0.0f));
        addParam(u7("ringlvl", "Ring Level", 0.0f));
        addParam(u7("fmlvl", "FM 2>3 Lvl", 0.0f));
        addParam(bip("fmenv", "FM Env Amt", 0.0f));
        addParam(u7("fmatk", "FM Attack", 0.0f));
        addParam(u7("fmdec", "FM Decay", 64.0f));

        addParam(choiceParam("ftype", "Filter Type", {"Low Pass", "Band Pass", "High Pass"}, 0));
        addParam(choiceParam("fslope", "Slope", {"12 dB", "24 dB"}, 1));
        addParam(u7("cutoff", "Cutoff", 127.0f));
        addParam(u7("reso", "Resonance", 0.0f));
        addParam(u7("drive", "Overdrive", 0.0f));
        addParam(u7("qnorm", "Q Normalise", 64.0f));
        addParam(u7("keytrk", "Key Track", 64.0f));
        addParam(bip("fenv", "Filt Env", 0.0f));
        addParam(bip("flfo", "Filt LFO2", 0.0f));

        addParam(u7("aatk", "Amp Attack", 0.0f));
        addParam(u7("adec", "Amp Decay", 64.0f));
        addParam(u7("asus", "Amp Sustain", 127.0f));
        addParam(u7("arel", "Amp Release", 30.0f));
        addParam(bip("avel", "Amp Velo", 0.0f));
        addParam(u7("matk", "Mod Attack", 0.0f));
        addParam(u7("mdec", "Mod Decay", 64.0f));
        addParam(u7("msus", "Mod Sustain", 0.0f));
        addParam(u7("mrel", "Mod Release", 30.0f));
        addParam(bip("mvel", "Mod Velo", 0.0f));

        addParam(choiceParam("l1wave", "LFO1 Wave", lfoWaveNames(), kLTri));
        addParam(u7("l1speed", "LFO1 Speed", 68.0f));
        addParam(u7("l1delay", "LFO1 Delay", 0.0f));
        addParam(choiceParam("l1sync", "LFO1 Sync", lfoSyncNames(), 0));
        addParam(choiceParam("l1key", "LFO1 KeySync", offOn(), 0));
        addParam(choiceParam("l2wave", "LFO2 Wave", lfoWaveNames(), kLTri));
        addParam(u7("l2speed", "LFO2 Speed", 68.0f));
        addParam(u7("l2delay", "LFO2 Delay", 0.0f));
        addParam(choiceParam("l2sync", "LFO2 Sync", lfoSyncNames(), 0));
        addParam(choiceParam("l2key", "LFO2 KeySync", offOn(), 0));

        addParam(bip("mwvib", "MW Vibrato", 10.0f));
        addParam(bip("mwfilt", "MW Filter", 0.0f));
        addParam(bip("mwflfo", "MW Filt LFO", 0.0f));
        addParam(bip("atvib", "AT Vibrato", 0.0f));
        addParam(bip("atfilt", "AT Filter", 0.0f));

        addParam(boolParam("arpon", "Arp On", false));
        addParam(choiceParam("arpmode", "Arp Mode", {"Up", "Down", "Up-Down 1", "Up-Down 2", "Played", "Random", "Chord"}, 0));
        addParam(intParam("arpoct", "Arp Octaves", 1, 4, 1));
        addParam(choiceParam("arprate", "Arp Rate", arpRateNames(), 3));
        addParam(u7("arpgate", "Arp Gate", 64.0f));
        addParam(boolParam("arplatch", "Arp Latch", false));
        addParam(floatParam("arptempo", "Arp Tempo", 64.0f, 191.0f, 120.0f, "bpm", 0));

        addParam(u7("dist", "Distortion", 0.0f));
        addParam(bip("eqlvl", "EQ Tilt", 0.0f));
        addParam(u7("eqfreq", "EQ Freq", 64.0f));
        addParam(u7("chsend", "Chorus Mix", 0.0f));
        addParam(choiceParam("chtype", "Chorus Type", {"Chorus", "Phaser"}, 0));
        addParam(u7("chrate", "Chorus Rate", 40.0f));
        addParam(u7("chdepth", "Chorus Depth", 64.0f));
        addParam(bip("chfb", "Chorus Fdbk", 0.0f));
        addParam(u7("dlsend", "Delay Send", 0.0f));
        addParam(u7("dltime", "Delay Time", 64.0f));
        addParam(choiceParam("dlsync", "Delay Sync", delaySyncNames(), 0));
        addParam(u7("dlfb", "Delay Fdbk", 40.0f));
        addParam(u7("dlwidth", "Delay Width", 127.0f));
        addParam(u7("rvsend", "Reverb Send", 0.0f));
        addParam(choiceParam("rvtype", "Reverb Type", {"Echo", "Small Room", "Small Hall", "Large Room", "Large Hall", "Great Hall"}, 2));
        addParam(u7("rvdecay", "Reverb Decay", 64.0f));
        addParam(bip("pan", "Pan", 0.0f));
        addParam(u7("pandepth", "AutoPan Dep", 0.0f));
        addParam(u7("panrate", "AutoPan Rate", 40.0f));

        addParam(bip("mixl1o1", "LFO1>O1 Lvl", 0.0f));
        addParam(bip("mixl2o1", "LFO2>O1 Lvl", 0.0f));
        addParam(bip("mixl2o2", "LFO2>O2 Lvl", 0.0f));
        addParam(bip("mixado3", "FMEnv>O3 Lvl", 0.0f));
        addParam(bip("fvel", "Filt Velo", 0.0f));
        addParam(choiceParam("l1uni", "LFO1 Unipol", offOn(), 0));
        addParam(choiceParam("l2uni", "LFO2 Unipol", offOn(), 0));
        addParam(choiceParam("l1oneshot", "LFO1 OneShot", offOn(), 0));
        addParam(choiceParam("l2oneshot", "LFO2 OneShot", offOn(), 0));
        addParam(choiceParam("l1common", "LFO1 Common", offOn(), 0));
        addParam(choiceParam("l2common", "LFO2 Common", offOn(), 0));
        addParam(u7("l1phase", "LFO1 Phase", 0.0f));
        addParam(u7("l2phase", "LFO2 Phase", 0.0f));
        addParam(bip("l1velo", "LFO1 Velo", 0.0f));
        addParam(bip("l2velo", "LFO2 Velo", 0.0f));
        addParam(u7("compgain", "Comp Gain", 0.0f));
        addParam(u7("distcomp", "Dist Comp", 100.0f));
        addParam(intParam("outlvl", "Out Level", -12, 12, 0, "dB"));
        addParam(bip("eqbass", "EQ Bass", 0.0f));
        addParam(bip("eqmid", "EQ Mid", 0.0f));
        addParam(bip("eqtreb", "EQ Treble", 0.0f));
        addParam(u7("compthr", "Comp Thresh", 127.0f));
        addParam(u7("compratio", "Comp Ratio", 44.0f));
        addParam(choiceParam("ampretrig", "Amp Retrig", {"Auto", "Off", "On"}, 0));
        addParam(choiceParam("modretrig", "Mod Retrig", {"Auto", "Off", "On"}, 0));
        addParam(floatParam("pitch", "Pitch", -12.0f, 12.0f, 0.0f, "st", 2));
        addParam(choiceParam("pitchmode", "Pitch Mode", {"Glide", "Semi"}, 0));

        if (numParams() != kNumParams) mpc::log("Jamiro: parameter count mismatch (%d vs %d)", numParams(), (int)kNumParams);

        // Programs: a few original patches, then every KS/X-Station program found in
        // Content/Banks/*.syx (the user supplies those files; none ship with the plugin).
        std::vector<float> defaults((size_t)numParams());
        for (int i = 0; i < numParams(); ++i) defaults[(size_t)i] = param(i).def;
        auto program = [&](const char* name, std::initializer_list<std::pair<int, float>> overrides)
        {
            std::vector<float> v = defaults;
            for (const auto& o : overrides) v[(size_t)o.first] = o.second;
            addProgram(name, std::move(v));
        };
        program("Init Program", {});
        program("Jamiro Saw Lead", {{kVoiceMode, 1}, {kUnison, 3}, {kUniDetune, 30}, {kPorta, 58},   /* 58 = the 1.3.0 glide of 40 */
                                    {kO2Lvl, 100}, {kO2Cent, 9}, {kCutoff, 88}, {kReso, 30}, {kFEnv, 20}, {kMDec, 60},
                                    {kARel, 50}, {kChSend, 40}, {kDlSend, 30}, {kDlSync, 9}, {kVolume, -1}});
        program("Jamiro Sub Bass", {{kVoiceMode, 0}, {kO1Wave, kPulse}, {kO2Wave, kSine}, {kO2Oct, -1}, {kO2Lvl, 110},
                                    {kCutoff, 50}, {kReso, 25}, {kFEnv, 30}, {kMDec, 45}, {kADec, 70}, {kASus, 110}, {kARel, 20}, {kVolume, 0}});
        program("Jamiro Warm Pad", {{kUnison, 2}, {kUniDetune, 35}, {kO1Pw, 40}, {kO1PwLfo, 20}, {kO2Lvl, 90}, {kO2Oct, 1}, {kO2Cent, -7},
                                    {kCutoff, 70}, {kFEnv, 12}, {kMAtk, 80}, {kMDec, 100}, {kMSus, 60},
                                    {kAAtk, 75}, {kADec, 90}, {kARel, 95}, {kL2Speed, 40}, {kChSend, 70}, {kRvSend, 60}, {kRvDecay, 90}, {kVolume, -6}});
        program("Jamiro Funk Clav", {{kO1Wave, kFirstTable + 7}, {kCutoff, 62}, {kReso, 55}, {kFEnv, 34}, {kMDec, 40}, {kMVel, 30},
                                     {kADec, 72}, {kASus, 0}, {kARel, 25}, {kAVel, 40}, {kDist, 20}, {kVolume, 2}});
        program("Jamiro Arp Pulse", {{kO1Wave, kPulse}, {kO1PwLfo, 30}, {kCutoff, 60}, {kReso, 70}, {kFEnv, 28}, {kMDec, 50},
                                     {kADec, 60}, {kASus, 0}, {kARel, 30}, {kArpOn, 1}, {kArpMode, 2}, {kArpOct, 2},
                                     {kDlSend, 45}, {kDlSync, 9}, {kDlFb, 55}, {kVolume, 2}});
        program("Jamiro FM Bell", {{kO2Wave, kSine}, {kO3Wave, kSine}, {kO1Lvl, 0}, {kO3Lvl, 120}, {kO2Oct, 1}, {kO2Semi, 7},
                                   {kFmLvl, 30}, {kFmEnv, 40}, {kFmDec, 85}, {kADec, 105}, {kASus, 0}, {kARel, 90}, {kRvSend, 50}, {kVolume, -5}});
        for (ksimport::ImportedProgram& p : ksimport::importAll(defaults))
            addProgram(p.name.c_str(), std::move(p.values));

        // Build lookup tables now, not on the audio thread.
        (void)WaveTables::instance();
        (void)WavetableSine::lookup(0.0f);
    }

    // Pitch knob value actually played. A Q-Link moves in steps of about 0.19 semitone, so it
    // cannot land exactly on a whole semitone: within 0.12 of one, the knob snaps to it (Glide),
    // and Semi rounds to the nearest semitone. The screen shows the same value.
    static float pitchValue(float plain, bool semi)
    {
        const float p = clamp(plain, -12.0f, 12.0f), r = std::round(p);
        return (semi || std::fabs(p - r) < 0.12f) ? r : p;
    }

    bool formatValue(int index, float plainValue, std::string& out) override
    {
        if (index != kPitch) return false;
        const float v = pitchValue(plainValue, getInt(kPitchMode) == 1);
        char buf[32];
        if (v == std::round(v)) std::snprintf(buf, sizeof(buf), "%+d st", (int)v);
        else std::snprintf(buf, sizeof(buf), "%+.2f st", (double)v);
        out = (v == 0.0f) ? std::string("0 st") : std::string(buf);
        return true;
    }

    void prepare(double sampleRate, int /*maxBlockSize*/) override
    {
        sr_ = (float)sampleRate;
        hpR_ = 1.0f - kTwoPi * 4.0f / sr_;   // 1.4.2: voice DC blocker, ~4 Hz
        for (Voice& v : voices_)
        {
            v.amp.setSampleRate(sampleRate); v.mod.setSampleRate(sampleRate);
            v.f1.setSampleRate(sampleRate);  v.f2.setSampleRate(sampleRate);
        }
        controllers_.prepare(sampleRate, 10.0f);
        chorus_.prepare(sampleRate);
        delay_.prepare(sampleRate);
        reverb_.prepare(sampleRate);
        limiter_.prepare(sampleRate);
        prepareDepth();
        dcR_ = std::exp(-kTwoPi * 5.0f / sr_);   // 5 Hz: below any note (C0 = 16 Hz)
        volume_.setTime(20.0f, sampleRate);
        volume_.snap(dbToGain(get(kVolume)));
    }

    void reset() override
    {
        for (int i = 0; i < kVoices; ++i)
        {
            Voice& v = voices_[i];
            v.active = v.gate = v.sustained = false; v.note = -1; v.xfade = 0; v.curL = v.curR = 0.0f;
            for (int o = 0; o < 3; ++o) v.seenSemis[o] = 1.0e9f;   // the sample rate may have changed
            v.amp.reset(); v.mod.reset(); v.fm.reset(); v.f1.reset(); v.f2.reset();
            v.rng.reseed(0x9E3779B9u * (uint32_t)(i + 1));
        }
        monoCount_ = 0; lastNote_ = -1;
        arpClear(); arpHeldCount_ = 0; arpKeysDown_ = 0;
        controllers_.reset();
        eqBass_.reset(); eqMid_.reset(); eqTreble_.reset();
        compEnv_ = std::pow(10.0f, kCompRefDb / 10.0f); compG_ = 1.0f;
        compAtt_ = 1.0f - std::exp(-1.0f / (0.01f * sr_));
        compRel_ = 1.0f - std::exp(-1.0f / (0.15f * sr_));
        eq_.reset(); eqR_.reset(); chorus_.reset(); delay_.reset(); reverb_.reset(); limiter_.reset();
        distOsL_.reset(); distOsR_.reset(); distActive_ = false;
        dcXL_ = dcYL_ = dcXR_ = dcYR_ = 0.0f;
        resetDepth();
        fresh_ = true; fxCtr_ = 0; for (float& e : eqSet_) e = 1.0e9f;
        panPhase_ = 0.0f; globalLfoPhase_[0] = globalLfoPhase_[1] = 0.0f;
        volume_.snap(dbToGain(get(kVolume)));
    }

    // 1.4.4: the settings (many pow / exp) are worked out again only when a knob or the tempo moved.
    void parameterChanged(int, float) override { paramGen_.fetch_add(1, std::memory_order_release); }

    void process(mpc::ProcessContext& ctx) override
    {
        const uint32_t gen = paramGen_.load(std::memory_order_acquire);
        const double hostBpm = ctx.transport.tempoValid ? ctx.transport.bpm : 0.0;
        if (fresh_ || gen != seenGen_ || hostBpm != seenBpm_) { seenGen_ = gen; seenBpm_ = hostBpm; readSettings(ctx); }
        if (fresh_) { fresh_ = false; snapEffects(); ftNow_ = s_.ftype; slNow_ = s_.slope; swG_ = 1.0f; }
        for (int l = 0; l < 2; ++l) globalLfoPhase_[l] = wrapPhase(globalLfoPhase_[l] + s_.lfoHz[l] / sr_ * (float)ctx.numFrames);
        if (!s_.arpLatch && arpKeysDown_ == 0 && arpHeldCount_ > 0) { arpHeldCount_ = 0; arpReleaseSounding(); }

        int pos = 0;
        for (int e = 0; e < ctx.numMidiEvents; ++e)
        {
            const mpc::MidiEvent& ev = ctx.midi[e];
            if (ev.sampleOffset > pos) { render(ctx.outputs[0], ctx.outputs[1], pos, ev.sampleOffset); pos = ev.sampleOffset; }
            handleMidi(ev);
        }
        render(ctx.outputs[0], ctx.outputs[1], pos, ctx.numFrames);

        applyEffects(ctx);
    }

private:
    static constexpr int kVoices = 8;
    static constexpr int kCtrl = 16;      // control-rate interval (samples)
    static constexpr int kChunk = 64;
    static constexpr int kXfade = 132;    // ~3 ms, reused voices

    struct Voice
    {
        bool active = false, gate = false, sustained = false;
        int note = -1;
        uint32_t age = 0;
        float vel = 1.0f, detune = 0.0f, pitch = 60.0f, pitchTarget = 60.0f;
        float uniPos = 0.0f;   // place in the unison stack, -1..+1 (detune = uniPos x Uni Detune, live)
        float knob = 0.0f;   // smoothed Pitch knob, semitones
        float drift = 0.0f, driftTarget = 0.0f;
        int driftCount = 0, ctr = 0;
        Osc osc[3];
        Env amp, mod;
        ADEnv fm;
        ResoSVF f1, f2;
        VoiceLfo lfo[2];
        float lfoVal[2] = {0.0f, 0.0f}, lfoFade[2] = {1.0f, 1.0f}, lfoVel[2] = {1.0f, 1.0f};
        Xorshift32 rng;
        // control-rate results
        float pw[3] = {0.0f, 0.0f, 0.0f}, lvl[3] = {0.0f, 0.0f, 0.0f}, dc[3] = {0.0f, 0.0f, 0.0f};
        float fmIndex = 0.0f, ampVel = 1.0f, modVel = 1.0f, inGain = 1.0f, bpGain = 1.0f;
        float gL = 1.0f, gR = 1.0f;   // unison level compensation + stereo spread
        Oversampler4x odOs;                               // 4x oversampling for the overdrive
        float odG = 1.0f, odC = 1.0f, odW = 0.0f;         // smoothed drive, make-up gain, wet amount
        bool odActive = false, odFresh = false;          // fresh = note just started
        // 1.4.2: per-sample steps from one control update to the next (pitch, PW, levels, FM)
        float dInc[3] = {0, 0, 0}, dPw[3] = {0, 0, 0}, dLvl[3] = {0, 0, 0}, dDc[3] = {0, 0, 0}, dFm = 0.0f;
        bool ramp = false, ctrlFresh = true;
        float hpX = 0.0f, hpY = 0.0f;                     // 1.4.2: ~4 Hz DC blocker before the overdrive
        float syncD[3] = {0, 0, 0}; bool syncDelay = false;   // 1.4.2: one-sample delay while Osc Sync is on
        // 1.4.4: knobs that glide while a note sounds (order: GlideKnob), and filter values that
        // are worked out again only when Resonance / Q Normalise / type / slope move.
        float kn[13] = {};
        float seenReso = -1.0f, seenQn = -1.0f; int seenType = -1, seenSlope = -1;
        float k1 = 1.414f, k2 = 2.0f, dIn = 0.0f, dBp = 0.0f;
        float seenSemis[3] = {1e9f, 1e9f, 1e9f}, seenInc[3] = {0, 0, 0}; int seenLevel[3] = {0, 0, 0};
        float curL = 0.0f, curR = 0.0f, fromL = 0.0f, fromR = 0.0f; int xfade = 0;   // reused voice: old level -> new note
        float ringG = 0.0f, noiseG = 0.0f;                // 1.4.3: smoothed Ring / Noise levels (no zipper)
        RingMod2x ringOs;                                 // 1.4.3: ring modulator at 2x (no aliasing)
    };

    enum GlideKnob { gCut, gReso, gQn, gKey, gFEnv, gFLfo, gLvl0, gLvl1, gLvl2, gPw0, gPw1, gPw2, gFm, gCount };
    static constexpr float kKnobMs = 20.0f;    // knob glide: 7 / 12 / 20 ms measured, 20 is the cleanest (-20 dB of crackle)

    // Per-block snapshot of everything the audio code needs.
    struct Settings
    {
        int mode = 2, unison = 1, wave[3] = {2, 2, 2}, oct[3] = {0, 0, 0}, ftype = 0, slope = 1;
        int l1wave = 1, l2wave = 1, arpMode = 0, arpOct = 1;
        bool sync = false, l1key = false, l2key = false, arpOn = false, arpLatch = false;
        float uniDetune = 0, drift = 0, portaCoef = 1.0f, bendRange = 2.0f;
        float pitchKnob = 0.0f, pitchCoef = 1.0f;   // Pitch knob target (semitones), glide per control tick
        int ampRetrig = 0, modRetrig = 0;
        float semi[3] = {0, 0, 0}, lfoSemis[3] = {0, 0, 0}, envSemis[3] = {0, 0, 0};
        float pwPos[3] = {0, 0, 0}, pwLfo[3] = {0, 0, 0}, pwEnv[3] = {0, 0, 0};
        float lvl[3] = {1, 0, 0}, noise = 0, ring = 0, fmLvl = 0, fmEnv = 0;
        float cutoffOct = 9.9f, reso = 0, qnorm = 0, keyTrack = 0, fEnvOct = 0, fLfoOct = 0;
        float aVel = 0, mVel = 0;
        float lfoCycles[2] = {0, 0}, lfoFadeStep[2] = {1, 1}, lfoHz[2] = {0, 0};
        float mwVibSemis = 0, atVibSemis = 0, mwFiltOct = 0, mwFLfoOct = 0, atFiltOct = 0;
        float arpGate = 0.5f, bpm = 120.0f;
        int arpRate = 3;
        float compGain = 1.0f, distMakeup = 1.0f, outGain = 1.0f; bool eq3 = false;
        bool compSquash = false; float compOffsetDb = 0.0f;
        float mixGain = 1.0f, dist = 0.0f, pan = 0.0f, panDepth = 0.0f, panInc = 0.0f;
        float kn[13] = {}, eq[3] = {0, 0, 0}, distDrive = 1.0f;   // 1.4.4
        float l1o1 = 0, l2o1 = 0, l2o2 = 0, ado3 = 0, fVelOct = 0;
        bool uni[2] = {false, false}, oneShot[2] = {false, false}, common[2] = {false, false};
        float lfoPhase[2] = {0, 0}, lfoVelo[2] = {0, 0};
    } s_;

    // ------------------------------------------------------------------ settings
    void readSettings(mpc::ProcessContext& ctx)
    {
        Settings& s = s_;
        const int oldMode = s.mode, oldUnison = s.unison;
        s.mode = getInt(kVoiceMode);
        s.unison = clamp(getInt(kUnison), 1, kVoices);
        if ((oldMode <= 1) != (s.mode <= 1) || (s.mode <= 1 && oldUnison != s.unison))
            voiceLayoutChanged();
        s.uniDetune = get(kUniDetune) / 127.0f * 0.5f;      // semitones at the outer voices
        {
            // 1.4.1: up to 0.7 semitone at full (was 0.35; 1.0 was too strong), squared curve so low
            // settings stay subtle.
            const float d = get(kDrift) / 127.0f;
            s.drift = d * d * 0.7f;
        }
        const float porta = get(kPorta);
        if (porta <= 0.0f) s.portaCoef = 1.0f;
        else
        {
            // Glide time constant measured on the X-Station (an octave legato in Mono reaches the
            // new note in ~25 ms at 40, 90 ms at 60, 320 ms at 80, ~1.7 s at 100): it doubles about
            // every 9.5 steps. The 1.3.0 curve was 2.5-3.5x too slow in the middle of the range.
            const float ms = 25.5f * std::exp2((porta - 60.0f) / 9.5f);
            s.portaCoef = 1.0f - std::exp(-(float)kCtrl / (ms * 0.001f * sr_));
        }
        s.bendRange = get(kBendRange);
        {
            // Pitch knob: Glide follows the knob with a 60 ms lag (smooth even when the Q-Link moves
            // in steps); Semi rounds to whole semitones and glides 6 ms so each jump does not click.
            const bool semi = getInt(kPitchMode) == 1;
            s.pitchKnob = pitchValue(get(kPitch), semi);
            s.pitchCoef = 1.0f - std::exp(-(float)kCtrl / ((semi ? 0.006f : 0.06f) * sr_));
        }
        s.ampRetrig = getInt(kAmpRetrig); s.modRetrig = getInt(kModRetrig);
        s.sync = getBool(kSync);
        for (int o = 0; o < 3; ++o)
        {
            const int b = kO1Wave + o * kOscStride;
            s.wave[o] = getInt(b + fWave);
            s.semi[o] = 12.0f * (float)getInt(b + fOct) + (float)getInt(b + fSemi) + get(b + fCent) * 0.01f;
            s.lfoSemis[o] = pitchDepthSemis(get(b + fLfo));
            s.envSemis[o] = pitchDepthSemisEnv(get(b + fEnv));
            s.pwPos[o] = get(b + fPw) / 64.0f;
            s.pwLfo[o] = get(b + fPwLfo) / 64.0f;
            s.pwEnv[o] = get(b + fPwEnv) / 64.0f;
        }
        for (int o = 0; o < 3; ++o) s.lvl[o] = get(kO1Lvl + o) / 127.0f;
        s.noise = get(kNoiseLvl) / 127.0f;
        s.ring = get(kRingLvl) / 127.0f;
        // FM 2>3, measured on the X-Station (Beta 1.4.0, 2026-12-06): osc 2 phase-modulates
        // osc 3 with an index that grows with the SQUARE of the FM level: 1.03 cycles
        // (6.5 rad) at 64, 2.32 at 96, 4.07 at 127, the same on every note. The FM envelope
        // adds to the level (in level units) before the square law. 1.3.x used 0.6 cycles at
        // most, linear: FM sounds were 2 to 6 times too dull at high settings.
        s.fmLvl = get(kFmLvl) / 127.0f;
        s.fmEnv = get(kFmEnv) / 64.0f;

        s.ftype = getInt(kFType);
        s.slope = getInt(kFSlope);
        s.cutoffOct = cutoffOct(get(kCutoff));
        s.reso = get(kReso) / 127.0f;
        overdrive_.set(get(kDrive));
        odA_ = 1.0f - std::exp(-1.0f / (0.03f * sr_));
        lvlA_ = 1.0f - std::exp(-1.0f / (0.025f * sr_));   // 1.4.3: Ring / Noise Level smoothing, ~25 ms
        s.qnorm = get(kQNorm) / 127.0f;
        s.keyTrack = get(kKeyTrack) / 127.0f;
        {
            // Filter envelope depth, measured on the X-Station (Beta 1.4.0, LP on a saw, sustain
            // 127): almost nothing below +16, +0.24 oct at +24, +1 at +32, +2.4 at +40, +3.7 at
            // +48. A power law (|x|^3.23, 8.9 oct at full scale) fits it; 1.3.x was linear
            // (4 oct at +32), which opened filters far too much on small settings (Legato Lead).
            const float x = clamp(get(kFEnv) / 63.0f, -1.0f, 1.0f);
            s.fEnvOct = (x < 0.0f ? -1.0f : 1.0f) * 8.9f * std::pow(std::fabs(x), 3.23f);
        }
        {   // filter LFO depth: measured on the X-Station, +-0.06 octave at 10, +-0.47 at 30, ~+-2 at 63
            const float d = get(kFLfo);
            s.fLfoOct = (d < 0.0f ? -0.466f : 0.466f) * (d / 30.0f) * (d / 30.0f);
        }
        s.aVel = get(kAVel);
        s.mVel = get(kMVel);
        s.l1o1 = get(kMixL1O1) / 64.0f;
        s.l2o1 = get(kMixL2O1) / 64.0f;
        s.l2o2 = get(kMixL2O2) / 64.0f;
        s.ado3 = get(kMixAdO3) / 64.0f;
        s.fVelOct = get(kFiltVel) / 64.0f * 3.0f;
        s.uni[0] = getBool(kL1Uni);
        s.uni[1] = getBool(kL2Uni);
        s.oneShot[0] = getBool(kL1OneShot); s.oneShot[1] = getBool(kL2OneShot);
        s.common[0] = getBool(kL1Common); s.common[1] = getBool(kL2Common);
        s.lfoPhase[0] = get(kL1Phase) / 128.0f; s.lfoPhase[1] = get(kL2Phase) / 128.0f;
        s.lfoVelo[0] = get(kL1Velo); s.lfoVelo[1] = get(kL2Velo);

        // BPM: the MPC's tempo when it provides one, else the patch's arp tempo.
        s.bpm = (ctx.transport.tempoValid && ctx.transport.bpm > 20.0) ? (float)ctx.transport.bpm : get(kArpTempo);

        const int lw[2] = {getInt(kL1Wave), getInt(kL2Wave)};
        s.l1wave = lw[0]; s.l2wave = lw[1];
        s.l1key = getBool(kL1Key); s.l2key = getBool(kL2Key);
        for (int l = 0; l < 2; ++l)
        {
            const int base = l == 0 ? kL1Wave : kL2Wave;
            const int sync = getInt(base + 3);
            float hz = lfoHz(get(base + 1));
            if (sync > 0) hz = s.bpm / 60.0f / syncBeats(sync);
            s.lfoCycles[l] = hz / sr_ * (float)kCtrl;
            const float delay = get(base + 2);
            s.lfoFadeStep[l] = delay <= 0.0f ? 1.0f : (float)kCtrl / (envTimeMs(delay) * 0.001f * sr_ * 2.0f);
            s.lfoHz[l] = hz;
        }

        s.mwVibSemis = 0.5f * pitchDepthSemisEnv(get(kMwVib));   // wheel / aftertouch vibrato: finer scale
        s.atVibSemis = 0.5f * pitchDepthSemisEnv(get(kAtVib));
        s.mwFiltOct = get(kMwFilt) / 64.0f * 5.0f;
        s.mwFLfoOct = get(kMwFLfo) / 64.0f * 5.0f;
        s.atFiltOct = get(kAtFilt) / 64.0f * 5.0f;

        const bool arpWasOn = s.arpOn;
        s.arpOn = getBool(kArpOn);
        s.arpMode = getInt(kArpMode);
        s.arpOct = clamp(getInt(kArpOct), 1, 4);
        s.arpRate = getInt(kArpRate);
        s.arpGate = get(kArpGate);
        s.arpLatch = getBool(kArpLatch);
        if (!arpWasOn && s.arpOn && !fresh_)
        {
            // 1.4.4: Arp On while keys are down: they move into the arpeggiator. Before, their
            // note-offs went to the arpeggiator too and the notes never stopped.
            arpHeldCount_ = arpKeysDown_ = 0; arpStep_ = 0; arpCounter_ = 0.0;
            auto take = [this](int note, int vel)
            {
                for (int i = 0; i < arpHeldCount_; ++i) if (arpHeld_[i] == note) return;
                if (arpHeldCount_ < kMaxArpNotes) { arpHeld_[arpHeldCount_] = note; arpVel_[arpHeldCount_] = vel; ++arpHeldCount_; ++arpKeysDown_; }
            };
            if (isMono()) for (int i = 0; i < monoCount_; ++i) take(monoStack_[i], 100);
            else for (const Voice& v : voices_) if (v.active && v.gate && !v.sustained) take(v.note, clamp((int)(v.vel * 127.0f + 0.5f), 1, 127));
            monoCount_ = 0;
            for (Voice& v : voices_) if (v.gate && !v.sustained) releaseVoice(v);
        }
        if (arpWasOn && !s.arpOn) { arpReleaseSounding(); arpHeldCount_ = 0; arpKeysDown_ = 0; }

        const float aa = envAttackMs(get(kAAtk)), ad = envTauMs(get(kADec)), as = get(kASus) / 127.0f, ar = envTauMs(get(kARel));
        const float ma = envAttackMs(get(kMAtk)), md = envTauMs(get(kMDec)), ms = get(kMSus) / 127.0f, mr = envTauMs(get(kMRel));
        const float fa = envTimeMs(get(kFmAtk)), fd = envTimeMs(get(kFmDec)) * 2.0f;
        for (Voice& v : voices_)
        {
            v.amp.set(aa, ad, as, ar);
            v.mod.set(ma, md, ms, mr);
            v.fm.set(fa, fd, sr_);
        }

        // Effects
        {   // voice level (program byte 125), measured on the X-Station: about +1 dB per step up to
            // 20 (+20.2 dB), +24.4 dB at 30 (higher values mute the hardware, so they are capped)
            const float v = clamp(get(kMixLevel), 0.0f, 30.0f);
            s.mixGain = dbToGain(v <= 20.0f ? v * 1.01f : 20.2f + (v - 20.0f) * 0.42f);
        }
        s.dist = get(kDist) / 127.0f;
        {
            const CompSettings c = compSettingsFor(get(kCompGain), get(kCompThresh), get(kCompRatio));
            s.compGain = c.gain; s.compSquash = c.squash; s.compOffsetDb = c.offsetDb;
        }
        s.distMakeup = distMakeupFor(get(kDist), get(kDistComp));
        s.outGain = dbToGain((float)getInt(kOutLevel));
        {
            const float b = get(kEqBass), m = get(kEqMid), t = get(kEqTreble);
            s.eq[0] = b; s.eq[1] = m; s.eq[2] = t;   // 1.4.4: glide in applyEffects
            s.eq3 = b != 0.0f || m != 0.0f || t != 0.0f;
            // Shapes measured with white noise on the X-Station: bass shelf ~200 Hz, mid bell
            // ~2 kHz (about 1.8 octaves wide), treble shelf ~5 kHz, about +-11 dB at the ends.
        }
        eq_.set(get(kEqLevel), get(kEqFreq), sr_);
        eqR_.set(get(kEqLevel), get(kEqFreq), sr_);
        chorus_.set(getInt(kChType), get(kChSend), get(kChRate), get(kChDepth), get(kChFb));
        float dlMs = 5.0f + get(kDlTime) * 5.3f;
        const int dlSync = getInt(kDlSync);
        if (dlSync > 0) dlMs = syncBeats(dlSync) * 60000.0f / s.bpm;
        delay_.set(get(kDlSend), dlMs, get(kDlFb), get(kDlWidth));
        reverb_.set(getInt(kRvType), get(kRvSend), get(kRvDecay));
        s.pan = get(kPan) / 64.0f;
        s.panDepth = get(kPanDepth) / 127.0f;
        s.panInc = 0.05f * std::exp2(get(kPanRate) / 127.0f * 9.0f) / sr_;
        volume_.setTarget(dbToGain(get(kVolume)));

        // 1.4.4: targets of the gliding voice knobs
        const float t[gCount] = {s.cutoffOct, s.reso, s.qnorm, s.keyTrack, s.fEnvOct, s.fLfoOct,
                                 s.lvl[0], s.lvl[1], s.lvl[2], s.pwPos[0], s.pwPos[1], s.pwPos[2], s.fmLvl};
        for (int i = 0; i < gCount; ++i) s.kn[i] = t[i];
        voiceGlide_ = 1.0f - std::exp(-(float)kCtrl / (kKnobMs * 0.001f * sr_));
        fxGlide_ = glideCoef(15.0f, sr_);
        fxGlide32_ = 1.0f - std::exp(-32.0f / (0.015f * sr_));
        odA_ = 1.0f - std::exp(-1.0f / (0.03f * sr_));
        s.distDrive = std::pow(35.0f, std::pow(s.dist, 2.38f));
    }

    // Start (or reload): the effect knobs begin on their values instead of gliding to them.
    void snapEffects()
    {
        const Settings& s = s_;
        inG_ = s.mixGain * s.compGain; outG_ = s.outGain; makeup_ = s.distMakeup;
        panPos_ = s.pan; panDep_ = s.panDepth;
        for (int i = 0; i < 3; ++i) eqNow_[i] = s.eq[i];
        eq_.snap(); eqR_.snap(); chorus_.snap(); delay_.snap(); reverb_.snap();
        updatePan(); panL_ += 32.0f * panDL_; panR_ += 32.0f * panDR_; panDL_ = panDR_ = 0.0f;
    }

    // Every 32 samples: aim the pan gains at the new position; they get there sample by sample.
    void updatePan()
    {
        const float p = clamp(panPos_ + panDep_ * WavetableSine::lookup(panPhase_), -1.0f, 1.0f);
        const float ang = (p + 1.0f) * 0.25f * kPi;
        const float gl = std::cos(ang) * kSqrt2, gr = std::sin(ang) * kSqrt2;
        panDL_ = std::fabs(gl - panL_) < 1.0e-6f ? 0.0f : (gl - panL_) * (1.0f / 32.0f);
        panDR_ = std::fabs(gr - panR_) < 1.0e-6f ? 0.0f : (gr - panR_) * (1.0f / 32.0f);
        if (panDL_ == 0.0f) panL_ = gl;
        if (panDR_ == 0.0f) panR_ = gr;
    }

    // ------------------------------------------------------------------ MIDI
    void handleMidi(const mpc::MidiEvent& ev)
    {
        if (ev.isNoteOn())        keyOn(ev.note(), ev.velocity());
        else if (ev.isNoteOff())  keyOff(ev.note());
        else if (ev.isAllNotesOff())
        {
            arpReleaseSounding(); arpHeldCount_ = 0; arpKeysDown_ = 0;
            monoCount_ = 0;
            for (Voice& v : voices_) releaseVoice(v);
        }
        else if (ev.isController() && ev.controller() == cc::Sustain)
        {
            controllers_.handle(ev);
            if (!controllers_.sustain())
                for (Voice& v : voices_) if (v.sustained) { v.sustained = false; releaseVoice(v); }
        }
        else controllers_.handle(ev);   // mod wheel, aftertouch, pitch bend
    }

    // Keyboard notes go to the arpeggiator when it is on, else straight to the engine.
    void keyOn(int note, int vel)
    {
        if (!s_.arpOn) { engineNoteOn(note, vel); return; }
        if (arpKeysDown_ == 0 && (s_.arpLatch || arpHeldCount_ == 0))
        {
            // First key of a new phrase: clear a latched chord and restart the pattern.
            arpHeldCount_ = 0;
            arpReleaseSounding();
            arpStep_ = 0;
            arpCounter_ = 0.0;   // fire the first step now
        }
        ++arpKeysDown_;
        for (int i = 0; i < arpHeldCount_; ++i) if (arpHeld_[i] == note) return;
        if (arpHeldCount_ < kMaxArpNotes) { arpHeld_[arpHeldCount_] = note; arpVel_[arpHeldCount_] = vel; ++arpHeldCount_; }
    }

    void keyOff(int note)
    {
        if (!s_.arpOn) { engineNoteOff(note); return; }
        if (arpKeysDown_ > 0) --arpKeysDown_;
        if (s_.arpLatch) return;
        for (int i = 0; i < arpHeldCount_; ++i)
            if (arpHeld_[i] == note)
            {
                for (int k = i; k + 1 < arpHeldCount_; ++k) { arpHeld_[k] = arpHeld_[k + 1]; arpVel_[k] = arpVel_[k + 1]; }
                --arpHeldCount_;
                break;
            }
        if (arpHeldCount_ == 0) arpReleaseSounding();
    }

    // ------------------------------------------------------------------ voice engine
    bool isMono() const { return s_.mode <= 1; }

    void engineNoteOn(int note, int vel)
    {
        const int U = s_.unison;
        if (isMono())
        {
            // A note already in the stack (same key sent twice, e.g. a looped sequence whose
            // note-on comes before the previous note-off) is moved to the top rather than
            // stacked twice: otherwise its single note-off would leave the voice held forever.
            monoRemove(note);
            if (monoCount_ == kMaxMono) monoRemoveAt(0);   // full: forget the oldest key
            const bool legato = monoCount_ > 0;
            monoStack_[monoCount_++] = note;
            if (!legato)
            {
                const int from = (s_.mode == 0 && s_.portaCoef < 1.0f) ? lastNote_ : -1;
                for (int k = 0; k < U; ++k) startVoice(voices_[k], note, vel, k, U, from, true);
                for (int k = U; k < kVoices; ++k) releaseVoice(voices_[k]);   // leftovers from poly / wider unison
            }
            else monoLegato(note);
            lastNote_ = note;
            return;
        }

        int chosen = 0;
        if (s_.mode == 3)   // Poly 2: replay the same note on the same voices
            for (Voice& v : voices_)
                if (v.active && v.note == note && chosen < U)
                    startVoice(v, note, vel, chosen++, U, -1, true);
        bool used[kVoices] = {};
        for (int k = chosen; k < U; ++k)
        {
            const int vi = pickVoice(used);
            used[vi] = true;
            startVoice(voices_[vi], note, vel, k, U, s_.portaCoef < 1.0f ? lastNote_ : -1, true);
        }
        lastNote_ = note;
    }

    void engineNoteOff(int note)
    {
        if (isMono())
        {
            if (monoCount_ == 0) return;
            const bool wasTop = monoStack_[monoCount_ - 1] == note;
            if (!monoRemove(note)) return;
            if (monoCount_ == 0)
            {
                // every voice, not only the current unison count: the unison or the mode
                // may have changed while the key was down
                for (Voice& v : voices_)
                {
                    if (!v.active || !v.gate) continue;
                    if (controllers_.sustain()) v.sustained = true; else releaseVoice(v);
                }
            }
            else if (wasTop) monoLegato(monoStack_[monoCount_ - 1]);
            return;
        }
        for (Voice& v : voices_)
            if (v.active && v.gate && v.note == note)
            {
                if (controllers_.sustain()) v.sustained = true; else releaseVoice(v);
            }
    }

    void monoRemoveAt(int idx)
    {
        for (int i = idx; i + 1 < monoCount_; ++i) monoStack_[i] = monoStack_[i + 1];
        --monoCount_;
    }

    // Removes every copy of `note` from the mono key stack; true if it was there.
    bool monoRemove(int note)
    {
        bool found = false;
        for (int i = monoCount_ - 1; i >= 0; --i)
            if (monoStack_[i] == note) { monoRemoveAt(i); found = true; }
        return found;
    }

    // Voice mode or unison changed: the key stack and the voices no longer match, so
    // release everything still held (a held key just stops; the next one plays normally).
    void voiceLayoutChanged()
    {
        monoCount_ = 0;
        for (Voice& v : voices_) if (v.gate) releaseVoice(v);
    }

    // Mono: move the sounding voices to a new note without a new attack.
    void monoLegato(int note)
    {
        for (int k = 0; k < s_.unison; ++k)
        {
            Voice& v = voices_[k];
            if (!v.active) { startVoice(v, note, 100, k, s_.unison, -1, true); continue; }
            v.note = note;
            v.pitchTarget = (float)note;
            if (s_.mode == 1 && s_.portaCoef >= 1.0f) v.pitch = (float)note;   // Mono AG with no glide time
            if (s_.portaCoef >= 1.0f && s_.mode == 0) v.pitch = (float)note;
            v.gate = true; v.sustained = false;
            // Legato envelope trigger: on the X-Station each program decides (byte 80, bit 0 amp,
            // bit 1 mod), in Mono and Mono AG alike (measured). "Auto" keeps the pre-1.3.1
            // behaviour for Jamiro's own sounds: Mono re-triggers, Mono AG does not.
            const bool ampRe = s_.ampRetrig == 0 ? s_.mode == 0 : s_.ampRetrig == 2;
            const bool modRe = s_.modRetrig == 0 ? s_.mode == 0 : s_.modRetrig == 2;
            if (ampRe) { v.amp.noteOn(); restartColour(v); }
            if (modRe) { v.mod.noteOn(); v.fm.trigger(); }
        }
        lastNote_ = note;
    }

    int pickVoice(const bool* used) const
    {
        int best = -1;
        for (int i = 0; i < kVoices; ++i) if (!used[i] && !voices_[i].active) return i;
        for (int i = 0; i < kVoices; ++i)      // oldest releasing voice
            if (!used[i] && !voices_[i].gate && (best < 0 || voices_[i].age < voices_[best].age)) best = i;
        if (best >= 0) return best;
        for (int i = 0; i < kVoices; ++i)      // oldest held voice
            if (!used[i] && (best < 0 || voices_[i].age < voices_[best].age)) best = i;
        return best < 0 ? 0 : best;
    }

    bool anyVoiceSounding(const Voice* except) const
    {
        for (const Voice& o : voices_) if (&o != except && o.active) return true;
        return false;
    }

    void startVoice(Voice& v, int note, int vel, int k, int U, int glideFrom, bool trigger)
    {
        const bool wasActive = v.active;
        // 1.4.4: all 8 voices busy (long releases): this note takes a voice that still sounds. Its
        // level moves from the old note to the new one over 3 ms instead of jumping (it clicked).
        v.xfade = wasActive ? kXfade : 0; v.fromL = v.curL; v.fromR = v.curR;
        v.active = true; v.gate = true; v.sustained = false;
        v.note = note; v.age = ++ageCounter_;
        v.vel = (float)vel / 127.0f;
        v.uniPos = U > 1 ? ((float)k / (float)(U - 1) * 2.0f - 1.0f) : 0.0f;
        v.detune = v.uniPos * s_.uniDetune;
        v.pitchTarget = (float)note;
        if (!wasActive) { v.pitch = glideFrom >= 0 ? (float)glideFrom : (float)note; v.knob = s_.pitchKnob; }
        else if (glideFrom < 0) v.pitch = (float)note;
        v.ampVel = velocityGain(s_.aVel, v.vel);
        v.modVel = velocityGain(s_.mVel, v.vel);
        {
            // Unison: keep the total level steady (1/sqrt(U)) and spread the voices across
            // the stereo field (outer voices at +-60 %), equal-power.
            const float spread = U > 1 ? ((float)k / (float)(U - 1) * 2.0f - 1.0f) * 0.6f : 0.0f;
            const float ang = (spread + 1.0f) * 0.25f * kPi;
            const float g = 1.0f / std::sqrt((float)U);
            v.gL = std::cos(ang) * kSqrt2 * g; v.gR = std::sin(ang) * kSqrt2 * g;
        }
        if (!wasActive)
        {
            // Unison voices start at random phases: in-phase copies would add up to a sudden
            // level jump (and clipping) instead of a wide, chorused sound.
            // Without unison all three oscillators start together at phase 0, as on the X-Station
            // (measured: two detuned saws start at full level; random phases made a slow,
            // hollow start of up to 200 ms, e.g. Angry Bass).
            for (int o = 0; o < 3; ++o) { v.osc[o].phase = U == 1 ? 0.0f : v.rng.nextFloat(); v.osc[o].n1 = v.osc[o].n2 = 0.0f; }
            // With FM on, osc 3 starts 1/8 cycle after osc 2: measured on the X-Station (Beta
            // 1.4.0), this phase gives its FM timbre (at FM 64 sine>sine, harmonics 4-5 at the
            // fundamental's level instead of -30 dB).
            if (s_.fmLvl > 0.0f || s_.fmEnv != 0.0f) v.osc[2].phase = wrapPhase(v.osc[1].phase + 0.125f);
            v.f1.reset(); v.f2.reset();
            for (int o = 0; o < 3; ++o) v.osc[o].lastT = v.osc[o].phase;
            for (int i = 0; i < gCount; ++i) v.kn[i] = s_.kn[i];   // a new note starts on the knob values
            v.seenReso = -1.0f;
            v.ctrlFresh = true; v.ramp = false; v.hpX = v.hpY = 0.0f; v.syncDelay = false;
            v.odG = overdrive_.g; v.odC = overdrive_.comp; v.odW = overdrive_.wet; v.odActive = false; v.odFresh = true;
            v.odOs.reset();
            v.ringG = s_.ring; v.noiseG = s_.noise; v.ringOs.reset();   // a new note starts on the knob values
            v.driftTarget = v.rng.nextBipolar() * s_.drift;
        }
        const bool keys[2] = {s_.l1key, s_.l2key};
        for (int l = 0; l < 2; ++l)
        {
            if (s_.common[l])
            {
                // Common: one LFO for all voices. With KeySync it restarts only when a note
                // starts after silence (the X-Station's "global sync").
                if (keys[l] && !anyVoiceSounding(&v)) globalLfoPhase_[l] = s_.lfoPhase[l];
                v.lfo[l].restart(globalLfoPhase_[l]);
            }
            else if (keys[l]) v.lfo[l].restart(s_.lfoPhase[l]);
            else if (!wasActive) v.lfo[l].restart(globalLfoPhase_[l]);
            v.lfoFade[l] = s_.lfoFadeStep[l] >= 1.0f ? 1.0f : 0.0f;
            v.lfoVel[l] = velocityGain(s_.lfoVelo[l], v.vel);
        }
        if (trigger) { v.amp.noteOn(); v.mod.noteOn(); v.fm.trigger(); restartColour(v); }
        v.ctr = 0;
    }

    // Table waves start bright (harder playing = brighter) and fade to their body.
    static void restartColour(Voice& v)
    {
        for (int o = 0; o < 3; ++o) v.osc[o].bright = 0.35f + 0.65f * v.vel;
    }

    void releaseVoice(Voice& v)
    {
        if (!v.active) return;
        v.gate = false; v.sustained = false;
        v.amp.noteOff(); v.mod.noteOff();
    }

    // ------------------------------------------------------------------ arpeggiator
    static constexpr int kMaxArpNotes = 32;
    static constexpr int kMaxMono = 32;

    void arpClear() { arpSoundingCount_ = 0; arpGateLeft_ = -1.0; arpCounter_ = 0.0; arpStep_ = 0; }

    void arpReleaseSounding()
    {
        for (int i = 0; i < arpSoundingCount_; ++i) engineNoteOff(arpSounding_[i]);
        arpSoundingCount_ = 0;
        arpGateLeft_ = -1.0;
    }

    double arpStepSamples() const
    {
        return (double)syncBeats(s_.arpRate + 1) * 60.0 / (double)s_.bpm * (double)sr_;
    }

    // Samples until the arpeggiator needs to act (step or gate end); large if idle.
    int arpSamplesToEvent() const
    {
        if (!s_.arpOn || arpHeldCount_ == 0) return 1 << 30;
        double n = arpCounter_;
        if (arpGateLeft_ >= 0.0 && arpGateLeft_ < n) n = arpGateLeft_;
        const int i = (int)std::ceil(n);
        return i < 0 ? 0 : i;
    }

    void arpAdvance(int n)
    {
        if (!s_.arpOn || arpHeldCount_ == 0) return;
        arpCounter_ -= n;
        if (arpGateLeft_ >= 0.0)
        {
            arpGateLeft_ -= n;
            if (arpGateLeft_ <= 0.0) arpReleaseSounding();
        }
        if (arpCounter_ <= 0.0) { arpFireStep(); arpCounter_ += arpStepSamples(); if (arpCounter_ < 1.0) arpCounter_ = 1.0; }
    }

    void arpFireStep()
    {
        arpReleaseSounding();
        const int n = arpHeldCount_;
        if (n <= 0) return;
        int sorted[kMaxArpNotes], sortedVel[kMaxArpNotes];
        for (int i = 0; i < n; ++i) { sorted[i] = arpHeld_[i]; sortedVel[i] = arpVel_[i]; }
        if (s_.arpMode != 4)   // all modes but "Played" use pitch order
            for (int i = 1; i < n; ++i)
            {
                const int key = sorted[i], kv = sortedVel[i]; int j = i - 1;
                while (j >= 0 && sorted[j] > key) { sorted[j + 1] = sorted[j]; sortedVel[j + 1] = sortedVel[j]; --j; }
                sorted[j + 1] = key; sortedVel[j + 1] = kv;
            }
        const int len = n * s_.arpOct;
        const int st = arpStep_++;
        if (s_.arpMode == 6)   // Chord
        {
            const int oct = st % s_.arpOct;
            for (int i = 0; i < n && arpSoundingCount_ < kMaxArpNotes; ++i)
                arpPlay(sorted[i] + 12 * oct, sortedVel[i]);
        }
        else
        {
            int idx = 0;
            switch (s_.arpMode)
            {
                case 0: idx = st % len; break;
                case 1: idx = len - 1 - st % len; break;
                case 2: { const int per = len > 1 ? 2 * len - 2 : 1; const int p = st % per; idx = p < len ? p : per - p; break; }
                case 3: { const int per = 2 * len; const int p = st % per; idx = p < len ? p : per - 1 - p; break; }
                case 4: idx = st % len; break;
                case 5: idx = (int)(arpRng_.nextFloat() * (float)len); if (idx >= len) idx = len - 1; break;
                default: idx = st % len; break;
            }
            const int note = sorted[idx % n] + 12 * (idx / n);
            arpPlay(note, sortedVel[idx % n]);
        }
        const float gate = s_.arpGate;
        arpGateLeft_ = gate >= 100.0f ? -1.0 : arpStepSamples() * (0.05 + 0.9 * (double)gate / 100.0);
    }

    void arpPlay(int note, int vel)
    {
        if (note > 127) note -= 12 * ((note - 116) / 12 + 1);
        engineNoteOn(note, vel);
        arpSounding_[arpSoundingCount_++] = note;
    }

    // ------------------------------------------------------------------ rendering
    void render(float* outL, float* outR, int from, int to)
    {
        while (from < to)
        {
            int n = to - from;
            if (n > kChunk) n = kChunk;
            const int toArp = arpSamplesToEvent();
            if (toArp == 0) { arpAdvance(0); continue; }
            if (toArp < n) n = toArp;

            for (int i = 0; i < n; ++i) controllers_.tick();
            for (int vi = 0; vi < kVoices; ++vi)
            {
                Voice& v = voices_[vi];
                if (!v.active) continue;
                renderVoice(v, outL + from, outR + from, n);
            }
            filterSwitch(outL + from, outR + from, n);
            arpAdvance(n);
            from += n;
        }
    }

    // 1.4.4: Filter Type / Slope while notes sound: the voices fade out (3 ms), the filter changes,
    // they fade back in. A bare switch jumped to another waveform and clicked as loud as the note.
    void filterSwitch(float* l, float* r, int n)
    {
        const bool change = ftNow_ != s_.ftype || slNow_ != s_.slope;
        if (!change && swG_ >= 1.0f) return;
        if (change && !anyVoiceSounding(nullptr)) { ftNow_ = s_.ftype; slNow_ = s_.slope; swG_ = 1.0f; return; }
        const float d = change ? -1.0f / 128.0f : 1.0f / 128.0f;
        for (int i = 0; i < n; ++i)
        {
            swG_ = clamp(swG_ + d, 0.0f, 1.0f);
            const float g = swG_ * swG_ * (3.0f - 2.0f * swG_);
            l[i] *= g; r[i] *= g;
        }
        if (change && swG_ <= 0.0f)
        {
            ftNow_ = s_.ftype; slNow_ = s_.slope;
            for (Voice& v : voices_) v.f2.reset();   // the second stage held another signal
        }
    }

    void controlUpdate(Voice& v)
    {
        const Settings& s = s_;
        // glide and drift
        v.pitch += (v.pitchTarget - v.pitch) * s.portaCoef;
        if (--v.driftCount <= 0) { v.driftCount = (int)(sr_ * 0.4f / kCtrl); v.driftTarget = v.rng.nextBipolar() * s.drift; }
        v.drift += (v.driftTarget - v.drift) * 0.01f;

        // LFOs (per voice, with delayed onset)
        const int waves[2] = {s.l1wave, s.l2wave};
        for (int l = 0; l < 2; ++l)
        {
            float val = v.lfo[l].tick(waves[l], s.lfoCycles[l], s.oneShot[l], v.rng);
            if (s.uni[l]) val = 0.5f * (val + 1.0f);
            val *= v.lfoVel[l];
            if (v.lfoFade[l] < 1.0f) { v.lfoFade[l] += s.lfoFadeStep[l]; if (v.lfoFade[l] > 1.0f) v.lfoFade[l] = 1.0f; }
            v.lfoVal[l] = val * v.lfoFade[l];
        }
        // 1.4.2: values reached at the end of the last segment; the new ones are approached
        // sample by sample over the next 16 samples instead of in one step (grain on fast LFOs
        // and on the modulation envelope).
        float oInc[3], oPw[3], oLvl[3], oDc[3];
        for (int o = 0; o < 3; ++o) { oInc[o] = v.osc[o].inc; oPw[o] = v.pw[o]; oLvl[o] = v.lvl[o]; oDc[o] = v.dc[o]; }
        const float oFm = v.fmIndex;
        const float oIn = v.inGain, oBp = v.bpGain;
        const bool fresh = v.ctrlFresh;
        for (int i = 0; i < gCount; ++i) glideTo(v.kn[i], s.kn[i], voiceGlide_);   // 1.4.4: knobs glide, no steps
        const float l1 = v.lfoVal[0], l2 = v.lfoVal[1];
        const float menv = v.mod.level() * v.modVel;
        const float fmEnv = v.fm.tick(kCtrl);
        const float wheel = controllers_.modWheel(), at = controllers_.aftertouch();

        v.knob += (s.pitchKnob - v.knob) * s.pitchCoef;
        v.detune = v.uniPos * s.uniDetune;   // 1.4.1: follows the Uni Detune knob while the note is held
        const float base = v.pitch + v.detune + v.drift + v.knob + controllers_.pitchBend() * s.bendRange;
        const float vib = l1 * (s.mwVibSemis * wheel + s.atVibSemis * at);
        for (int o = 0; o < 3; ++o)
        {
            const float semis = base + s.semi[o] + l1 * s.lfoSemis[o] + menv * s.envSemis[o] + vib;
            if (semis != v.seenSemis[o])   // 1.4.4: only when the pitch moves
            {
                v.seenSemis[o] = semis;
                const float inc = 440.0f * std::exp2((semis - 69.0f) * (1.0f / 12.0f)) / sr_;
                v.seenInc[o] = inc > 0.45f ? 0.45f : inc;
                v.seenLevel[o] = WaveTables::levelFor(v.seenInc[o]);
            }
            v.osc[o].inc = v.seenInc[o];
            v.osc[o].tableLevel = v.seenLevel[o];
            if (s.wave[o] >= kFirstTable && v.osc[o].bright > 0.001f)
            {
                const float secs = WaveTables::fadeSeconds(s.wave[o] - kFirstTable) * std::exp2((60.0f - v.pitch) / 24.0f);
                v.osc[o].bright *= std::exp(-(float)kCtrl / (secs * sr_));
            }
            v.pw[o] = clamp(v.kn[gPw0 + o] + l2 * s.pwLfo[o] + menv * s.pwEnv[o], -1.0f, 1.0f);
            // DC of a narrowed pulse (+1 for `duty`, -1 for the rest): taken out of the ring
            // modulator inputs, else the product leaks the other oscillator (+20 dB on Electro Bass).
            {
                const float apw = std::fabs(v.pw[o]);
                const float d = apw > 0.98f ? 0.5f : 0.5f * apw;
                v.dc[o] = s.wave[o] == kPulse ? -2.0f * d : 0.0f;
            }
        }
        {
            const float l = clamp(v.kn[gFm] + s.fmEnv * fmEnv, 0.0f, 1.0f);
            v.fmIndex = kFmMaxCycles * l * l;
        }
        v.lvl[0] = clamp(v.kn[gLvl0] + s.l1o1 * l1 + s.l2o1 * l2, 0.0f, 1.0f);
        v.lvl[1] = clamp(v.kn[gLvl1] + s.l2o2 * l2, 0.0f, 1.0f);
        v.lvl[2] = clamp(v.kn[gLvl2] + s.ado3 * fmEnv, 0.0f, 1.0f);
        if (v.ctrlFresh) { v.ctrlFresh = false; v.ramp = false; }   // a new note starts on its values
        else
        {
            constexpr float inv = 1.0f / (float)kCtrl;
            bool any = false;
            for (int o = 0; o < 3; ++o)
            {
                v.dInc[o] = (v.osc[o].inc - oInc[o]) * inv; v.osc[o].inc = oInc[o];
                v.dPw[o] = (v.pw[o] - oPw[o]) * inv;       v.pw[o] = oPw[o];
                v.dLvl[o] = (v.lvl[o] - oLvl[o]) * inv;    v.lvl[o] = oLvl[o];
                // the narrow-pulse DC jumps when PW crosses 0.98 (full narrowing): no ramp there
                if (std::fabs(v.dc[o] - oDc[o]) < 0.05f) { v.dDc[o] = (v.dc[o] - oDc[o]) * inv; v.dc[o] = oDc[o]; } else v.dDc[o] = 0.0f;
                any |= v.dInc[o] != 0.0f || v.dPw[o] != 0.0f || v.dLvl[o] != 0.0f || v.dDc[o] != 0.0f;
            }
            v.dFm = (v.fmIndex - oFm) * inv; v.fmIndex = oFm;
            v.ramp = any || v.dFm != 0.0f;
        }

        float oct = v.kn[gCut] + menv * v.kn[gFEnv] + l2 * v.kn[gFLfo] + v.kn[gKey] * (v.pitch - 60.0f) / 12.0f
                  + wheel * (s.mwFiltOct + l2 * s.mwFLfoOct) + at * s.atFiltOct + s.fVelOct * v.vel;
        oct = clamp(oct, 0.0f, 10.2f);
        const float hz = 20.0f * std::exp2(oct);
        // Damping: 12 dB = one stage from Butterworth (1.414) down past zero (self-oscillation);
        // 24 dB = Butterworth pair at zero resonance; BOTH stages then sharpen together, which
        // gives the wide resonant bump measured on the X-Station (white-noise and saw tests,
        // 2026-11-30: harmonics a fifth below the peak already lifted ~+11 dB at resonance 100).
        const float reso = v.kn[gReso], qn = v.kn[gQn];
        const bool move = reso != v.seenReso || qn != v.seenQn || slNow_ != v.seenSlope || ftNow_ != v.seenType;
        if (move)
        {
            v.seenReso = reso; v.seenQn = qn; v.seenSlope = slNow_; v.seenType = ftNow_;
            v.k2 = 2.0f;
            if (slNow_ == 1)
            {
                const float r = std::pow(reso, kReso24Curve);
                v.k1 = 1.848f * std::pow(10.0f, -kReso24A1 * r);
                v.k2 = 0.765f * std::pow(10.0f, -kReso24A2 * r);
            }
            else v.k1 = 1.414f - (1.414f + 0.12f) * std::pow(reso, 0.75f);
        }
        const float k1 = v.k1, k2 = v.k2;
        v.f1.set(hz, k1);
        if (slNow_ == 1) v.f2.set(hz, k2);
        v.dIn = v.dBp = 0.0f;
        if (!move) return;
        // Band pass: scale by 1/Q so the peak sits at unity gain, like the other modes.
        v.bpGain = ftNow_ == 1 ? std::fmax(k1, 0.08f) * (slNow_ == 1 ? std::fmax(k2, 0.08f) : 1.0f) : 1.0f;
        // Q normalise: pull the level down as resonance rises (classic ladder feel). Measured on
        // the X-Station at resonance 100: pass band -3.5 dB at Q Normalise 64, -11.5 dB at 127.
        v.inGain = std::pow(10.0f, -kQNormDb * reso * std::pow(qn, 1.72f) / 20.0f);
        if (!fresh)   // 1.4.4: both gains also slide over the 16 samples
        {
            v.dIn = (v.inGain - oIn) * (1.0f / (float)kCtrl); v.inGain = oIn;
            v.dBp = (v.bpGain - oBp) * (1.0f / (float)kCtrl); v.bpGain = oBp;
        }
    }

    void renderVoice(Voice& v, float* outL, float* outR, int n)
    {
        const Settings& s = s_;
        const WaveTables& tables = WaveTables::instance();
        const bool fmOn = s.fmLvl > 0.0f || s.fmEnv != 0.0f || v.kn[gFm] > 0.0f;
        // 1.4.3: Ring and Noise run while their knob is up OR their smoothed level is still
        // fading out; once a faded level is tiny it snaps to 0 and the path stops (at zero the
        // sound is exactly what it was before 1.4.3).
        const bool ringOn = s.ring > 0.0f || v.ringG > 0.0f;
        const bool noise = s.noise > 0.0f || v.noiseG > 0.0f;
        const bool need0 = s.lvl[0] > 0.0f || v.kn[gLvl0] > 0.0f || s.l1o1 != 0.0f || s.l2o1 != 0.0f || ringOn || s.sync;
        const bool need1 = s.lvl[1] > 0.0f || v.kn[gLvl1] > 0.0f || s.l2o2 != 0.0f || ringOn || fmOn;
        const bool need2 = s.lvl[2] > 0.0f || v.kn[gLvl2] > 0.0f || s.ado3 != 0.0f;
        const float lvlA = lvlA_;
        const int mode = clamp(ftNow_, 0, 2);
        const bool two = slNow_ == 1;
        constexpr float kVoiceGain = 0.28f;

        for (int i = 0; i < n; ++i)
        {
            if ((v.ctr++ % kCtrl) == 0) controlUpdate(v);
            v.mod.process();
            if (v.ramp)
            {
                for (int o = 0; o < 3; ++o) { v.osc[o].inc += v.dInc[o]; v.pw[o] += v.dPw[o]; v.lvl[o] += v.dLvl[o]; v.dc[o] += v.dDc[o]; }
                v.fmIndex += v.dFm;
            }

            Osc& o0 = v.osc[0]; Osc& o1 = v.osc[1]; Osc& o2 = v.osc[2];
            const float p1prev = o1.phase;
            o0.advance(); o1.advance(); o2.advance();
            // 1.4.2: hard sync with anti-aliasing. The restart of osc 2 is a jump in its wave; it is
            // rounded off over the two samples around the exact restart time (polyBLEP), which
            // needs one sample of look-ahead: while sync is on, the oscillators sound one sample
            // later (22 us). Before, the bare jump whistled in the treble when sweeping the sync.
            bool reset = false; float frac = 0.0f, before = 0.0f;
            if (s.sync && o0.wrapped && o0.inc > 0.0f)
            {
                frac = o0.phase / o0.inc;                                  // samples since the restart, 0..1
                before = wrapPhase(o1.phase - frac * o1.inc);              // osc 2 phase just before it
                o1.phase = wrapPhase(o0.phase * (o1.inc / o0.inc));
                reset = true;
            }
            const bool syncAA = s.sync && need1 && (s.wave[1] < kWhite || s.wave[1] >= kFirstTable);
            float corrPrev = 0.0f;

            float a = 0.0f, b = 0.0f, c = 0.0f;
            if (need0) a = o0.render(s.wave[0], v.pw[0], 0.0f, v.rng, tables);
            if (need1)
            {
                if (syncAA) b = o1.renderSynced(s.wave[1], v.pw[1], p1prev, reset, frac, before, tables, corrPrev);
                else b = o1.render(s.wave[1], v.pw[1], 0.0f, v.rng, tables);
            }
            // FM source: on the X-Station the modulator is smooth whatever osc 2's wave is
            // (measured: a square on osc 2 modulates like a sine, never like a square; a square's
            // jumps here gave hard, aliased, metallic tones from FM ~50 up). So FM always uses a
            // sine at osc 2's phase; non-sine waves count 1.8x (fitted on the square>saw takes).
            float fmSrc = 0.0f;
            if (fmOn) fmSrc = mpc::dsp::WavetableSine::lookup(o1.phase) * (s.wave[1] == kSine ? 1.0f : 1.8f);
            if (need2) c = o2.render(s.wave[2], v.pw[2], fmOn ? v.fmIndex * fmSrc : 0.0f, v.rng, tables);
            if (s.sync)
            {
                if (!v.syncDelay) { v.syncDelay = true; v.syncD[0] = a; v.syncD[1] = b; v.syncD[2] = c; }
                v.syncD[1] += corrPrev;                                 // first halves of the corrections
                const float pa = v.syncD[0], pb = v.syncD[1], pc = v.syncD[2];
                v.syncD[0] = a; v.syncD[1] = b; v.syncD[2] = c;
                a = pa; b = pb; c = pc;
            }
            else v.syncDelay = false;

            float mix = a * v.lvl[0] + b * v.lvl[1] + c * v.lvl[2];
            if (ringOn)
            {
                // 1.4.3: knob smoothed (~25 ms) and product taken at 2x (no aliasing); same level
                v.ringG += lvlA * (s.ring - v.ringG);
                if (s.ring <= 0.0f && v.ringG < 1e-5f) v.ringG = 0.0f;
                mix += v.ringOs.process(a - v.dc[0], b - v.dc[1]) * (0.8f * v.ringG);   // 0.8: X-Station ring level
            }
            if (noise)
            {
                v.noiseG += lvlA * (s.noise - v.noiseG);   // 1.4.3: smoothed, ~25 ms
                if (s.noise <= 0.0f && v.noiseG < 1e-5f) v.noiseG = 0.0f;
                mix += v.rng.nextBipolar() * v.noiseG;
            }
            // 1.4.2: DC blocker (~4 Hz) before the overdrive and the filter: a narrow pulse's DC
            // made the overdrive asymmetric and ate headroom (before, it was only removed at the output)
            {
                const float y0 = mix - v.hpX + hpR_ * v.hpY;
                v.hpX = mix; v.hpY = flushDenormal(y0); mix = y0;
            }
            v.inGain += v.dIn; v.bpGain += v.dBp;
            mix *= v.inGain;
            if (overdrive_.on || v.odActive)
            {
                // Overdrive at the filter input, run at 4x the sample rate (no aliasing). The
                // knob is smoothed (no zipper crackle) and its first steps fade the drive in.
                // Since 1.2.0 it is NOT level-matched any more: measured on the X-Station, the
                // overdrive gets louder as it squares the wave (+4 dB at 64, +7 dB at 127 on a
                // saw), and the level followers of 1.1.x made the start of notes swell.
                if (!v.odActive)
                {
                    v.odActive = true; v.odOs.prime(mix);
                    v.odG = overdrive_.g; v.odC = overdrive_.comp;
                    if (v.odFresh) { v.odFresh = false; v.odW = overdrive_.wet; } else v.odW = 0.0f;
                }
                v.odG += odA_ * (overdrive_.g - v.odG);
                v.odC += odA_ * (overdrive_.comp - v.odC);
                v.odW += odA_ * ((overdrive_.on ? overdrive_.wet : 0.0f) - v.odW);
                const float g = v.odG, w = v.odW, m = v.odC;
                mix = v.odOs.process(mix, [g, w, m](float u) { return u + w * (m * fastTanh(g * u) - u); });
                if (!overdrive_.on && v.odW < 1e-4f) v.odActive = false;   // faded out: back to bypass
            }

            float y = v.f1.process(mix, mode);
            if (two) y = v.f2.process(y, mode);
            y *= v.bpGain;

            const float env = v.amp.process();
            if (v.xfade > 0)
            {
                const float q = 1.0f - (float)v.xfade * (1.0f / (float)kXfade), w = q * q * (3.0f - 2.0f * q);
                const float e = env * v.ampVel;
                --v.xfade;
                v.curL = v.fromL + w * (e * v.gL - v.fromL); v.curR = v.fromR + w * (e * v.gR - v.fromR);
                outL[i] += y * kVoiceGain * v.curL;
                outR[i] += y * kVoiceGain * v.curR;
                continue;
            }
            const float out = y * env * v.ampVel * kVoiceGain;
            outL[i] += out * v.gL;
            outR[i] += out * v.gR;
        }
        if (v.xfade <= 0) { const float e = v.amp.level() * v.ampVel; v.curL = e * v.gL; v.curR = e * v.gR; }
        if (!v.amp.isActive()) { v.active = false; v.gate = false; v.sustained = false; }
    }

    // ------------------------------------------------------------------ effects
    void applyEffects(mpc::ProcessContext& ctx)
    {
        float* L = ctx.outputs[0];
        float* R = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        const Settings& s = s_;
        // Distortion (reworked in 1.2.0 from measurements of the X-Station, 2026-11-30):
        // a plain static saturator, as on the hardware. A saw at 64 comes out with its 2nd
        // harmonic at -10 dB and +5 dB louder; at 127 it is a clean square (even harmonics
        // under -50 dB) about +10 dB louder. No level matching and no tone filter any more
        // (the 1.1.2 level followers made notes swell in over ~100 ms and sit 4 dB low).
        // The drive is referred to one voice at full level (kDistRef), so chords and several
        // oscillators drive it harder, like the hardware. 4x oversampled; the knob is
        // smoothed and its first steps fade the effect in.
        const float driveTarget = s.distDrive;
        const float wetTarget = clamp(s.dist * 10.0f, 0.0f, 1.0f);
        const float knobA = odA_;   // 30 ms knob smoothing
        const float inTarget = s.mixGain * s.compGain;
        for (int i = 0; i < ctx.numFrames; ++i)
        {
            // 1.4.4: Mix Level, Comp Gain, Out Level, Pan, EQ and the sends glide (15 ms) instead of
            // jumping once per block; auto-pan moves sample by sample. Counted across blocks.
            if ((fxCtr_++ & 31) == 0)
            {
                panPhase_ += s.panInc * 32.0f; if (panPhase_ >= 1.0f) panPhase_ -= 1.0f;
                const bool moving = panPos_ != s.pan || panDep_ != s.panDepth || panDep_ != 0.0f || panDL_ != 0.0f || panDR_ != 0.0f;
                glideTo(panPos_, s.pan, fxGlide32_); glideTo(panDep_, s.panDepth, fxGlide32_);
                if (moving) updatePan();
                for (int e = 0; e < 3; ++e)
                {
                    if (glideTo(eqNow_[e], s.eq[e], fxGlide32_) == eqSet_[e]) continue;
                    eqSet_[e] = eqNow_[e];
                    if (e == 0)      eqBass_.setCoeffs(mpc::dsp::BiquadCoeffs::lowShelf(sr_, 200.0f, 0.5f, eqNow_[0] / 64.0f * 11.0f));
                    else if (e == 1) eqMid_.setCoeffs(mpc::dsp::BiquadCoeffs::peak(sr_, 2000.0f, 0.9f, eqNow_[1] / 64.0f * 11.7f));
                    else             eqTreble_.setCoeffs(mpc::dsp::BiquadCoeffs::highShelf(sr_, 5000.0f, 0.5f, eqNow_[2] / 64.0f * 10.5f));
                }
            }
            panL_ += panDL_; panR_ += panDR_;
            glideTo(inG_, inTarget, fxGlide_); glideTo(outG_, s.outGain, fxGlide_);
            const float gl = panL_, gr = panR_;
            // X-Station effects order: compressor -> distortion -> output level -> EQ.
            float l = L[i] * inG_, r = (R ? R[i] : L[i]) * inG_;
            if (s.compSquash || compG_ != 1.0f)   // 1.4.4: switched off, its gain slides back to 1
            {
                // 3:1 above and below the reference level of one full voice (kCompRef), with the
                // measured output offset at that level; RMS follower 10 ms up / 150 ms down.
                const float p = 0.5f * (l * l + r * r);
                compEnv_ += (p > compEnv_ ? compAtt_ : compRel_) * (p - compEnv_);
                // 1.4.2: fast log2 / exp2 instead of log10 / pow at every sample (error < 0.001 dB)
                const float inDb = 3.0103f * fastLog2(compEnv_ + 1e-12f);
                // Below 12 dB under the reference the gain stops rising: silence between notes and
                // quiet tails are not pumped up (that made a burst at the next note's start).
                const float gDb = s.compOffsetDb + (2.0f / 3.0f) * clamp(kCompRefDb - inDb, -40.0f, 12.0f);
                if (s.compSquash) compG_ += 0.002f * (fastExp2(gDb * 0.16609640f) - compG_);
                else glideTo(compG_, 1.0f, 0.002f);
                l *= compG_; r *= compG_;
            }
            if (s.dist > 0.0f || distActive_)
            {
                if (!distActive_)
                {
                    distActive_ = true;
                    distOsL_.prime(l * (1.0f / kDistRef)); distOsR_.prime(r * (1.0f / kDistRef));
                    distDrive_ = driveTarget; distWet_ = 0.0f; makeup_ = s.distMakeup;
                }
                distDrive_ += knobA * (driveTarget - distDrive_);
                distWet_ += knobA * (wetTarget - distWet_);
                glideTo(makeup_, s.distMakeup, fxGlide_);
                const float d = distDrive_, w = distWet_, m = makeup_;
                const auto shape = [d, w, m](float u) { return u + w * (m * fastTanh(d * u) - u); };
                l = kDistRef * distOsL_.process(l * (1.0f / kDistRef), shape);
                r = kDistRef * distOsR_.process(r * (1.0f / kDistRef), shape);
                if (s.dist <= 0.0f && distWet_ < 1e-4f) distActive_ = false;   // faded out
            }
            l *= outG_; r *= outG_;
            if (s.eq3 || eqNow_[0] != 0.0f || eqNow_[1] != 0.0f || eqNow_[2] != 0.0f) { eqBass_.process(l, r); eqMid_.process(l, r); eqTreble_.process(l, r); }
            l = eq_.process(l) * gl;
            r = eqR_.process(r) * gr;
            if (chorus_.active()) chorus_.process(l, r);
            delay_.process(l, r);
            reverb_.process(l, r);
            const float g = volume_.process();
            l = sanitize(l * g); r = sanitize(r * g);
            processDepth(l, r);
            // DC blocker: narrow pulse waves (e.g. PW envelopes near -63) carry a large DC
            // offset; it would eat headroom, push the limiter on one side and thump when
            // notes start and stop. A 5 Hz high-pass removes it and leaves every note alone.
            dcYL_ = flushDenormal(l - dcXL_ + dcR_ * dcYL_); dcXL_ = l; l = dcYL_;
            dcYR_ = flushDenormal(r - dcXR_ + dcR_ * dcYR_); dcXR_ = r; r = dcYR_;
            limiter_.process(l, r);
            L[i] = flushDenormal(l);
            if (R) R[i] = flushDenormal(r);
        }
    }

    // ------------------------------------------------------------------ depth (1.4.0)
    // 1.4.0: the sound sat too far forward ("it jumps out of the speakers").
    // A fixed "depth" stage pushes it a little back into the room:
    //   - presence dip -4 dB around 2.8 kHz (the in-your-face zone),
    //   - gentle high shelf -2.5 dB above 8 kHz (distance softens the top),
    //   - +1.5 dB low shelf at 160 Hz (keeps the body when the top steps back),
    //   - a few short, dark, cross-fed early reflections (7-29 ms, about -15 dB), each
    //     on one side only: the ear hears a room around the sound without a reverb
    //     tail, and mono patches get some width.
    static constexpr int kErSize = 8192;                 // > 29 ms at 192 kHz
    static constexpr int kErTaps = 6;
    void prepareDepth()
    {
        depthWarm_.setCoeffs(mpc::dsp::BiquadCoeffs::lowShelf(sr_, 160.0f, 0.6f, 1.5f));
        depthPres_.setCoeffs(mpc::dsp::BiquadCoeffs::peak(sr_, 2800.0f, 0.8f, -4.0f));
        depthAir_.setCoeffs(mpc::dsp::BiquadCoeffs::highShelf(sr_, 8000.0f, 0.6f, -2.5f));
        static const float ms[kErTaps] = {7.3f, 11.9f, 15.7f, 19.3f, 23.9f, 29.1f};
        for (int t = 0; t < kErTaps; ++t)
            erTap_[t] = std::min(kErSize - 1, (int)(ms[t] * 0.001f * sr_));
        erLpA_ = 1.0f - std::exp(-kTwoPi * 3500.0f / sr_);   // dark reflections
        resetDepth();
    }
    void resetDepth()
    {
        depthWarm_.reset(); depthPres_.reset(); depthAir_.reset();
        for (int c = 0; c < 2; ++c) for (int i = 0; i < kErSize; ++i) erBuf_[c][i] = 0.0f;
        erPos_ = 0; erLpL_ = erLpR_ = 0.0f;
    }
    void processDepth(float& l, float& r)
    {
        // EQ removed (2026-12-06): measured against the X-Station, the engine alone already has
        // the machine's tonal balance (within 1 dB, 125 Hz-11 kHz); the depth EQ made the Beta
        // 3-7 dB too dull above 1 kHz. Only the side reflections (width) are kept.
        erBuf_[0][erPos_] = l; erBuf_[1][erPos_] = r;
        // Each reflection lands on ONE side only (L: 7.3 / 19.3 / 23.9 ms, R: 11.9 / 15.7 /
        // 29.1 ms), read from the opposite channel like a wall bounce. The two sides get
        // different reflections, so even a mono patch gains width. Signs alternate on each
        // side so the mono sum is not coloured much. Gains raised in 1.4.0 after listening
        // on the MPC (first try was too subtle).
        static const float gain[kErTaps] = {0.118f, -0.098f, 0.088f, -0.078f, 0.067f, -0.055f};
        static const int side[kErTaps]   = {0, 1, 1, 0, 0, 1};   // 0 = left out, 1 = right out
        float el = 0.0f, er = 0.0f;
        for (int t = 0; t < kErTaps; ++t)
        {
            const int idx = (erPos_ - erTap_[t]) & (kErSize - 1);
            if (side[t] == 0) el += gain[t] * erBuf_[1][idx];
            else              er += gain[t] * erBuf_[0][idx];
        }
        erPos_ = (erPos_ + 1) & (kErSize - 1);
        erLpL_ = flushDenormal(erLpL_ + erLpA_ * (el - erLpL_));
        erLpR_ = flushDenormal(erLpR_ + erLpA_ * (er - erLpR_));
        l += erLpL_; r += erLpR_;
    }
    mpc::dsp::StereoBiquad depthWarm_, depthPres_, depthAir_;
    float erBuf_[2][kErSize] = {};
    int erTap_[kErTaps] = {}, erPos_ = 0;
    float erLpA_ = 0.3f, erLpL_ = 0.0f, erLpR_ = 0.0f;

    Voice voices_[kVoices];
    uint32_t ageCounter_ = 0;
    int monoStack_[kMaxMono] = {}, monoCount_ = 0, lastNote_ = -1;

    int arpHeld_[kMaxArpNotes] = {}, arpVel_[kMaxArpNotes] = {}, arpHeldCount_ = 0, arpKeysDown_ = 0;
    int arpSounding_[kMaxArpNotes] = {}, arpSoundingCount_ = 0, arpStep_ = 0;
    double arpCounter_ = 0.0, arpGateLeft_ = -1.0;
    Xorshift32 arpRng_{0x2545F491u};

    MidiControllers controllers_;
    TiltEQ eq_, eqR_;
    float hpR_ = 0.9994f;
    float compEnv_ = 0.0f, compG_ = 1.0f, compAtt_ = 0.002f, compRel_ = 0.0002f;   // X-Station compressor
    mpc::dsp::StereoBiquad eqBass_, eqMid_, eqTreble_;          // X-Station 3-band EQ
    ChorusPhaser chorus_;
    StereoDelay delay_;
    Reverb reverb_;
    PeakLimiter limiter_;
    Overdrive overdrive_;
    float odA_ = 0.001f;   // overdrive knob smoothing
    float lvlA_ = 0.001f;  // 1.4.3: Ring / Noise Level knob smoothing
    Smoother volume_;
    // 1.4.4: parameter-change counter, and effect knobs that glide (current values)
    std::atomic<uint32_t> paramGen_{1};
    uint32_t seenGen_ = 0;
    double seenBpm_ = -1.0;
    bool fresh_ = true;
    unsigned fxCtr_ = 0;
    int ftNow_ = 0, slNow_ = 1; float swG_ = 1.0f;   // filter type / slope in use, fade around a change
    float voiceGlide_ = 0.02f, fxGlide_ = 0.001f, fxGlide32_ = 0.05f;
    float inG_ = 1.0f, outG_ = 1.0f, makeup_ = 1.0f, panPos_ = 0.0f, panDep_ = 0.0f;
    float panL_ = 1.0f, panR_ = 1.0f, panDL_ = 0.0f, panDR_ = 0.0f;
    float eqNow_[3] = {0, 0, 0}, eqSet_[3] = {1e9f, 1e9f, 1e9f};
    float sr_ = 44100.0f, panPhase_ = 0.0f, globalLfoPhase_[2] = {0.0f, 0.0f};
    Oversampler4x distOsL_, distOsR_;                         // 4x oversampling for the distortion
    float distDrive_ = 1.0f, distWet_ = 0.0f;                     // smoothed distortion knob
    bool distActive_ = false;
    float dcR_ = 0.9993f, dcXL_ = 0.0f, dcYL_ = 0.0f, dcXR_ = 0.0f, dcYR_ = 0.0f;   // output DC blocker
};

MPC_PLUGIN_ENTRY(Jamiro)
