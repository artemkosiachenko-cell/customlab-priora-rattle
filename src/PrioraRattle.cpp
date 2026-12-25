// Priora Rattle - an MPC insert effect by CustomLab.
//
// What it does: your music as heard from OUTSIDE a closed Lada Priora. The body
// booms in the low end, the closed windows and doors swallow mids and highs,
// and loose trim rattles along with loud bass. Open the window (Window knob) and
// the sound opens up with it.
//
// Signal flow (per channel, stereo in / stereo out):
//
//   in -> low band (<160 Hz) -> dead-zone chatter + noise crackle   [RATTLE] --+
//   in + alarm chirp (gated by the input)                          [ALARM KT]  |
//      -> cabin: bass resonance (peak ~70 Hz) + 4 early reflections [CABIN]    |
//      -> window filter: 24 dB low-pass that opens from ~450 Hz     [WINDOW]   |
//         (closed) to ~14 kHz (open), plus a mid scoop when closed             |
//      -> + rattle (own low-pass, 900 Hz shut .. 5 kHz open: the glass dulls it too) <---+
//      -> soft clip
//   out = (dry + (wet - dry) * MIX) * VOLUME
//
// Parameters (the order is permanent once users have projects):
//   0 Volume    -24..+8 dB   master output (harmless on purpose: the MPC nudges parameter 0 on every load)
//   1 Rattle    0..100 %     trim / panel rattle that follows the bass
//   2 Window    0..100 %     0 = window shut (muffled), 100 = window fully open
//   3 Cabin     0..100 %     bass boom and small-room reflections of the car interior
//   4 Alarm KT  0..12 dB     level of the car-alarm chirp (0 = off)
//   5 Mix       0..100 %     dry / wet
//   6 Car Frame 0..100 %     NOT a control. A meter the plugin writes itself, used by the touch skin to
//                            pick the picture of the car: window state (4) x jump height (7), 28 frames.
//                            The car hops on every hit of the input (like a side-chain pump), less when
//                            Mix is lower. Not automatable, on no knob.
//
// MPC Sample Knob FX: knobs = Rattle, Window, Cabin; SHIFT = Alarm KT, Mix, Volume (plugin.json).
// CPU: per channel 3 SVFs, 1 biquad, one 32 ms delay line; coefficients are computed once per block.

#include "mpc_plugin.h"
#include "dsp/math.h"
#include "dsp/biquad.h"
#include "dsp/delay_line.h"
#include "dsp/noise.h"
#include "dsp/onepole.h"
#include "dsp/smoother.h"
#include "dsp/svf.h"

using namespace mpc::dsp;

namespace {

enum ParamIndex
{
    kVolume = 0,
    kRattle,
    kWindow,
    kCabin,
    kAlarm,
    kMix,
    kCarFrame,        // 6: meter that selects the car picture on screen (not for the user)
    kNumParams
};

constexpr int kMaxChannels = 2;
constexpr int kWindowStates = 4;    // closed .. open
constexpr int kJumpSteps    = 7;    // 0 .. 6
constexpr int kCarWindowJumpFrames = kWindowStates * kJumpSteps; // 28 combinations of window + bounce
constexpr int kAlarmLampStates = 2; // headlights off / on, driven by the alarm envelope
constexpr int kCarFrames = kCarWindowJumpFrames * kAlarmLampStates; // 56 frames in the skin

constexpr int   kNumTaps = 4;       // early reflections of the interior, ms (L / R differ)
constexpr float kTapMsL[kNumTaps]  = { 2.3f, 4.1f, 6.7f, 10.9f };
constexpr float kTapMsR[kNumTaps]  = { 2.9f, 4.7f, 7.3f, 11.6f };
constexpr float kTapGain[kNumTaps] = { 0.55f, 0.40f, 0.30f, 0.20f };

struct Channel
{
    OnePoleLP lowLp;       // bass band that drives the rattle
    OnePoleHP buzzHp;      // keeps the sub out of the buzz
    OnePoleHP crackleHp;   // noise crackle is bright
    OnePoleLP rattleLp;    // the rattle leaks through the glass, dulled
    OnePoleLP reflLp;      // reflections are dull
    Biquad    boom;        // cabin resonance
    SVF       win1, win2;  // window low-pass, two cascaded 12 dB stages
    DelayLine room;
    Xorshift32 rng;
    float lowEnv = 0.0f;   // follower of the bass band

    void reset()
    {
        lowLp.reset(); buzzHp.reset(); crackleHp.reset(); rattleLp.reset(); reflLp.reset();
        boom.reset(); win1.reset(); win2.reset(); room.reset(); lowEnv = 0.0f;
    }
};

} // namespace

class PrioraRattle : public mpc::Plugin
{
public:
    PrioraRattle() : mpc::Plugin(makeInfo())
    {
        // Order must match ParamIndex above.
        addParam(mpc::floatParam("volume", "Volume",   -24.0f, 8.0f,  -4.2f, "dB", 1));
        addParam(mpc::floatParam("rattle", "Rattle",     0.0f, 100.0f, 78.4f, "%", 1));
        addParam(mpc::floatParam("window", "Window",     0.0f, 100.0f, 49.6f, "%", 1));
        addParam(mpc::floatParam("cabin",  "Cabin",      0.0f, 100.0f, 86.0f, "%", 0));
        addParam(mpc::floatParam("alarm",  "Alarm KT",   0.0f, 12.0f,   0.0f, "dB", 1));
        addParam(mpc::floatParam("mix",    "Mix",        0.0f, 100.0f, 100.0f, "%", 0));
        {   // Appended last so the existing order stays permanent. A meter, not a control.
            mpc::Param b = mpc::floatParam("carframe", "Car Frame", 0.0f, 100.0f, 0.0f, "%", 0);
            b.automatable = false;
            addParam(b);
        }

        // Programs: plain values [volume, rattle, window, cabin, alarm, mix, carframe].
        // The host selects program 0 after loading, so it equals the defaults above.
        addProgram("Stock Priora",   {-4.2f,  78.4f,  49.6f,  86.0f,  0.0f, 100.0f, 0.0f});
        addProgram("Car Test",       {-3.0f,  55.0f,  15.0f,  70.0f,  0.0f, 100.0f, 0.0f});
        addProgram("Shut Tight",     {-4.0f,  60.0f,   0.0f,  90.0f,  0.0f, 100.0f, 0.0f});
        addProgram("Window Cracked", {-4.0f,  70.0f,  30.0f,  80.0f,  0.0f, 100.0f, 0.0f});
        addProgram("Window Down",    {-3.0f,  40.0f, 100.0f,  55.0f,  0.0f, 100.0f, 0.0f});
        addProgram("Trunk Boom",     {-6.0f,  95.0f,   8.0f, 100.0f,  0.0f,  90.0f, 0.0f});
        addProgram("Parking Alarm",  {-5.0f,  50.0f,  35.0f,  70.0f,  7.0f, 100.0f, 0.0f});
        addProgram("Dry",            { 0.0f,   0.0f, 100.0f,   0.0f,  0.0f,   0.0f, 0.0f});
        if (numParams() != kNumParams) mpc::log("PrioraRattle: parameter count mismatch");

        ch_[0].rng.reseed(0x1234ABCDu);
        ch_[1].rng.reseed(0x9E3779B1u);
    }

    void prepare(double sampleRate, int /*maxBlockSize*/) override
    {
        sr_ = sampleRate;
        const int roomMax = (int)(sampleRate * 0.032) + 2;     // the only allocation
        for (Channel& c : ch_)
        {
            c.win1.setSampleRate(sampleRate);
            c.win2.setSampleRate(sampleRate);
            c.lowLp.setCutoff(160.0f, sampleRate);
            c.buzzHp.setCutoff(150.0f, sampleRate);
            c.crackleHp.setCutoff(1800.0f, sampleRate);
            c.rattleLp.setCutoff(900.0f, sampleRate);
            c.reflLp.setCutoff(4500.0f, sampleRate);
            c.room.prepare(roomMax);
        }
        alarmLp_.setCutoff(3800.0f, sampleRate);
        vol_.setTime(20.0f, sampleRate);
        mix_.setTime(20.0f, sampleRate);
        envRelease_    = std::exp(-1.0f / (0.080f * (float)sampleRate));   // bass follower ~80 ms
        bounceRelease_ = std::exp(-1.0f / (0.090f * (float)sampleRate));   // car settles in ~90 ms
        reset();
    }

    void reset() override
    {
        for (Channel& c : ch_) c.reset();
        alarmLp_.reset();
        alarmPhase_ = 0.0f; sweepPhase_ = 0.0f;
        bounceEnv_ = 0.0f;
        jumpStep_.store(0, std::memory_order_relaxed);
        alarmLamp_.store(0, std::memory_order_relaxed);
        skipCarFrameUpdates_ = 2;
        winSmooth_ = get(kWindow) * 0.01f;
        vol_.snap(dbToGain(get(kVolume)));
        mix_.snap(get(kMix) * 0.01f);
        // Do not overwrite the saved visual-frame parameter during a host state
        // restore. The first audio block will refresh it from Window + input.
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int   n   = ctx.numFrames;
        const int   nch = mpc::clamp(ctx.numOutputs, 1, kMaxChannels);
        const float sr  = (float)ctx.sampleRate;

        // ----- per block: read parameters, compute coefficients ------------
        const float rattle = get(kRattle) * 0.01f;
        const float window = get(kWindow) * 0.01f;
        const float cabin  = get(kCabin)  * 0.01f;
        const float alarmDb = get(kAlarm);
        const float alarmLevel = alarmDb > 0.05f ? dbToGain(alarmDb - 30.0f) : 0.0f;   // 12 dB -> -18 dB
        vol_.setTarget(dbToGain(get(kVolume)));
        mix_.setTarget(get(kMix) * 0.01f);

        // Window: shut = ~450 Hz, open = ~14 kHz (exponential), glides so the sweep is click-free.
        winSmooth_ += 0.35f * (window - winSmooth_);
        const float winHz  = 450.0f * std::pow(14000.0f / 450.0f, winSmooth_);
        const float closed = 1.0f - winSmooth_;
        const float scoopDb = -7.0f * closed;                 // mid scoop only while the glass is up
        const BiquadCoeffs scoop = BiquadCoeffs::peak(ctx.sampleRate, 1200.0f, 0.8f, scoopDb);
        const BiquadCoeffs boomC = BiquadCoeffs::peak(ctx.sampleRate, 70.0f, 1.1f, 9.0f * cabin);
        const float rattleHz = 900.0f * std::pow(5000.0f / 900.0f, winSmooth_);   // rattle is muffled by the glass too, just less
        for (Channel& c : ch_)
        {
            c.rattleLp.setCutoff(rattleHz, ctx.sampleRate);
            c.win1.set(winHz, 0.15f);
            c.win2.set(winHz, 0.15f);
            c.boom.setCoeffs(boomC);
        }
        scoopL_.setCoeffs(scoop); scoopR_.setCoeffs(scoop);

        const float trimGain = 2.0f + 18.0f * rattle;
        const float dead     = 0.05f;                         // dead zone of the loose part
        float tapSamples[kMaxChannels][kNumTaps];
        for (int k = 0; k < kNumTaps; ++k)
        {
            tapSamples[0][k] = mpc::clamp(msToSamples(kTapMsL[k], ctx.sampleRate), 1.0f, (float)ch_[0].room.maxDelay() - 1.0f);
            tapSamples[1][k] = mpc::clamp(msToSamples(kTapMsR[k], ctx.sampleRate), 1.0f, (float)ch_[0].room.maxDelay() - 1.0f);
        }
        const float sweepInc = 5.0f / sr;                     // 5 Hz two-tone chirp
        const float loHz = 800.0f / sr, hiHz = 1100.0f / sr;
        bool alarmLampOnBlock = false;

        // ----- per sample ---------------------------------------------------
        for (int i = 0; i < n; ++i)
        {
            const float vol = vol_.process();
            const float mix = mix_.process();

            float dry[kMaxChannels];
            for (int c = 0; c < nch; ++c)
                dry[c] = (ctx.inputs != nullptr && c < ctx.numInputs && ctx.inputs[c] != nullptr) ? ctx.inputs[c][i] : 0.0f;

            // Alarm chirp, gated by how hard the bass hits (shared by both channels).
            float alarm = 0.0f;
            if (alarmLevel > 0.0f)
            {
                const float gate = mpc::clamp((ch_[0].lowEnv + (nch > 1 ? ch_[1].lowEnv : ch_[0].lowEnv)) * 3.0f, 0.0f, 1.0f);
                if (gate > 0.30f) alarmLampOnBlock = true; // short lamp pulse on each audible bass-gated alarm hit
                sweepPhase_ += sweepInc; if (sweepPhase_ >= 1.0f) sweepPhase_ -= 1.0f;
                const float freq = sweepPhase_ < 0.5f ? loHz : hiHz;
                alarmPhase_ += freq; if (alarmPhase_ >= 1.0f) alarmPhase_ -= 1.0f;
                alarm = alarmLp_.process(alarmPhase_ < 0.5f ? 1.0f : -1.0f) * gate * alarmLevel;
            }

            for (int c = 0; c < nch; ++c)
            {
                Channel& ch = ch_[c];
                const float x = dry[c];

                // Bass band and its follower (also feeds the car's jump meter).
                const float low = ch.lowLp.process(x);
                const float al  = std::fabs(low);
                ch.lowEnv = al > ch.lowEnv ? al : ch.lowEnv * envRelease_;
                const float ax = std::fabs(x);
                if (ax > bounceEnv_) bounceEnv_ = ax;

                // --- RATTLE: loose trim chattering to the bass ------------------
                const float trim = low * trimGain;
                float buzz = trim > dead ? trim - dead : (trim < -dead ? trim + dead : 0.0f);
                buzz = ch.buzzHp.process(fastTanh(buzz * 3.0f));
                const float crackle = ch.crackleHp.process(ch.rng.nextBipolar()) * mpc::clamp(ch.lowEnv * 5.0f, 0.0f, 1.0f);
                const float rattleSig = ch.rattleLp.process(rattle * (0.55f * buzz + 0.30f * crackle));

                // --- CABIN: bass resonance + early reflections --------------------
                const float src = x + alarm;
                ch.room.write(src);
                float refl = 0.0f;
                for (int k = 0; k < kNumTaps; ++k) refl += ch.room.readLinear(tapSamples[c][k]) * kTapGain[k];
                refl = ch.reflLp.process(refl);
                float cab = ch.boom.process(src) + cabin * 0.45f * refl;

                // --- WINDOW: closed car heard from outside -------------------------
                cab = ch.win2.process(ch.win1.process(cab, SVF::Mode::Lowpass), SVF::Mode::Lowpass);
                cab = (c == 0 ? scoopL_ : scoopR_).process(cab);

                cab = flushDenormal(cab);
                const float wet = softClip(sanitize(cab * 1.4f + rattleSig));
                ctx.outputs[c][i] = flushDenormal((x + (wet - x) * mix) * vol);
            }
            bounceEnv_ *= bounceRelease_;      // shared release for the jump meter
        }

        // Car jump: input hit x Mix, 7 steps (Mix 0 = the car never moves).
        const float hit = mpc::clamp(bounceEnv_ * 2.0f, 0.0f, 1.0f);
        const int   step = (int)std::lround(hit * mpc::clamp(get(kMix) * 0.01f, 0.0f, 1.0f) * (float)(kJumpSteps - 1));
        jumpStep_.store(step, std::memory_order_relaxed);
        alarmLamp_.store(alarmLampOnBlock ? 1 : 0, std::memory_order_relaxed);
        if (skipCarFrameUpdates_ > 0)
            --skipCarFrameUpdates_; // let the host finish its state restore before refreshing the meter
        else
            writeCarFrame();
    }

    // The window state must follow the Window knob even if no audio is running.
    void parameterChanged(int index, float /*plainValue*/) override
    {
        // Loading a saved chunk calls parameterChanged for every restored value.
        // Leave the saved Car Frame untouched until the host has finished restore.
        if (isRestoringState()) return;
        if (index == kWindow || index == kMix) writeCarFrame();
    }

private:
    // Picks the car picture: window state (0 = shut .. 3 = open) x jump step (0..6).
    // Written only when the frame changes. Trivial and lock-free (an atomic store).
    void writeCarFrame()
    {
        if (numParams() <= kCarFrame) return;                      // still constructing
        const int w = (int)std::lround(mpc::clamp(get(kWindow) * 0.01f, 0.0f, 1.0f) * (float)(kWindowStates - 1));
#ifndef PRIORA_NO_BOUNCE_METER   // build with --define PRIORA_NO_BOUNCE_METER=1: the car never jumps
        const int j = mpc::clamp(jumpStep_.load(std::memory_order_relaxed), 0, kJumpSteps - 1);
#else
        const int j = 0;
#endif
        const int lamp = mpc::clamp(alarmLamp_.load(std::memory_order_relaxed), 0, 1);
        const int frame = lamp * kCarWindowJumpFrames + w * kJumpSteps + j;
        if (frame == lastFrame_.load(std::memory_order_relaxed)) return;
        lastFrame_.store(frame, std::memory_order_relaxed);
        setNormalised(kCarFrame, (float)frame / (float)(kCarFrames - 1));
        notifyHostParameterChanged(kCarFrame);
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "Priora Rattle";
        info.vendor       = "CustomLab";     // must match plugin.json "manufacturer"
        info.uniqueId     = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);   // must match plugin.json "uid"
        info.version      = 1001;            // 1.0.1.0
        info.isInstrument = false;
        info.numInputs    = 2;
        info.numOutputs   = 2;
        info.tailSamples  = 4410;            // cabin reflections + 80 ms follower tail
        return info;
    }

    static constexpr char kUid[5] = "CD3V";

    Channel   ch_[kMaxChannels];
    Biquad    scoopL_, scoopR_;
    OnePoleLP alarmLp_;
    Smoother  vol_, mix_;
    double    sr_ = 44100.0;
    float     envRelease_ = 0.999f, bounceRelease_ = 0.999f;
    float     alarmPhase_ = 0.0f, sweepPhase_ = 0.0f, winSmooth_ = 0.5f;
    float     bounceEnv_ = 0.0f;
    std::atomic<int> jumpStep_{0};
    std::atomic<int> alarmLamp_{0};
    std::atomic<int> lastFrame_{-1};
    int skipCarFrameUpdates_ = 2; // audio-thread owned; lets saved state round-trip cleanly
};

MPC_PLUGIN_ENTRY(PrioraRattle)
