#include "FeedbackSynthControls.h"
#include <functional>

using namespace infrasonic;
using namespace infrasonic::FeedbackSynth;
using namespace daisy;

////////////// SIMPLE X DAISY PINOUT CHEATSHEET ///////////////

// 3v3           29  |       |   20    AGND
// D15 / A0      30  |       |   19    OUT 01
// D16 / A1      31  |       |   18    OUT 00
// D17 / A2      32  |       |   17    IN 01
// D18 / A3      33  |       |   16    IN 00
// D19 / A4      34  |       |   15    D14   -> Delay switch
// D20 / A5      35  |       |   14    D13   -> Keyboard enable switch
// D21 / A6      36  |       |   13    D12
// D22 / A7      37  |       |   12    D11   -> Key 11 (B)
// D23 / A8      38  |       |   11    D10   -> Key 10 (A#)
// D24 / A9      39  |       |   10    D9    -> Key 9  (A)
// D25 / A10     40  |       |   09    D8    -> Key 8  (G#)
// D26           41  |       |   08    D7    -> Key 7  (G)
// D27           42  |       |   07    D6    -> Key 6  (F#)
// D28 / A11     43  |       |   06    D5    -> Key 5  (F)
// D29           44  |       |   05    D4    -> Key 4  (E)
// D30           45  |       |   04    D3    -> Key 3  (D#)
// 3v3 Digital   46  |       |   03    D2    -> Key 2  (D)
// VIN           47  |       |   02    D1    -> Key 1  (C#)
// DGND          48  |       |   01    D0    -> Key 0  (C)
//
// A11 (pin 43) -> Glide knob

// TODO: Add footprint numbers to these

static constexpr daisy::Pin kFreqKnobAdcPin             = daisy::seed::A10; // Simple bottom pin 40
static constexpr daisy::Pin kFeedbackGainKnobPin        = daisy::seed::A9;  // Simple bottom pin 39
static constexpr daisy::Pin kFeedbackBodyKnobPin        = daisy::seed::A5;  // Simple bottom pin 35
static constexpr daisy::Pin kFeedbackLowpassKnobAdcPin  = daisy::seed::A4;  // Simple bottom pin 34
static constexpr daisy::Pin kFeedbackHighpassKnobAdcPin = daisy::seed::A8;  // Simple bottom pin 38
static constexpr daisy::Pin kRevMixKnobAdcPin           = daisy::seed::A7;  // Simple bottom pin 37
static constexpr daisy::Pin kRevDecayKnobAdcPin         = daisy::seed::A6;  // Simple bottom pin 36
static constexpr daisy::Pin kEchoSendKnobAdcPin         = daisy::seed::A1;  // Simple bottom pin 31
static constexpr daisy::Pin kEchoTimeKnobAdcPin         = daisy::seed::A0;  // Simple bottom pin 30
static constexpr daisy::Pin kEchoFeedbackKnobAdcPin     = daisy::seed::A3;  // Simple bottom pin 33
static constexpr daisy::Pin kOutputVolumeAdcPin         = daisy::seed::A2;  // Simple bottom pin 32
static constexpr daisy::Pin kGlideKnobAdcPin            = daisy::seed::A11; // Simple bottom pin 43
static constexpr daisy::Pin kDelaySwitchPin             = daisy::seed::D14; // Simple bottom pin 15
static constexpr daisy::Pin kKbdEnableSwitchPin         = daisy::seed::D13; // Simple bottom pin 14

// 12-note keyboard: one momentary SPST button per semitone, on D0..D11
static constexpr daisy::Pin kKeyPins[] = {
    daisy::seed::D0,  daisy::seed::D1,  daisy::seed::D2,  daisy::seed::D3,
    daisy::seed::D4,  daisy::seed::D5,  daisy::seed::D6,  daisy::seed::D7,
    daisy::seed::D8,  daisy::seed::D9,  daisy::seed::D10, daisy::seed::D11
};

// Keyboard layout: lowest note (C1) and how many octaves the Frequency knob spans
static constexpr uint8_t kKbdRootNote   = 24;   // MIDI note C1
static constexpr uint8_t kKbdNumOctaves = 4;    // notes 24..71, within the 16-72 param range

// Fixed glide time used in continuous sweep mode (matches original pitch feel).
// The glide knob only takes effect in keyboard mode.
static constexpr float kSweepGlideTime = 0.2f;

// --- "Stability" modulation (standard-mode function of the glide knob) ---
// Three independent slow random LFOs (daisysp::Jitter) gently wander a few
// controls so a held drone keeps evolving. Fully CW = maximum drift.
// Per-LFO random-rate bounds in Hz (new random target every ~8-60s).
static constexpr float kLfoCpsMin[] = { 0.030f, 0.020f, 0.015f };
static constexpr float kLfoCpsMax[] = { 0.130f, 0.090f, 0.070f };
// Modulation depths at full Stability, in normalized (0-1) parameter space.
static constexpr float kLpfModDepth   = 0.12f; // lfo_[0] -> feedback LPF cutoff
static constexpr float kBodyModDepth  = 0.08f; // lfo_[1] -> feedback body/delay
static constexpr float kPitchModDepth = 0.006f;// lfo_[2] -> string pitch (~0.34 semitone)

void Controls::Init(DaisySeed &hw, Engine &engine) {
    params_.Init(hw.AudioSampleRate() / hw.AudioBlockSize());
    del_sw_.Init(
        static_cast<dsy_gpio_pin>(kDelaySwitchPin),
        1000.0f,
        Switch::TYPE_TOGGLE,
        Switch::POLARITY_INVERTED,
        Switch::PULL_UP
    );
    kbd_sw_.Init(
        static_cast<dsy_gpio_pin>(kKbdEnableSwitchPin),
        1000.0f,
        Switch::TYPE_TOGGLE,
        Switch::POLARITY_INVERTED,
        Switch::PULL_UP
    );
    for (size_t i = 0; i < kNumKeys; i++) {
        keys_[i].Init(
            static_cast<dsy_gpio_pin>(kKeyPins[i]),
            1000.0f,
            Switch::TYPE_MOMENTARY,
            Switch::POLARITY_INVERTED,
            Switch::PULL_UP
        );
    }
    // Stability modulation: slow random LFOs + knob smoothing
    control_rate_ = hw.AudioSampleRate() / hw.AudioBlockSize();
    stability_smooth_coef_ = onepole_coef(0.1f, control_rate_);
    for (size_t i = 0; i < kNumLfos; i++) {
        lfo_[i].Init(control_rate_);
        lfo_[i].SetAmp(1.0f);            // Process() returns [0,1); centered when used
        lfo_[i].SetCpsMin(kLfoCpsMin[i]);
        lfo_[i].SetCpsMax(kLfoCpsMax[i]);
    }

    initADCs(hw);
    registerParams(engine);
}

void Controls::Update(DaisySeed &hw) {
    // --- Keyboard mode switch + note buttons ---
    kbd_sw_.Debounce();
    for (size_t i = 0; i < kNumKeys; i++) {
        keys_[i].Debounce();
        // Latch: the most recently pressed key selects the semitone
        if (keys_[i].RisingEdge()) {
            selected_semitone_ = static_cast<uint8_t>(i);
        }
    }

    const float freq_knob = 1.0f - hw.adc.GetFloat(0);
    // Aux knob (ADC 11) is Glide in keyboard mode, Stability in standard mode
    const float aux_knob = 1.0f - hw.adc.GetFloat(11);

    // Advance the slow random LFOs and center them to bipolar [-1, 1)
    const float lfo_lpf   = 2.0f * (lfo_[0].Process() - 0.5f);
    const float lfo_body  = 2.0f * (lfo_[1].Process() - 0.5f);
    const float lfo_pitch = 2.0f * (lfo_[2].Process() - 0.5f);

    // Stability depth follows the knob in standard mode, disabled in keyboard mode.
    // Smoothed so turning the knob (and switching modes) doesn't zipper/jump.
    const float stability_target = kbd_sw_.Pressed() ? 0.0f : aux_knob;
    daisysp::fonepole(stability_, stability_target, stability_smooth_coef_);

    const float off_lpf   = stability_ * kLpfModDepth   * lfo_lpf;
    const float off_body  = stability_ * kBodyModDepth  * lfo_body;
    const float off_pitch = stability_ * kPitchModDepth * lfo_pitch;

    if (kbd_sw_.Pressed()) {
        // Keyboard mode: Frequency knob selects the octave, buttons the semitone
        const int octave = static_cast<int>(freq_knob * (kKbdNumOctaves - 1) + 0.5f);
        const float note = static_cast<float>(kKbdRootNote + octave * 12 + selected_semitone_);
        params_.Update(Parameter::Frequency, note);
        // Aux knob is Glide (portamento time) in keyboard mode
        params_.UpdateNormalized(Parameter::Glide, aux_knob);
    } else {
        // Standard mode: continuous pitch sweep with subtle Stability drift, fixed glide
        params_.UpdateNormalized(Parameter::Frequency, freq_knob + off_pitch);
        params_.Update(Parameter::Glide, kSweepGlideTime);
    }

    // FeedbackBody and FeedbackLPFCutoff also wander with Stability (off_* are 0 in
    // keyboard mode); UpdateNormalized clamps the summed value back into [0,1].
    params_.UpdateNormalized(Parameter::FeedbackGain,       1.0f - hw.adc.GetFloat(1));
    params_.UpdateNormalized(Parameter::FeedbackBody,       (1.0f - hw.adc.GetFloat(2)) + off_body);
    params_.UpdateNormalized(Parameter::FeedbackLPFCutoff,  (1.0f - hw.adc.GetFloat(3)) + off_lpf);
    params_.UpdateNormalized(Parameter::FeedbackHPFCutoff,  1.0f - hw.adc.GetFloat(4));
    params_.UpdateNormalized(Parameter::ReverbMix,          1.0f - hw.adc.GetFloat(5));
    // Special mapping for reverb feedback/decay (anti-exponential tension curve)
    params_.UpdateNormalized(Parameter::ReverbDecay,        ftension(1.0f - hw.adc.GetFloat(6), -3.0f));
    params_.UpdateNormalized(Parameter::EchoDelaySend,      1.0f - hw.adc.GetFloat(7));
    // Delay switch doubles or halves delay time instantly for doppler warp
    del_sw_.Debounce();
    float delay_norm = 1.0f - hw.adc.GetFloat(8);
    float delay_scale = del_sw_.Pressed() ? 0.5f : 1.0f;
    params_.UpdateNormalized(Parameter::EchoDelayTime, delay_norm * delay_scale);
    params_.UpdateNormalized(Parameter::EchoDelayFeedback,  1.0f - hw.adc.GetFloat(9));
    params_.UpdateNormalized(Parameter::OutputVolume,       1.0f - hw.adc.GetFloat(10));
}

void Controls::initADCs(DaisySeed &hw) {
    AdcChannelConfig config[kNumAdcChannels];

    config[0].InitSingle(kFreqKnobAdcPin);
    config[1].InitSingle(kFeedbackGainKnobPin);
    config[2].InitSingle(kFeedbackBodyKnobPin);
    config[3].InitSingle(kFeedbackLowpassKnobAdcPin);
    config[4].InitSingle(kFeedbackHighpassKnobAdcPin);
    config[5].InitSingle(kRevMixKnobAdcPin);
    config[6].InitSingle(kRevDecayKnobAdcPin);
    config[7].InitSingle(kEchoSendKnobAdcPin);
    config[8].InitSingle(kEchoTimeKnobAdcPin);
    config[9].InitSingle(kEchoFeedbackKnobAdcPin);
    config[10].InitSingle(kOutputVolumeAdcPin);
    config[11].InitSingle(kGlideKnobAdcPin);

    hw.adc.Init(config, kNumAdcChannels);
    hw.adc.Start();
}

void Controls::registerParams(Engine &engine) {
    using namespace std::placeholders;

    // String freq/pitch as note number.
    // Pitch smoothing/glide is handled in the engine, so keep the registry
    // smoothing short here to avoid double-lagging the glide.
    params_.Register(Parameter::Frequency, 40.0f, 16.0f, 72.0f,
        std::bind(&Engine::SetStringPitch, &engine, _1), 0.02f);

    // Portamento/glide time in seconds (active in keyboard mode)
    params_.Register(Parameter::Glide, kSweepGlideTime, 0.005f, 5.0f,
        std::bind(&Engine::SetGlideTime, &engine, _1), 0.05f, daisysp::Mapping::EXP);

    // Feedback Gain in dbFS
    params_.Register(Parameter::FeedbackGain, -60.0f, -60.0f, 12.0f,
        std::bind(&Engine::SetFeedbackGain, &engine, _1));

    // Feedback body/delay in seconds
    params_.Register(Parameter::FeedbackBody, 0.001f, 0.001f, 0.1f,
        std::bind(&Engine::SetFeedbackDelay, &engine, _1), 1.0f, daisysp::Mapping::EXP);

    // Feedback filter cutoffs in hz
    params_.Register(Parameter::FeedbackLPFCutoff, 18000.0f, 100.0f, 18000.0f,
        std::bind(&Engine::SetFeedbackLPFCutoff, &engine, _1), 0.05f, daisysp::Mapping::LOG);
    params_.Register(Parameter::FeedbackHPFCutoff, 250.0f, 10.0f, 4000.0f,
        std::bind(&Engine::SetFeedbackHPFCutoff, &engine, _1), 0.05f, daisysp::Mapping::LOG);

    // Reverb Mix
    params_.Register(Parameter::ReverbMix, 0.0f, 0.0f, 1.0f,
        std::bind(&Engine::SetReverbMix, &engine, _1));

    // Reverb Feedback (input is mapped to anti-exponential on ADC read)
    params_.Register(Parameter::ReverbDecay, 0.2f, 0.2f, 1.0f,
        std::bind(&Engine::SetReverbFeedback, &engine, _1));

    // Echo Delay send
    params_.Register(Parameter::EchoDelaySend, 0.0f, 0.0f, 1.0f,
        std::bind(&Engine::SetEchoDelaySendAmount, &engine, _1), 0.05f, daisysp::Mapping::EXP);

    // Echo Delay time in s
    params_.Register(Parameter::EchoDelayTime, 0.5f, 0.05f, 5.0f,
        std::bind(&Engine::SetEchoDelayTime, &engine, _1), 0.1f, daisysp::Mapping::EXP);

    // Echo Delay feedback
    params_.Register(Parameter::EchoDelayFeedback, 0.0f, 0.0f, 1.5f,
        std::bind(&Engine::SetEchoDelayFeedback, &engine, _1));

    // Output level
    params_.Register(Parameter::OutputVolume, 0.5f, 0.0f, 1.0f,
        std::bind(&Engine::SetOutputLevel, &engine, _1), 0.05f, daisysp::Mapping::EXP);
}
