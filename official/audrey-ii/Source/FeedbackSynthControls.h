#pragma once
#ifndef INFS_FEEDBACKSYNTHCONTROLS_H
#define INFS_FEEDBACKSYNTHCONTROLS_H

#include <daisy.h>
#include <daisy_seed.h>
#include "FeedbackSynthEngine.h"
#include "ParameterRegistry.h"

namespace infrasonic {
namespace FeedbackSynth {

class Controls {

public:

    Controls() = default;
    ~Controls() = default;

    void Init(daisy::DaisySeed &hw, Engine &engine);

    void Update(daisy::DaisySeed &hw);

    void Process() {
        params_.Process();
    }

private:

    static const size_t kNumAdcChannels = 12;

    /// Number of note buttons in the keyboard (one octave of semitones)
    static const size_t kNumKeys = 12;

    /// Number of slow random LFOs driving the "Stability" modulation
    static const size_t kNumLfos = 3;

    /// Identifies a parameter of the synth engine
    /// The order here is the same order as the ADC pin configs in the cpp file
    enum class Parameter : uint8_t {
        Frequency           = 0,
        FeedbackGain,       // 1
        FeedbackBody,       // 2
        FeedbackLPFCutoff,  // 3
        FeedbackHPFCutoff,  // 4
        ReverbMix,          // 5
        ReverbDecay,        // 6
        EchoDelaySend,      // 7
        EchoDelayTime,      // 8
        EchoDelayFeedback,  // 9
        OutputVolume,       // 10
        Glide               // 11 (keyboard-mode portamento time)
    };

    using Parameters = ParameterRegistry<Parameter>;

    Parameters params_;
    daisy::Switch del_sw_;

    // Keyboard mode: enable toggle + one momentary button per semitone
    daisy::Switch kbd_sw_;
    daisy::Switch keys_[kNumKeys];
    uint8_t selected_semitone_ = 0; // latched note within octave (0-11)

    // "Stability": in standard mode the glide knob drives slow random LFOs that
    // subtly wander a few controls so a held drone keeps evolving.
    float control_rate_ = 0.0f;
    float stability_ = 0.0f;              // smoothed 0-1 modulation depth
    float stability_smooth_coef_ = 1.0f;
    daisysp::Jitter lfo_[kNumLfos];       // slow random line generators

    void initADCs(daisy::DaisySeed &hw);
    void registerParams(Engine &engine);
};

}
}

#endif
