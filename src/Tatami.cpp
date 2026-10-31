////////////////////////////////////////////////////////////
//
//   Tatami
//
//   written by Cody Geary
//   Copyright 2024, MIT License
//
//   A wave-shaper and wave-folder
//
////////////////////////////////////////////////////////////

#include "rack.hpp"
#include "plugin.hpp"
#include <cmath>
using namespace rack;

template<typename T, size_t Size>
class CircularBuffer {
private:
    T buffer[Size];
    size_t index = 0;

public:
    CircularBuffer() {
        // Initialize buffer to zero
        for (size_t i = 0; i < Size; ++i) buffer[i] = T{};
    }

    void push(T value) {
        buffer[index] = value;
        index = (index + 1) % Size;
    }

    T& operator[](size_t i) {
        return buffer[(index + i) % Size];
    }

    const T& operator[](size_t i) const {
        return buffer[(index + i) % Size];
    }

    static constexpr size_t size() {
        return Size;
    }
};

// Utility function to constrain input to the range [-pi, pi]
float wrapToPi(float x) {
    const float twoPi = 2.0f * M_PI;
    x = fmod(x + M_PI, twoPi); // Wrap x to [0, 2*pi)
    if (x < 0.0f) x += twoPi; // Ensure non-negative result
    return x - M_PI;          // Shift to [-pi, pi]
}


// Sine approximation with cyclic input. Taylor to x^11, so it is within
// about 0.001 of sin at the wrap point (to x^9 it was 0.007 off).
float polySin(float x) {
    x = wrapToPi(x);
    float x2 = x * x;       // x^2
    float x3 = x * x2;      // x^3
    float x5 = x3 * x2;     // x^5
    float x7 = x5 * x2;     // x^7
    float x9 = x7 * x2;     // x^9
    float x11 = x9 * x2;    // x^11
    return x - x3 / 6.0f + x5 / 120.0f - x7 / 5040.0f + x9 / 362880.0f - x11 / 39916800.0f;
}


// Cosine approximation with cyclic input. Taylor to x^10, so it is within
// about 0.002 of cos at the wrap point (to x^8 it was 0.024 off). It is the
// antiderivative the folder's ADAA uses for polySin, so the two must agree.
float polyCos(float x) {
    x = wrapToPi(x);
    float x2 = x * x;       // x^2
    float x4 = x2 * x2;     // x^4
    float x6 = x4 * x2;     // x^6
    float x8 = x6 * x2;     // x^8
    float x10 = x8 * x2;    // x^10
    return 1.0f - x2 / 2.0f + x4 / 24.0f - x6 / 720.0f + x8 / 40320.0f - x10 / 3628800.0f;
}

// -----------------------------------------------------------------------------
// TatamiFolder -- the wavefolding curve and its first-order ADAA, one per
// channel and side.
//
// The SHAPE control morphs through three curves:
//   logistic L(x) = 2 / (1 + e^-2x) - 1     antiderivative log(2 cosh x)
//   sine     S(x) = sin x                   antiderivative -cos x
//   power    P(x) = sin(sgn(x) |x|^p)       no closed form
// 0..1 morphs L to S, 1..2 morphs S to P with p rising 1 to 1.5, and 2..3
// morphs P (p = 1.5) back to L.
//
// ADAA outputs the curve's average over the step from the previous input to
// this one. L and S use their antiderivatives; P uses Simpson's rule over the
// step, which needs no divide. Each piece is an average over the same step,
// so the morph of the averages is the average of the morph.
// -----------------------------------------------------------------------------
struct TatamiFolder {
    float lastInput    = 0.f;
    float lastPower    = 0.f;   // P(lastInput) at lastExponent, reused next sample
    float lastExponent = -1.f;

    static float logistic(float x) {
        return 2.0f / (1.0f + expf(-2.0f * x)) - 1.0f;
    }
    // log(2 cosh x), written so it never overflows.
    static float logisticAntiderivative(float x) {
        float m = fabsf(x);
        return m + log1pf(expf(-2.0f * m));
    }
    static float powerSin(float x, float exponent) {
        return polySin(sgn(x) * powf(fabsf(x), exponent));
    }

    // Static curve value, for the display and for the symmetry offset.
    static float shapeValue(float x, float shape) {
        if (shape <= 1.0f)
            return logistic(x) * (1.f - shape) + polySin(x) * shape;
        if (shape <= 2.0f) {
            float morph = shape - 1.f;
            return polySin(x) * (1.f - morph) + powerSin(x, 1.f + 0.5f * morph) * morph;
        }
        float morph = shape - 2.f;
        return powerSin(x, 1.5f) * (1.f - morph) + logistic(x) * morph;
    }

    // Average of L and of S over [last, x]. Below the step size where the
    // difference quotient loses precision (relative to |x|, since the
    // antiderivatives grow with it), the midpoint value stands in.
    static void averageLS(float x, float last, float& avgL, float& avgS) {
        float delta = x - last;
        if (fabsf(delta) > 1e-3f * (1.f + fabsf(x))) {
            avgL = (logisticAntiderivative(x) - logisticAntiderivative(last)) / delta;
            avgS = (polyCos(last) - polyCos(x)) / delta;
        } else {
            float mid = 0.5f * (x + last);
            avgL = logistic(mid);
            avgS = polySin(mid);
        }
    }

    float averageP(float x, float exponent) {
        float before = (exponent == lastExponent) ? lastPower : powerSin(lastInput, exponent);
        float now    = powerSin(x, exponent);
        float mid    = powerSin(0.5f * (x + lastInput), exponent);
        lastPower    = now;
        lastExponent = exponent;
        return (before + 4.f * mid + now) * (1.f / 6.f);
    }

    float process(float x, float shape) {
        float avgL, avgS;
        averageLS(x, lastInput, avgL, avgS);
        float out;
        if (shape <= 1.0f) {
            out = avgL * (1.f - shape) + avgS * shape;
            lastExponent = -1.f;   // P was not tracked this sample
        } else if (shape <= 2.0f) {
            float morph = shape - 1.f;
            out = avgS * (1.f - morph) + averageP(x, 1.f + 0.5f * morph) * morph;
        } else {
            float morph = shape - 2.f;
            out = averageP(x, 1.5f) * (1.f - morph) + avgL * morph;
        }
        lastInput = x;
        return out;
    }

    void reset() { lastInput = 0.f; lastPower = 0.f; lastExponent = -1.f; }
};


struct SecondOrderHPF {
    float x1 = 0, x2 = 0; // previous two inputs
    float y1 = 0, y2 = 0; // previous two outputs
    float a0, a1, a2;     // filter coefficients for the input
    float b1, b2;         // filter coefficients for the output

    SecondOrderHPF() {}

    // Initialize the filter coefficients
    void setCutoffFrequency(float sampleRate, float cutoffFreq) {
        float w0 = 2 * M_PI * cutoffFreq / sampleRate;
        float cosw0 = polyCos(w0);
        float sinw0 = polySin(w0);
        float alpha = sinw0 / 2 * sqrt(2);  // sqrt(2) results in a Butterworth filter

        float a = 1 + alpha;
        a = fmax(a, 0.00001f); //prevent div by zero
        a0 = (1 + cosw0) / 2 / a;
        a1 = -(1 + cosw0) / a;
        a2 = (1 + cosw0) / 2 / a;
        b1 = -2 * cosw0 / a;
        b2 = (1 - alpha) / a;
    }

    // Rewind the delay lines, keeping the coefficients.
    void reset() { x1 = x2 = y1 = y2 = 0.f; }

    // Process the input sample
    float process(float input) {
        float output = a0 * input + a1 * x1 + a2 * x2 - b1 * y1 - b2 * y2;
        x2 = x1;
        x1 = input;
        y2 = y1;
        y1 = output;
        return output;
    }
};

static constexpr float COMPRESS_ENV_FLOOR = 0.01f;   // volts; see the envelope in process()

#include "Filter6pButter.h"
// -----------------------------------------------------------------------------
// TatamiFolder2x -- the folder, optionally run at twice the sample rate.
//
// Zero-stuffed upsample (gain 2 restores the level), fold with ADAA at the 2x
// rate, then decimate; both filters are 6-pole Butterworths at 0.45 of the
// base rate. At 2x the ADAA's averaging also sits over the interpolator's
// leftover image just under the 2x Nyquist, which is why 2x measured cleaner
// than 4x or 8x through the same filters: 18-31 dB less aliasing than ADAA
// alone at high density, for about four times the folder's cost. DC passes at
// unity, so the static symmetry offset still matches TatamiFolder::shapeValue.
// -----------------------------------------------------------------------------
struct TatamiFolder2x {
    Filter6PButter up, down;
    TatamiFolder folder;

    TatamiFolder2x() {
        up.setCutoffFreq(0.45f * 0.5f);     // as a fraction of the 2x rate
        down.setCutoffFreq(0.45f * 0.5f);
    }
    bool wasOversampling = false;

    // oversample = false runs the folder at the base rate (ADAA alone). The
    // resampling filters are cleared when 2x is switched on, so they never
    // replay what they held from before.
    float process(float x, float shape, bool oversample) {
        if (oversample != wasOversampling) {
            wasOversampling = oversample;
            up.reset();
            down.reset();
        }
        if (!oversample) return folder.process(x, shape);
        down.process(folder.process(up.process(2.f * x), shape));
        return down.process(folder.process(up.process(0.f), shape));
    }
    void reset() { up.reset(); down.reset(); folder.reset(); }
};

struct Tatami : Module {
    enum ParamId {
        SHAPE_ATT_PARAM,
        SHAPE_PARAM,
        COMPRESS_ATT_PARAM,
        COMPRESS_PARAM,
        SYMMETRY_ATT_PARAM,
        SYMMETRY_PARAM,
        DENSITY_PARAM1,
        DENSITY_ATT_PARAM,
        DENSITY_PARAM2,
        PARAMS_LEN
    };
    enum InputId {
        AUDIO_L_INPUT,
        SHAPE_INPUT,
        AUDIO_R_INPUT,
        COMPRESS_INPUT,
        SYMMETRY_INPUT,
        DENSITY_INPUT1,
        DENSITY_INPUT2,
        INPUTS_LEN
    };
    enum OutputId {
        AUDIO_L_OUTPUT,
        AUDIO_R_OUTPUT,
        OUTPUTS_LEN
    };
    enum LightId {
        LIGHTS_LEN
    };

    float sampleRate = APP->engine->getSampleRate();
    float scaleFactor = sampleRate / 96000.0f; // Reference sample rate (96 kHz)
    float decayRate = pow(0.999f, scaleFactor);  // Decay rate adjusted for sample rate
    float increment_factor = 44100.f/(1024.f * sampleRate);

    float alpha = 0.01f;
    float inputL[16] = {0.0f};
    float inputR[16] = {0.0f};
    float envPeakL[16] = {0.0f};
    float envPeakR[16] = {0.0f};
    float filteredEnvelopeL[16] = {0.0f};
    float filteredEnvelopeR[16] = {0.0f};
    TatamiFolder2x folderL[16], folderR[16];
    float outputL[16] = {0.0f};
    float outputR[16] = {0.0f};
    bool initialize = true;
    bool applyFilters = true;
    // Runs the folder at 2x (TatamiFolder2x). The JSON key and menu slot are
    // those of the old "8x Supersampling" option, which only lowpassed the
    // output, so patches that had it on get the real thing.
    bool isSupersamplingEnabled = false;
    
    // Declare high-pass filter
    SecondOrderHPF hpfL[16], hpfR[16];

    //For the display
    CircularBuffer<float, 1024> waveBuffers[3];
    float oscPhase = 0.0f;
    float prevOscVal = 0.0f;
    float funcPhase = 0.0f;
    float zeroCrossingPhase = 0.0f;

    CircularBuffer<float, 1024> tempBuffer;
    int tempBufferIndex = 0;
    float tempBufferPhase = 0.0f;


    // Save state to JSON
    json_t* toJson() override {
        json_t* rootJ = Module::toJson();
        json_object_set_new(rootJ, "applyFilters", json_boolean(applyFilters));
        json_object_set_new(rootJ, "isSupersamplingEnabled", json_boolean(isSupersamplingEnabled));

        return rootJ;
    }

    // Load state from JSON
    void fromJson(json_t* rootJ) override {
        Module::fromJson(rootJ);
        json_t* applyFiltersJ = json_object_get(rootJ, "applyFilters");
        if (applyFiltersJ) {
            applyFilters = json_is_true(applyFiltersJ);
        }
        json_t* isSupersamplingEnabledJ = json_object_get(rootJ, "isSupersamplingEnabled");
        if (isSupersamplingEnabledJ) {
            isSupersamplingEnabled = json_is_true(isSupersamplingEnabledJ);
        }
    }

    Tatami() : Module() {
        config(PARAMS_LEN, INPUTS_LEN, OUTPUTS_LEN, LIGHTS_LEN);

        configParam(SHAPE_ATT_PARAM, 0.f, 1.f, 0.f, "Shape Att.");
        configParam(SHAPE_PARAM, 0.f, 3.f, 0.f, "Wave Shape");
        configParam(COMPRESS_ATT_PARAM, 0.f, 1.f, 0.f, "Compress Att.");
        configParam(COMPRESS_PARAM, 0.f, 10.f, 0.f, "Pre Folding Compression");
        configParam(SYMMETRY_ATT_PARAM, 0.f, 1.f, 0.f, "Symmetry Att.");
        configParam(SYMMETRY_PARAM, -5.f, 5.f, 0.f, "Symmetry - Input Bias");
        configParam(DENSITY_PARAM1, 1.f, 20.f, 1.f, "Folding Density Left");
        configParam(DENSITY_PARAM2, 1.f, 20.f, 1.f, "Folding Density Right");
        configParam(DENSITY_ATT_PARAM, 0.f, 1.f, 0.f, "Density Att.");

        configInput(AUDIO_L_INPUT, "L Audio");
        configInput(AUDIO_R_INPUT, "R Audio");

        configInput(SHAPE_INPUT, "Shape CV");
        configInput(COMPRESS_INPUT, "Compress CV");
        configInput(SYMMETRY_INPUT, "Symmetry CV");
        configInput(DENSITY_INPUT1, "Density Left CV");
        configInput(DENSITY_INPUT2, "Density Right CV");

        configOutput(AUDIO_L_OUTPUT, "L Audio");
        configOutput(AUDIO_R_OUTPUT, "R Audio");

    }

    void onSampleRateChange() override {
        sampleRate = APP->engine->getSampleRate();
        initialize = true;   // the HPFs are retuned on the next sample
        // Calculate scale factor based on the current sample rate
        scaleFactor = sampleRate / 96000.0f; // Reference sample rate (96 kHz)
        // Adjust alpha and decayRate based on sample rate
        alpha = 0.01f / scaleFactor;  // Smoothing factor for envelope
        decayRate = pow(0.999f, scaleFactor);  // Decay rate adjusted for sample rate
        increment_factor = 44100.f/(1024.f * sampleRate);
    }
    
    void process(const ProcessArgs& args) override {

        // Setup filters
        if (initialize){
            for (int i=0; i<16; i++){
                hpfL[i].setCutoffFrequency(sampleRate, 10.0f); // Set cutoff frequency
                hpfR[i].setCutoffFrequency(sampleRate, 10.0f);
            }
            initialize = false;
        }

        int audioLChannels = inputs[AUDIO_L_INPUT].getChannels();
        int audioRChannels = inputs[AUDIO_R_INPUT].getChannels();

        int numChannels = std::max(audioLChannels, audioRChannels);
        numChannels = std::max(numChannels, 1);
        outputs[AUDIO_L_OUTPUT].setChannels(numChannels);
        outputs[AUDIO_R_OUTPUT].setChannels(numChannels);

        // Check if each input is monophonic
        bool isShapeMonophonic = inputs[SHAPE_INPUT].isConnected() && (inputs[SHAPE_INPUT].getChannels() == 1);
        bool isCompressMonophonic = inputs[COMPRESS_INPUT].isConnected() && (inputs[COMPRESS_INPUT].getChannels() == 1);
        bool isSymmetryMonophonic = inputs[SYMMETRY_INPUT].isConnected() && (inputs[SYMMETRY_INPUT].getChannels() == 1);
        bool isDensity1Monophonic = inputs[DENSITY_INPUT1].isConnected() && (inputs[DENSITY_INPUT1].getChannels() == 1);
        bool isDensity2Monophonic = inputs[DENSITY_INPUT2].isConnected() && (inputs[DENSITY_INPUT2].getChannels() == 1);

        // Get monophonic input values
        float shapeMonoValue = isShapeMonophonic ? inputs[SHAPE_INPUT].getVoltage(0) : 0.0f;
        float compressMonoValue = isCompressMonophonic ? inputs[COMPRESS_INPUT].getVoltage(0) : 0.0f;
        float symmetryMonoValue = isSymmetryMonophonic ? inputs[SYMMETRY_INPUT].getVoltage(0) : 0.0f;
        float densityMonoValue1 = isDensity1Monophonic ? inputs[DENSITY_INPUT1].getVoltage(0) : 0.0f;
        float densityMonoValue2 = isDensity2Monophonic ? inputs[DENSITY_INPUT2].getVoltage(0) : 0.0f;

        if (inputs[DENSITY_INPUT1].isConnected() && !inputs[DENSITY_INPUT2].isConnected()) {
            // Normalize Density Input 2 to Density Input 1
            densityMonoValue2 = densityMonoValue1;
        } else if (!inputs[DENSITY_INPUT1].isConnected() && inputs[DENSITY_INPUT2].isConnected()) {
            // Normalize Density Input 1 to Density Input 2
            densityMonoValue1 = densityMonoValue2;
        }

        float shape_top = 0.0f;
        float zero_tracking = 0.0f;

        for (int c = 0; c < numChannels; c++) {
            // Process Shape input
            float shape = params[SHAPE_PARAM].getValue();
            if (inputs[SHAPE_INPUT].isConnected()) {
                shape += (isShapeMonophonic ? shapeMonoValue : inputs[SHAPE_INPUT].getVoltage(c)) * params[SHAPE_ATT_PARAM].getValue();
            }

            // Wrap the shape value to the range [0, 3)
            shape = fmod(shape, 3.0f);
            if (shape < 0.0f) {
                shape += 3.0f; // Wrapping from negative to positive
            }
            shape = clamp (shape, 0.0f, 3.0f);
            if (c==0){shape_top = shape;}

            // Process Compress input
            float compress = params[COMPRESS_PARAM].getValue()*0.1f;
            if (inputs[COMPRESS_INPUT].isConnected()) {
                compress += (isCompressMonophonic ? compressMonoValue : inputs[COMPRESS_INPUT].getVoltage(c)) * 0.1f * params[COMPRESS_ATT_PARAM].getValue();
            }
            compress = clamp(compress, 0.0f, 1.0f);

            // Process Symmetry input
            float symmetry = params[SYMMETRY_PARAM].getValue();
            if (inputs[SYMMETRY_INPUT].isConnected()) {
                symmetry += (isSymmetryMonophonic ? symmetryMonoValue : inputs[SYMMETRY_INPUT].getVoltage(c)) * params[SYMMETRY_ATT_PARAM].getValue();
            }
            symmetry = clamp(symmetry, -5.0f, 5.0f);

            // Process Density inputs (normalized if one is disconnected)
            float densityLeft = params[DENSITY_PARAM1].getValue();
            float densityRight = params[DENSITY_PARAM2].getValue();

            if (inputs[DENSITY_INPUT1].isConnected() || inputs[DENSITY_INPUT2].isConnected()) {
                float densityInput1 = (isDensity1Monophonic ? densityMonoValue1 : inputs[DENSITY_INPUT1].getVoltage(c));
                float densityInput2 = (isDensity2Monophonic ? densityMonoValue2 : inputs[DENSITY_INPUT2].getVoltage(c));

                if (inputs[DENSITY_INPUT1].isConnected() && !inputs[DENSITY_INPUT2].isConnected()) {
                    densityInput2 = densityInput1; // Normalize Input 2 to Input 1
                } else if (!inputs[DENSITY_INPUT1].isConnected() && inputs[DENSITY_INPUT2].isConnected()) {
                    densityInput1 = densityInput2; // Normalize Input 1 to Input 2
                }

                densityLeft += densityInput1 * params[DENSITY_ATT_PARAM].getValue();
                densityRight += densityInput2 * params[DENSITY_ATT_PARAM].getValue();
            }
            densityLeft = clamp (densityLeft, 1.0f, 30.0f);
            densityRight = clamp (densityRight, 1.0f, 30.0f);
            
            if (inputs[AUDIO_L_INPUT].isConnected() && inputs[AUDIO_R_INPUT].isConnected()) {
                // Both L and R are connected, use them directly
                inputL[c] = inputs[AUDIO_L_INPUT].getVoltage(c);
                inputR[c] = inputs[AUDIO_R_INPUT].getVoltage(c);
            }
            else if (inputs[AUDIO_L_INPUT].isConnected() && !inputs[AUDIO_R_INPUT].isConnected()) {
                // Only L is connected, map L to both L and R
                inputL[c] = inputs[AUDIO_L_INPUT].getVoltage(c);
                inputR[c] = inputs[AUDIO_L_INPUT].getVoltage(c);
            }
            else if (!inputs[AUDIO_L_INPUT].isConnected() && inputs[AUDIO_R_INPUT].isConnected()) {
                // Only R is connected, map R to both L and R
                inputL[c] = inputs[AUDIO_R_INPUT].getVoltage(c);
                inputR[c] = inputs[AUDIO_R_INPUT].getVoltage(c);
            }
            else {
                // Neither L nor R is connected, default to 0V for both
                inputL[c] = 0.0f;
                inputR[c] = 0.0f;
            }
            
            inputL[c] = clamp (inputL[c], -10.f, 10.f);
            inputR[c] = clamp (inputR[c], -10.f, 10.f);
            
            if (c==0){zero_tracking = inputL[0];} //for centering the scope signal

            // Peak envelope, always tracked so that turning compression up
            // starts from the real level rather than from silence. The floor
            // caps the compression gain at 5V / floor (54 dB): low enough that
            // quiet sources such as Glass are brought up to full fold depth,
            // and the gain is divided back out afterwards anyway.
            envPeakL[c] = fmax(envPeakL[c] * decayRate, fabs(inputL[c]));
            envPeakR[c] = fmax(envPeakR[c] * decayRate, fabs(inputR[c]));
            filteredEnvelopeL[c] = fmax(alpha * envPeakL[c] + (1 - alpha) * filteredEnvelopeL[c], COMPRESS_ENV_FLOOR);
            filteredEnvelopeR[c] = fmax(alpha * envPeakR[c] + (1 - alpha) * filteredEnvelopeR[c], COMPRESS_ENV_FLOOR);

            // Compression: crossfade from unity gain to the gain that brings
            // the envelope to 5V. The same gain is divided back out after
            // folding, so compression changes how hard the folder is hit
            // without changing the output level. At compress = 0 it is 1.
            const float compGainL = compress * 5.0f / filteredEnvelopeL[c] + (1.f - compress);
            const float compGainR = compress * 5.0f / filteredEnvelopeR[c] + (1.f - compress);
            inputL[c] *= compGainL;
            inputR[c] *= compGainR;

            // Apply Symmetry
            inputL[c] += symmetry;
            inputR[c] += symmetry;

            // Apply Density
            inputL[c] *= densityLeft;
            inputR[c] *= densityRight;

            inputL[c] = clamp (inputL[c], -200.f, 200.f);
            inputR[c] = clamp (inputR[c], -200.f, 200.f);

            // Apply ADAA wavefolding
            outputL[c] = folderL[c].process(inputL[c]*0.2f, shape, isSupersamplingEnabled) * 5.0f;
            outputR[c] = folderR[c].process(inputR[c]*0.2f, shape, isSupersamplingEnabled) * 5.0f;

            // Symmetry: the bias alone folds to a static offset, which is
            // what the output carries at silence. Remove that (rather than
            // the bias itself, which the folder does not pass through).
            outputL[c] -= TatamiFolder::shapeValue(clamp(symmetry * densityLeft,  -200.f, 200.f) * 0.2f, shape) * 5.0f;
            outputR[c] -= TatamiFolder::shapeValue(clamp(symmetry * densityRight, -200.f, 200.f) * 0.2f, shape) * 5.0f;

            // Undo compression after wavefolding:
            outputL[c] /= compGainL;
            outputR[c] /= compGainR;

            if (applyFilters){
                outputL[c] = hpfL[c].process(outputL[c]);
                outputR[c] = hpfR[c].process(outputR[c]);
            }

            // Non-finite recovery. The clamps below turn a NaN into +10V, which
            // hides it from the port but leaves it in the ADAA memory, the HPF
            // delay lines, the oversampling filters and the envelope follower --
            // the channel then sits at +10V for good. Check first, and rewind
            // the recursive state that produced it.
            if (!std::isfinite(outputL[c]) || !std::isfinite(outputR[c])) {
                outputL[c] = outputR[c] = 0.f;
                folderL[c].reset();       folderR[c].reset();
                hpfL[c].reset();          hpfR[c].reset();
                filteredEnvelopeL[c] = 0.f; filteredEnvelopeR[c] = 0.f;
                envPeakL[c] = 0.f;          envPeakR[c] = 0.f;
            }

            outputL[c] = clamp(outputL[c], -10.0f, 10.0f);
            outputR[c] = clamp(outputR[c], -10.0f, 10.0f);

            outputs[AUDIO_L_OUTPUT].setVoltage(outputL[c], c);
            outputs[AUDIO_R_OUTPUT].setVoltage(outputR[c], c);

        }//end channels


        //Wave display
        oscPhase += increment_factor;
        if (oscPhase >= 2.0f){ oscPhase =0.0f;}

        // Store the current sample into the circular buffer
        tempBufferPhase += increment_factor;
        if (tempBufferPhase >= 0.5f){ tempBufferPhase =0.0f;}
        
        tempBuffer[tempBufferIndex] = outputL[0];
        tempBufferIndex = static_cast<int>(2*tempBufferPhase * 512); // Wrap index

        if (oscPhase >=1.0f) {
            if (zero_tracking >=0 && prevOscVal <=0){
                oscPhase = 0.5f; // reset oscilloscope display at rising crossing point
                int waveBufferIndex = 0;
                // Copy the last 512 samples from the circular buffer to the first half of waveBuffers[0]
                for (int i = 0; i < 512; i++) {
                    int circularIndex = (tempBufferIndex + i) % 512; // Read from circular buffer
                    waveBuffers[0][waveBufferIndex++] = tempBuffer[circularIndex] * 0.5f;
                }
            }
        }
        prevOscVal = zero_tracking;
        if (oscPhase < 1.0f){
            int sampleIndex = static_cast<int>(oscPhase * 1024);
            if (sampleIndex < 0) sampleIndex = 0;
            else if (sampleIndex > 1023) sampleIndex = 1023;
            waveBuffers[0][sampleIndex] = outputL[0]*0.5f;
        }

        //Function display
        funcPhase += increment_factor;
        if (funcPhase >= 1.0f){ funcPhase =0.0f;}
        //Draw the wavefolding function
        float functionX = funcPhase*20.0f - 10.0f;
        float functionVal = TatamiFolder::shapeValue(functionX, shape_top);
        int funcsampleIndex = static_cast<int>(funcPhase * 1024);
        if (funcsampleIndex < 0) funcsampleIndex = 0;
        else if (funcsampleIndex > 1023) funcsampleIndex = 1023;
        waveBuffers[1][funcsampleIndex] = functionVal*5.0f;

    }

};

struct TatamiWidget : ModuleWidget {

    struct WaveDisplay : TransparentWidget {
        Tatami* module;
        float centerX, centerY;
        float heightScale;

        void draw(const DrawArgs& args) override {
            // Draw non-illuminating elements if any
        }

        void drawLayer(const DrawArgs& args, int layer) override {
            if (!module) return;

            if (layer == 1) {
                centerX = box.size.x / 2.0f;
                centerY = box.size.y / 2.0f;
                heightScale = centerY / 5; // Calculate based on current center Y

                drawWaveform(args, module->waveBuffers[1], nvgRGBAf(0.3, 0.3, 0.3, 0.8));
                drawWaveform(args, module->waveBuffers[0], nvgRGBAf(0, 0.7, 1, 0.9));
            }

            TransparentWidget::drawLayer(args, layer);
        }

        void drawWaveform(const DrawArgs& args, const CircularBuffer<float, 1024>& waveBuffer, NVGcolor color) {
            nvgBeginPath(args.vg);

            for (size_t i = 0; i < 1024; i++) {
                // Calculate x position based on the index
                float xPos = (float)i / 1023 * box.size.x;

                // Scale and center y position based on buffer value
                float yPos = centerY - waveBuffer[i] * heightScale;

                if (i == 0)
                    nvgMoveTo(args.vg, xPos, yPos);
                else
                    nvgLineTo(args.vg, xPos, yPos);
            }

            nvgStrokeColor(args.vg, color); // Set the color for the waveform
            nvgStrokeWidth(args.vg, 1.0);
            nvgStroke(args.vg);
        }
    };

    TatamiWidget(Tatami* module) {
        setModule(module);

        setPanel(createPanel(
            asset::plugin(pluginInstance, "res/Tatami.svg"),
            asset::plugin(pluginInstance, "res/Tatami-dark.svg")
        ));

        // Screws
        addChild(createWidget<ThemedScrew>(Vec(RACK_GRID_WIDTH, 0)));
        addChild(createWidget<ThemedScrew>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
        addChild(createWidget<ThemedScrew>(Vec(RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));
        addChild(createWidget<ThemedScrew>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));

        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(19.242, 69.353)), module, Tatami::SHAPE_INPUT));
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(27.918, 69.353)), module, Tatami::SHAPE_ATT_PARAM));
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(56.926, 69.353)), module, Tatami::SHAPE_PARAM));

        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(19.242, 84.386)), module, Tatami::COMPRESS_INPUT));     
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(27.918, 84.386)), module, Tatami::COMPRESS_ATT_PARAM));
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(56.926, 84.386)), module, Tatami::COMPRESS_PARAM));

        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(19.242,  99.62)), module, Tatami::SYMMETRY_INPUT));     
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(27.918,  99.62)), module, Tatami::SYMMETRY_ATT_PARAM));
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(56.926, 99.62)), module, Tatami::SYMMETRY_PARAM));
     
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(56.926, 114.25)), module, Tatami::DENSITY_PARAM1));
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(27.918, 114.25)), module, Tatami::DENSITY_ATT_PARAM));
        addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(68.752, 114.25)), module, Tatami::DENSITY_PARAM2));

        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(6.815, 114.252)), module, Tatami::DENSITY_INPUT1));
        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(19.242, 114.252)), module, Tatami::DENSITY_INPUT2));

        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(6.815, 57.326)), module, Tatami::AUDIO_L_INPUT));
        addInput(createInputCentered<ThemedPJ301MPort>(mm2px(Vec(6.815, 70.756)), module, Tatami::AUDIO_R_INPUT));

        addOutput(createOutputCentered<ThemedPJ301MPort>(mm2px(Vec(69.152, 57.326)), module, Tatami::AUDIO_L_OUTPUT));
        addOutput(createOutputCentered<ThemedPJ301MPort>(mm2px(Vec(69.152, 70.756)), module, Tatami::AUDIO_R_OUTPUT));

        // Create and add the WaveDisplay
        WaveDisplay* waveDisplay = createWidget<WaveDisplay>(mm2px(Vec(7.981, 12.961))); // Positioning
        waveDisplay->box.size = mm2px(Vec(29.939*2, 32.608)); // Size of the display widget
        waveDisplay->module = module;
        addChild(waveDisplay);
    }

    void appendContextMenu(Menu* menu) override {
        ModuleWidget::appendContextMenu(menu);

        Tatami* TatamiModule = dynamic_cast<Tatami*>(module);
        assert(TatamiModule); // Ensure the cast succeeds

        // Separator for visual grouping in the context menu
        menu->addChild(new MenuSeparator());

        // HPF menu item
        struct FilterMenuItem : MenuItem {
            Tatami* TatamiModule;
            void onAction(const event::Action& e) override {
                // Toggle the "Apply DC Blocking Filter" mode
                TatamiModule->applyFilters = !TatamiModule->applyFilters;
            }
            void step() override {
                // Update the display to show a checkmark when the mode is active
                rightText = TatamiModule->applyFilters ? "✔" : "";
                MenuItem::step();
            }
        };

        FilterMenuItem* filterItem = new FilterMenuItem();
        filterItem->text = "Apply DC Blocking Filter";
        filterItem->TatamiModule = TatamiModule;
        menu->addChild(filterItem);

        // Separator for visual grouping in the context menu
        menu->addChild(new MenuSeparator());

        // 2x oversampled folding menu item
        struct SupersamplingMenuItem : MenuItem {
            Tatami* TatamiModule;

            void onAction(const event::Action& e) override {
                // Toggle 2x oversampled folding
                TatamiModule->isSupersamplingEnabled = !TatamiModule->isSupersamplingEnabled;
            }

            void step() override {
                // Update the display to show a checkmark when the mode is active
                rightText = TatamiModule->isSupersamplingEnabled ? "✔" : "";
                MenuItem::step();
            }
        };

        SupersamplingMenuItem* supersamplingItem = new SupersamplingMenuItem();
        supersamplingItem->text = "2x Oversampled Folding";
        supersamplingItem->TatamiModule = TatamiModule;
        menu->addChild(supersamplingItem);
    }
};

Model* modelTatami = createModel<Tatami, TatamiWidget>("Tatami");