#pragma once

// A deposition-only texture: no geometry, speed, or nozzle envelope is changed
// here. The caller must certify path geometry and the peak material flow.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace Slic3r::TopFlowTexture {

constexpr double MaxAmplitude = .15;
constexpr double QuantizationMargin = .005;
constexpr unsigned SamplesPerWave = 8;
constexpr unsigned MaxWaves = 512;

struct Settings {
    double amplitude = 0.; // Fraction of nominal extrusion, not mm of Z.
    double wavelength = 2.; // Requested distance between texture peaks, mm.
    double bead = .4;      // max(actual bead width, active nozzle diameter).

    double effective_amplitude() const {
        return std::isfinite(amplitude) ? std::clamp(amplitude, 0., MaxAmplitude) : 0.;
    }
    double effective_wavelength() const {
        if (!std::isfinite(bead) || bead <= 0. || !std::isfinite(wavelength) || wavelength <= 0.)
            return 0.;
        return std::max(std::clamp(wavelength, 1., 8.), 4.*bead);
    }
    bool eligible(double length) const {
        const double wave = effective_wavelength();
        return effective_amplitude() > 0. && wave > 0. && std::isfinite(length) && length >= wave;
    }
    double peak_factor() const { return 1. + effective_amplitude() + QuantizationMargin; }
};

inline uint32_t mix(uint32_t x)
{
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}

inline uint32_t segment_seed(uint32_t layer, int64_t x, int64_t y, int64_t x2, int64_t y2)
{
    // Unsigned arithmetic is defined on all platforms; no process RNG.
    uint32_t h = mix(layer + 0x9e3779b9u);
    for (int64_t n : {x,y,x2,y2}) h = mix(h ^ uint32_t(n));
    return h;
}

struct Segment {
    double fraction; // Existing path parameter; endpoint exactly 1.
    double extrusion; // Quantized incremental E, strictly positive.
};

// LengthBetween measures the actual output path between two fractions (e.g.
// quantized XYZ for a future certified curved trajectory). QuantizeE MUST be
// the same incremental E quantizer the writer uses. A failed plan is empty:
// the original unsplit extrusion remains unchanged. This routine makes no
// claim about nozzle clearance or printed bead height on a nonplanar path.
template<class LengthBetween, class QuantizeE>
std::vector<Segment> plan(const Settings &settings, double length, double baseline_e,
                          uint32_t seed, LengthBetween length_between, QuantizeE quantize_e)
{
    if (!settings.eligible(length) || !std::isfinite(baseline_e) || baseline_e <= 0.)
        return {};
    const double amplitude = settings.effective_amplitude();
    const double wave = settings.effective_wavelength();
    const unsigned waves = unsigned(std::clamp(std::floor(length / wave), 1., double(MaxWaves)));
    const unsigned count = waves * SamplesPerWave;
    const double nominal_density = baseline_e / length;
    const double total_e = quantize_e(baseline_e);
    if (!std::isfinite(total_e) || total_e <= 0.) return {};

    struct Sample { double ds, shape; };
    std::vector<Sample> samples;
    samples.reserve(count);
    double sum = 0., weighted = 0.;
    // Eight midpoint samples of a sinusoid. Each full cycle has zero mean.
    // Seed varies sign and strength between cycles, without sharp amplitude
    // spikes or cumulative over-extrusion.
    constexpr double sin8[SamplesPerWave] = {
        .38268343236509, .92387953251129, .92387953251129, .38268343236509,
        -.38268343236509, -.92387953251129, -.92387953251129, -.38268343236509
    };
    for (unsigned i=0; i<count; ++i) {
        const double a = double(i)/count, b = double(i+1)/count;
        const double ds = length_between(a,b);
        if (!std::isfinite(ds) || ds < .45*settings.bead)
            return {};
        const uint32_t r = mix(seed + i/SamplesPerWave*0x9e3779b9u);
        const double gain = (.65+.35*double((r>>1)&255u)/255.) * ((r&1u)?-1.:1.);
        const double shape = gain*sin8[i%SamplesPerWave];
        samples.push_back({ds,shape});
        sum += ds;
        weighted += ds*shape;
    }
    if (!std::isfinite(sum) || sum <= 0.) return {};
    // Correct for quantized geometry and asymmetric lengths: weighted mean
    // exactly zero, then bound its maximum absolute deviation.
    const double mean = weighted/sum;
    double peak = 1.;
    for (auto &s : samples) { s.shape -= mean; peak = std::max(peak,std::abs(s.shape)); }
    std::vector<Segment> result;
    result.reserve(count);
    double wanted = 0., sent = 0.;
    for (unsigned i=0; i<count; ++i) {
        const auto &s=samples[i];
        wanted += total_e*s.ds/sum * (1.+amplitude*s.shape/peak);
        // Quantize cumulative extrusion; differences telescope to the exact
        // unsplit increment. Works identically in relative and absolute E.
        const double next = i+1==count ? total_e : quantize_e(wanted);
        const double delta = quantize_e(next-sent);
        const double ratio = delta/(nominal_density*s.ds);
        if (!std::isfinite(delta) || delta <= 0. ||
            ratio < 1.-amplitude-QuantizationMargin || ratio > settings.peak_factor())
            return {};
        result.push_back({double(i+1)/count,delta});
        sent += delta;
    }
    if (std::abs(sent-total_e) > std::max(1e-10,total_e*1e-10)) return {};
    return result;
}
} // namespace Slic3r::TopFlowTexture
