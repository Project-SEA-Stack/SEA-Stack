/*********************************************************************
 * @file  test_excitation_phase_convention.cpp
 * @brief Long-wave test of the BEM excitation phase convention.
 *
 *   - Synthetic transfer functions: exp(+i*omega*t) phases are accepted,
 *     their conjugate is flagged, unrelated phases are inconclusive.
 *   - Every BEM file shipped with the demos is exp(+i*omega*t).
 *   - HydroModelBuilder::Build() accepts the shipped data.
 *
 * With arguments "<file.h5> <num_bodies>" the program instead expects a
 * conjugated file: the assessment flags it, Build() throws by default and
 * builds when the check is set to warn or off, and a still-water model builds.
 * test_excitation_phase_check.py makes such a file and runs this mode.
 *********************************************************************/
#include <seastack/hydro/excitation_phase_convention.h>
#include <seastack/hydro/hydro_model_builder.h>
#include <seastack/hydro/waves/component_sampler.h>
#include <seastack/hydro/waves/linear_directional_wave_field.h>
#include <seastack/hydro_io/h5_reader.h>

#include "test_macros.h"

#include <cmath>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifndef SEASTACK_SOURCE_DIR
#error "SEASTACK_SOURCE_DIR must be set by CMake"
#endif

using seastack::hydro::AssessExcitationPhaseConvention;
using seastack::hydro::ExcitationPhaseCheck;
using seastack::hydro::ExcitationPhasesLookConjugated;
using seastack::hydro::ExcitationPhaseVerdict;
using seastack::hydro::HydroData;
using seastack::hydro::HydroModelBuilder;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;

HydroData Load(const std::string& path, int num_bodies) {
    return seastack::hydro_io::H5FileInfo(path, num_bodies).ReadH5Data();
}

/// Regular wave, T = 8 s, travelling along +x.
std::shared_ptr<seastack::hydro::WaveBase> RegularWave(int num_bodies) {
    seastack::hydro::SeaStateDefinition def;
    def.type = "regular";
    def.amplitude = 0.5;
    def.omega = 2.0 * kPi / 8.0;
    auto wave = std::make_shared<seastack::hydro::LinearDirectionalWaveField>(
        seastack::hydro::ComponentSampler::Build(def), def.depth);
    wave->SetNumBodies(num_bodies);
    return wave;
}

/// Build a linear model with excitation in a regular wave; returns the error text ("" on success).
std::string BuildError(const HydroData& data, int num_bodies, ExcitationPhaseCheck check, bool set_check) {
    try {
        HydroModelBuilder builder;
        builder.FromHydroData(data).WithWave(RegularWave(num_bodies)).EnableHydrostatics().EnableRadiation();
        builder.EnableExcitation();
        if (set_check) builder.WithExcitationPhaseCheck(check);
        (void)builder.Build();
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

/// Excitation of a long-wave body at `xy` in deep water: surge and sway follow
/// the particle acceleration, heave the elevation. `sign` = -1 conjugates.
struct Synthetic {
    Eigen::Tensor<double, 3> mag, phase;
    Eigen::VectorXd w, dirs;
};
Synthetic MakeSynthetic(const Eigen::Vector2d& xy, double sign, double phase_noise = 0.0) {
    Synthetic s;
    const int n_freq = 40, n_dir = 8;
    s.w = Eigen::VectorXd::LinSpaced(n_freq, 0.1, 3.0);
    s.dirs = Eigen::VectorXd::LinSpaced(n_dir, 0.0, 2.0 * kPi * (n_dir - 1) / n_dir);
    s.mag = Eigen::Tensor<double, 3>(6, n_dir, n_freq);
    s.phase = Eigen::Tensor<double, 3>(6, n_dir, n_freq);
    s.mag.setZero();
    s.phase.setZero();
    for (int d = 0; d < n_dir; ++d) {
        for (int i = 0; i < n_freq; ++i) {
            const double k = s.w[i] * s.w[i] / kG;
            const double shift = -k * (xy.x() * std::cos(s.dirs[d]) + xy.y() * std::sin(s.dirs[d]));
            const double noise = phase_noise * std::sin(12.9898 * (d + 1) + 78.233 * (i + 1));
            // Horizontal force amplitude along the wave: i * k * exp(shift); components on x and y.
            const double c = std::cos(s.dirs[d]), sn = std::sin(s.dirs[d]);
            const double along_phase = sign * (0.5 * kPi + shift + noise);
            s.mag(0, d, i) = k * std::abs(c);
            s.phase(0, d, i) = along_phase + (c < 0.0 ? kPi : 0.0);
            s.mag(1, d, i) = k * std::abs(sn);
            s.phase(1, d, i) = along_phase + (sn < 0.0 ? kPi : 0.0);
            s.mag(2, d, i) = 1.0;
            s.phase(2, d, i) = sign * shift;
        }
    }
    return s;
}

}  // namespace

int main(int argc, char** argv) {
    TestResults test_results;

    // Mode 2: a file that must be flagged as conjugated.
    if (argc >= 3) {
        const std::string path = argv[1];
        const int num_bodies = std::atoi(argv[2]);
        const HydroData data = Load(path, num_bodies);
        const auto assessments = AssessExcitationPhaseConvention(data);
        TEST_ASSERT(static_cast<int>(assessments.size()) == num_bodies, "conjugated file: one assessment per body");
        for (const auto& a : assessments) {
            TEST_ASSERT(a.verdict == ExcitationPhaseVerdict::kConjugated, "conjugated file: body flagged");
            TEST_ASSERT(a.score_conjugated > 0.85 && a.score_expected < 0.5, "conjugated file: scores are decisive");
        }
        TEST_ASSERT(ExcitationPhasesLookConjugated(assessments), "conjugated file: file-level verdict");

        const std::string error = BuildError(data, num_bodies, ExcitationPhaseCheck::kError, false);
        TEST_ASSERT(!error.empty(), "conjugated file: Build() throws by default");
        TEST_ASSERT(error.find("look conjugated") != std::string::npos, "error says the phases look conjugated");
        TEST_ASSERT(error.find(path) != std::string::npos, "error names the file");
        TEST_ASSERT(error.find("fix_capytaine_excitation_phase.py") != std::string::npos, "error names the fix script");
        TEST_ASSERT(error.find("phase_convention_check") != std::string::npos, "error names the override");
        TEST_ASSERT(BuildError(data, num_bodies, ExcitationPhaseCheck::kWarn, true).empty(),
                    "conjugated file: builds with the check set to warn");
        TEST_ASSERT(BuildError(data, num_bodies, ExcitationPhaseCheck::kOff, true).empty(),
                    "conjugated file: builds with the check off");
        bool still_water_ok = true;
        try {
            HydroModelBuilder builder;
            builder.FromHydroData(data).EnableHydrostatics().EnableRadiation();
            (void)builder.Build();
        } catch (const std::exception&) {
            still_water_ok = false;
        }
        TEST_ASSERT(still_water_ok, "conjugated file: a model without excitation still builds");
        test_results.Summary();
        return test_results.failed > 0 ? 1 : 0;
    }

    // Synthetic data: accepted, flagged when conjugated, at the origin and off it.
    for (const Eigen::Vector2d& xy : {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(13.3, 0.0), Eigen::Vector2d(-8.0, 3.5),
                                      Eigen::Vector2d(160.0, -40.0)}) {
        const std::string tag = " (body at " + std::to_string(xy.x()) + ", " + std::to_string(xy.y()) + ")";
        for (const double noise : {0.0, 0.3}) {
            const Synthetic good = MakeSynthetic(xy, +1.0, noise);
            const auto a = AssessExcitationPhaseConvention(good.mag, good.phase, good.w, good.dirs, xy, 2.0, 0.0, kG);
            TEST_ASSERT(a.verdict == ExcitationPhaseVerdict::kConsistent, "synthetic exp(+iwt) accepted" + tag);
            TEST_ASSERT(a.score_expected > 0.9 && a.samples > 0, "synthetic exp(+iwt) score near 1" + tag);
            const Synthetic bad = MakeSynthetic(xy, -1.0, noise);
            const auto b = AssessExcitationPhaseConvention(bad.mag, bad.phase, bad.w, bad.dirs, xy, 2.0, 0.0, kG);
            TEST_ASSERT(b.verdict == ExcitationPhaseVerdict::kConjugated, "synthetic conjugate flagged" + tag);
            TEST_NEAR(b.score_conjugated, a.score_expected, 1e-12, "conjugation swaps the two scores" + tag);
        }
    }
    {
        // Finite depth changes the wavenumber, and so the phase of an off-origin body.
        const Eigen::Vector2d xy(40.0, 0.0);
        Synthetic deep = MakeSynthetic(xy, +1.0);
        const auto shallow = AssessExcitationPhaseConvention(deep.mag, deep.phase, deep.w, deep.dirs, xy, 2.0, 5.0, kG);
        const auto as_deep = AssessExcitationPhaseConvention(deep.mag, deep.phase, deep.w, deep.dirs, xy, 2.0, -1.0, kG);
        TEST_ASSERT(as_deep.verdict == ExcitationPhaseVerdict::kConsistent, "non-positive depth means deep water");
        TEST_ASSERT(shallow.score_expected < as_deep.score_expected, "water depth enters through the wavenumber");

        // Phases unrelated to either convention, and empty or mismatched data: no verdict.
        Synthetic junk = MakeSynthetic(Eigen::Vector2d::Zero(), +1.0);
        for (int d = 0; d < junk.phase.dimension(1); ++d) {
            for (int i = 0; i < junk.phase.dimension(2); ++i) {
                junk.phase(0, d, i) = 0.0;  // surge in phase with the elevation: neither +90 nor -90 deg
                junk.phase(1, d, i) = 0.0;
            }
        }
        const auto j = AssessExcitationPhaseConvention(junk.mag, junk.phase, junk.w, junk.dirs, Eigen::Vector2d::Zero(),
                                                       2.0, 0.0, kG);
        TEST_ASSERT(j.verdict == ExcitationPhaseVerdict::kInconclusive, "unrelated phases are inconclusive");
        Synthetic zero = MakeSynthetic(Eigen::Vector2d::Zero(), -1.0);
        zero.mag.setZero();
        const auto z = AssessExcitationPhaseConvention(zero.mag, zero.phase, zero.w, zero.dirs, Eigen::Vector2d::Zero(),
                                                       2.0, 0.0, kG);
        TEST_ASSERT(z.verdict == ExcitationPhaseVerdict::kInconclusive && z.samples == 0, "zero excitation: no verdict");
        const auto e = AssessExcitationPhaseConvention(zero.mag, zero.phase, Eigen::VectorXd(), zero.dirs,
                                                       Eigen::Vector2d::Zero(), 2.0, 0.0, kG);
        TEST_ASSERT(e.verdict == ExcitationPhaseVerdict::kInconclusive, "mismatched sizes: no verdict");
        TEST_ASSERT(!ExcitationPhasesLookConjugated({j, z}), "inconclusive bodies do not fail a file");
        TEST_ASSERT(!ExcitationPhasesLookConjugated({}), "no bodies: not conjugated");
    }

    // Every BEM file shipped with the demos uses exp(+i*omega*t).
    const std::string demos = std::string(SEASTACK_SOURCE_DIR) + "/data/demos/run_seastack/";
    const std::vector<std::pair<std::string, int>> files = {
        {"5sa/assets/hydroData/5sa.h5", 5},
        {"5sa/assets/hydroData/5sa_directional.h5", 5},
        {"crane/assets/hydroData/crane_vessel.h5", 1},
        {"f3of/assets/hydroData/f3of.h5", 3},
        {"iea_sphere/assets/hydroData/sphere.h5", 1},
        {"oswec/assets/hydroData/oswec.h5", 2},
        {"rm3/assets/hydroData/rm3.h5", 2},
        {"trimaran/assets/hydroData/trimaran.h5", 3},
        {"wigley/assets/hydroData/wigley_directional.h5", 1},
    };
    for (const auto& [file, num_bodies] : files) {
        const HydroData data = Load(demos + file, num_bodies);
        const auto assessments = AssessExcitationPhaseConvention(data);
        TEST_ASSERT(static_cast<int>(assessments.size()) == num_bodies, file + ": one assessment per body");
        for (size_t b = 0; b < assessments.size(); ++b) {
            const auto& a = assessments[b];
            const std::string tag = file + " body " + std::to_string(b + 1);
            TEST_ASSERT(a.verdict == ExcitationPhaseVerdict::kConsistent, tag + ": exp(+iwt)");
            TEST_ASSERT(a.score_expected > 0.85 && a.score_expected - a.score_conjugated > 0.5,
                        tag + ": score " + std::to_string(a.score_expected) + " vs " +
                            std::to_string(a.score_conjugated));
        }
        TEST_ASSERT(!ExcitationPhasesLookConjugated(assessments), file + ": not conjugated");
    }
    {
        const HydroData rm3 = Load(demos + "rm3/assets/hydroData/rm3.h5", 2);
        TEST_ASSERT(BuildError(rm3, 2, ExcitationPhaseCheck::kError, false).empty(), "RM3 builds with the default check");
        const std::string text =
            seastack::hydro::DescribeExcitationPhaseAssessment(rm3, AssessExcitationPhaseConvention(rm3));
        TEST_ASSERT(text.find("body 1: exp(+iwt)") != std::string::npos &&
                        text.find("body 2: exp(+iwt)") != std::string::npos,
                    "description names each body and its verdict");
        TEST_ASSERT(rm3.GetSimulationInfo().h5_file_name == demos + "rm3/assets/hydroData/rm3.h5",
                    "the reader records the source file");
    }

    test_results.Summary();
    return test_results.failed > 0 ? 1 : 0;
}
