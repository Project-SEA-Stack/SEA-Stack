#include <seastack/external/external_force_model.h>
#include <seastack/external/ipc_external_force_model.h>
#include <seastack/external/protocol.h>

#include "test_macros.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

namespace {

std::string FindMockModulePath(const char* argv0) {
    namespace fs = std::filesystem;
    fs::path self = fs::absolute(fs::path(argv0)).parent_path();
#ifdef _WIN32
    const fs::path candidate = self / "mock_external_module.exe";
#else
    const fs::path candidate = self / "mock_external_module";
#endif
    if (fs::exists(candidate)) {
        return candidate.string();
    }
    const fs::path alt = self / "mock_external_module";
    if (fs::exists(alt)) {
        return alt.string();
    }
    return candidate.string();
}

}  // namespace

int main(int argc, char** argv) {
    TestResults test_results;
    (void)argc;

    // --- Protocol helpers ---
    {
        seastack::external::ExternalInit init;
        init.kind = "pto";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        init.config_json = "{\"damping\":50}";
        const std::string req =
            seastack::external::protocol::MakeInitializeRequest(init);
        TEST_ASSERT(req.find("\"op\":\"initialize\"") != std::string::npos,
                    "initialize request contains op");
        TEST_ASSERT(req.find("\"protocol\":1") != std::string::npos,
                    "initialize request contains protocol version");
        TEST_ASSERT(req.find("\"damping\":50") != std::string::npos,
                    "initialize request embeds config JSON");
    }

    {
        const std::string req =
            seastack::external::protocol::MakeEvaluateRequest(
                1.5, 0.01, {0.1, -2.0});
        TEST_ASSERT(req.find("\"op\":\"evaluate\"") != std::string::npos,
                    "evaluate request contains op");
        std::vector<double> in;
        size_t end = 0;
        const size_t arr = req.find('[');
        TEST_ASSERT(
            seastack::external::protocol::DecodeDoubleArray(req, arr, in, end),
            "decode in array");
        TEST_ASSERT(in.size() == 2, "in array size");
        TEST_NEAR(in[0], 0.1, 1e-12, "in[0]");
        TEST_NEAR(in[1], -2.0, 1e-12, "in[1]");
    }

    {
        std::string status;
        std::string message;
        TEST_ASSERT(seastack::external::protocol::ParseStatusReply(
                        "{\"status\":\"ok\",\"out\":[-100]}", status, message),
                    "parse ok status");
        TEST_ASSERT(status == "ok", "status is ok");
        std::vector<double> out;
        TEST_ASSERT(seastack::external::protocol::ParseEvaluateReply(
                        "{\"status\":\"ok\",\"out\":[-100]}", out),
                    "parse out");
        TEST_ASSERT(out.size() == 1, "out size");
        TEST_NEAR(out[0], -100.0, 1e-12, "out[0]");
    }

    // Controller handshake fields and reply extras.
    {
        namespace wire = seastack::external::protocol;
        std::vector<double> out;
        TEST_ASSERT(wire::ParseEvaluateReply(R"({"out":[-50]})", out) && out == std::vector<double>{-50},
                    "scalar damper force is encoded as a single-element array");
        TEST_ASSERT(!wire::ParseEvaluateReply(R"({"out":-50})", out), "bare scalar output is invalid");
        const std::vector<double> pair{-50, 10};
        TEST_ASSERT(wire::ParseEvaluateReply(R"({"out":[-50,10]})", out) && out == pair, "two-output reply");
        TEST_ASSERT(wire::VersionReplyError(R"({"status":"ok","extra":{"protocol":9}})").empty(), "legacy initialize reply");
        TEST_ASSERT(wire::VersionReplyError(R"({"protocol":1})").empty(), "explicit v1");
        for (const std::string token : {"1.5", "+1", "01", "\"1\"", "null", "true", "{}", ""}) {
            TEST_ASSERT(wire::VersionReplyError("{\"protocol\":" + token + "}").find("Malformed") == 0,
                        "malformed protocol: " + token);
        }
        TEST_ASSERT(wire::VersionReplyError(R"({"protocol":2})").find("version 2") != std::string::npos,
                    "unsupported integer version identified");
        TEST_ASSERT(wire::VersionReplyError(R"({"protocol":1,"protocol":1})").find("Duplicate") == 0,
                    "duplicate protocol field");
    }

    // Only top-level reply members count. A nested "status" or "out" (for
    // example in diagnostics) must not turn an error reply into a force.
    {
        namespace wire = seastack::external::protocol;
        std::string status;
        std::string message;
        std::vector<double> out;
        const std::string nested_ok =
            R"({"diag":{"status":"ok","out":[5]},"status":"error","message":"solver failed"})";
        TEST_ASSERT(wire::ParseStatusReply(nested_ok, status, message) && status == "error" &&
                        message == "solver failed",
                    "top-level error status wins over a nested ok");
        TEST_ASSERT(!wire::ParseEvaluateReply(nested_ok, out), "nested out is not an output");
        TEST_ASSERT(!wire::ParseStatusReply(R"({"diag":{"status":"ok"}})", status, message),
                    "nested status only: malformed");
        TEST_ASSERT(!wire::ParseEvaluateReply(R"({"status":"ok","diag":{"out":[5]}})", out),
                    "nested out only: missing out");
        TEST_ASSERT(!wire::ParseEvaluateReply(R"({"status":"ok","note":"\"out\":[5]"})", out),
                    "out inside a string is not an output");
        TEST_ASSERT(!wire::ParseStatusReply(R"({"status":"ok","status":"error"})", status, message),
                    "repeated status: malformed");
        TEST_ASSERT(!wire::ParseEvaluateReply(R"({"status":"ok","out":[1],"out":[2]})", out),
                    "repeated out: malformed");
        TEST_ASSERT(!wire::ParseEvaluateReply(R"({"status":"ok","out":[1])", out), "unterminated reply");
        TEST_ASSERT(!wire::ParseStatusReply(R"(["status","ok"])", status, message), "array reply");
        TEST_ASSERT(wire::ParseEvaluateReply(R"({ "status" : "ok" , "diag" : {"a":[1,{"b":"}"}]} , "out" : [2.5] })",
                                             out) &&
                        out == std::vector<double>{2.5},
                    "top-level out after nested diagnostics");
    }
    {
        seastack::external::ExternalInit init;
        init.kind = "controller";
        init.n_inputs = 1;
        init.n_outputs = 1;
        init.in_names = {"tsda.rope.length"};
        init.out_names = {"tsda.rope.rest_length"};
        const std::string req =
            seastack::external::protocol::MakeInitializeRequest(init);
        TEST_ASSERT(req.find("\"out_names\":[\"tsda.rope.rest_length\"]") !=
                        std::string::npos,
                    "initialize request carries out_names");

        // Python json.dumps writes NaN for a held channel.
        const std::string reply =
            "{\"status\":\"ok\",\"out\":[NaN, 2.5],\"log\":[\"a\\nb\", \"t=1\"]}";
        std::vector<double> out;
        TEST_ASSERT(seastack::external::protocol::ParseEvaluateReply(reply, out),
                    "parse out with NaN");
        TEST_ASSERT(out.size() == 2 && std::isnan(out[0]) && out[1] == 2.5,
                    "NaN and number decoded");
        std::vector<std::string> log;
        TEST_ASSERT(seastack::external::protocol::ExtractStringArrayField(
                        reply, "log", log),
                    "parse log array");
        TEST_ASSERT(log.size() == 2 && log[0] == "a\nb" && log[1] == "t=1",
                    "log lines decoded");
        TEST_ASSERT(!seastack::external::protocol::ExtractStringArrayField(
                        "{\"status\":\"ok\",\"out\":[1]}", "log", log) &&
                        log.empty(),
                    "absent log array");
    }

    // Error messages keep their escapes (multi-line Python tracebacks).
    {
        std::string status;
        std::string message;
        TEST_ASSERT(seastack::external::protocol::ParseStatusReply(
                        "{\"status\":\"error\",\"message\":"
                        "\"line 1\\n\\tline \\\"2\\\" C:\\\\x \\u00b0 \\ud83d\\ude00\"}",
                        status, message),
                    "parse error status with escapes");
        TEST_ASSERT(status == "error", "status is error");
        TEST_ASSERT(message == "line 1\n\tline \"2\" C:\\x \xC2\xB0 \xF0\x9F\x98\x80",
                    "escapes decoded (\\n, \\t, \\\", \\\\, \\u00b0, surrogate pair)");
    }

    // --- Full IPC round-trip with spawned mock module ---
    {
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--check-arguments", "", "path with spaces\\", "a\"b"};
        opts.timeout_ms = 15000;

        seastack::external::IpcExternalForceModel ipc(opts);
        seastack::external::ExternalInit init;
        init.kind = "pto";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        init.config_json = "{\"damping\":50}";

        const auto meta = ipc.Initialize(init);
        TEST_ASSERT(meta.name == "MockDamper", "mock name");
        TEST_ASSERT(meta.version == "1.0", "mock version");

        std::vector<double> out;
        ipc.Evaluate(0.0, {0.0, 2.0}, out);
        TEST_ASSERT(out.size() == 1, "ipc out size");
        TEST_NEAR(out[0], -100.0, 1e-9, "F = -c*v");

        ipc.Evaluate(0.01, {0.1, -1.0}, out);
        TEST_NEAR(out[0], 50.0, 1e-9, "F = -c*(-1)");

        // A localhost round trip must not wait out the Linux delayed-ACK
        // timer (~40 ms when Nagle is left on). 40 calls at that stall
        // would be well over a second.
        constexpr int kRoundTrips = 40;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < kRoundTrips; ++i) {
            ipc.Evaluate(0.02 + 0.01 * i, {0.0, 1.0}, out);
        }
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count();
        TEST_ASSERT(ms / kRoundTrips < 5.0,
                    "mean IPC round trip under 5 ms (got " + std::to_string(ms / kRoundTrips) +
                        " ms)");

        ipc.Reset();
        ipc.Commit();
        ipc.Rollback();
        ipc.Shutdown();
        TEST_ASSERT(true, "shutdown completed");
    }

    // Once a round trip fails, even a call at a later time must not return a force.
    for (const std::string mode : {"disconnect", "slow", "nonfinite"}) {
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--mode", mode};
        opts.timeout_ms = 1000;
        seastack::external::IpcExternalForceModel ipc(opts);
        seastack::external::ExternalInit init;
        init.kind = "pto";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        ipc.Initialize(init);
        std::vector<double> out{50};
        for (double t : {0.01, 0.02}) {
            bool threw = false;
            try {
                ipc.Evaluate(t, {0, 1}, out);
            } catch (const std::runtime_error&) {
                threw = true;
            }
            TEST_ASSERT(threw && out.empty(), mode + " cannot return a cached reply");
        }
    }

    // --- Error path: module not connecting ---
    {
        bool threw = false;
        try {
            seastack::external::IpcExternalForceOptions opts;
            opts.timeout_ms = 200;
            seastack::external::IpcExternalForceModel ipc(opts);
            seastack::external::ExternalInit init;
            init.kind = "pto";
            init.n_inputs = 2;
            init.n_outputs = 1;
            init.dt = 0.01;
            ipc.Initialize(init);
        } catch (const std::exception&) {
            threw = true;
        }
        TEST_ASSERT(threw, "timeout when no module connects");
    }

    test_results.Summary();
    return test_results.failed > 0 ? 1 : 0;
}
