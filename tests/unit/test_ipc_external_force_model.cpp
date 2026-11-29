#include <seastack/external/external_force_model.h>
#include <seastack/external/ipc_external_force_model.h>
#include <seastack/external/protocol.h>

#include "test_macros.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#ifndef _WIN32
#  include <cerrno>
#  include <signal.h>
#  include <unistd.h>
#endif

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

    // Complete message (P1): exactly one object; each value ends at a member
    // boundary; no repeated name. Values (P2): JSON number grammar; the
    // members the host acts on have the right type.
    {
        namespace wire = seastack::external::protocol;
        const std::vector<std::string> rejected = {
            R"({"status":"ok","out":[1]} x)",                         // text after the object
            R"({"status":"ok","out":[1]}{"status":"ok","out":[2]})",  // a second object
            R"({"status":"ok" x,"out":[1]})",                         // text after a string value
            R"({"status":"ok","out":[1] 2})",                         // text after an array value
            R"({"status":"ok","n_states":0 1,"out":[1]})",            // text after a number value
            R"({"status":"ok","out":[1],"note":"a" "b"})",
            R"({"status":"ok","out":[1],})",                          // trailing comma
            R"({"status":"ok",,"out":[1]})",
            R"({"status":"ok","out":[1],"note":1,"note":2})",         // repeated member, any name
            R"({"status":"ok","out":[0x10]})",                        // hex
            R"({"status":"ok","out":[+5]})",
            R"({"status":"ok","out":[.5]})",
            R"({"status":"ok","out":[5.]})",
            R"({"status":"ok","out":[1e]})",
            R"({"status":"ok","out":[01]})",
            R"({"status":"ok","out":[nan]})",                         // only NaN, Infinity, -Infinity
            R"({"status":"ok","out":[inf]})",
            R"({"status":"ok","out":[1e999]})",                       // outside the range of double
            R"({"status":"ok","out":[1,]})",
            R"({"status":"ok","out":[1,"2"]})",
            R"({"status":"ok","out":[[1]]})",
            R"({"status":"ok","out":[1],"note":0x10})",               // bad token in any member
            R"({"status":"ok","out":[1],"note":+5})",
            R"({"status":"ok","out":[1],"note":tru})",
            R"({"status":"ok","out":[0],"note":NaN})",                // non-JSON literal outside out
            R"({"status":"ok","out":[0],"note":-Infinity})",
            R"({"status":1,"out":[1]})",                              // wrong types
            R"({"status":"ok","out":"1"})",
            R"({"status":"ok","out":[1],"message":5})",
            R"({"status":"ok","out":[1],"log":"line"})",
            R"({"status":"ok","out":[1],"log":["a",1]})",
            R"({"status":"ok","out":[1],"n_states":1.5})",
            R"({"status":"ok","out":[1],"n_states":NaN})",
            R"({"status":"ok","out":[1],"protocol":NaN})",
            R"({"status":"ok","out":[1],"protocol":"1"})",
            R"({"status":"o\k","out":[1]})",                          // strings: invalid escape
            R"({"st\atus":"ok","out":[1]})",
            R"({"\status":"ok","out":[1]})",
            "{\"status\":\"ok\",\"out\":[1],\"message\":\"a\nb\"}",  // raw control character
            R"({"status":"ok","out":[1],"message":"\u +1f"})",       // \u needs four hex digits
            R"({"status":"ok","out":[1],"message":"\u0x1f"})",
            R"({"status":"ok","out":[1],"message":"\u12"})",
            R"({"status":"ok","out":[1])",                            // unterminated
            "",
        };
        for (const auto& reply : rejected) {
            std::string status;
            std::string message;
            std::vector<double> out;
            wire::Reply parsed;
            TEST_ASSERT(!wire::ParseReply(reply, parsed).empty(), "reply rejected: " + reply);
            TEST_ASSERT(!wire::ParseStatusReply(reply, status, message), "no status from: " + reply);
            TEST_ASSERT(!wire::ParseEvaluateReply(reply, out) && out.empty(), "no outputs from: " + reply);
        }
        wire::Reply parsed;
        TEST_ASSERT(wire::ParseReply(R"({"status":"ok","out":[1],"note":1,"note":2})", parsed).find("Duplicate") == 0,
                    "repeated member named in the diagnostic");

        const std::string accepted =
            " \t{ \"status\" : \"ok\" , \"out\" : [ -0, 0.5, -1.25e-3, 2E+2, 7e0 ] , \"protocol\" : 1 ,"
            " \"n_states\" : 2 , \"log\" : [ ] , \"diag\" : { \"t\" : NaN , \"a\" : [ true , null ] } ,"
            " \"x\" : false , \"y\" : null }\r\n";
        TEST_ASSERT(wire::ParseReply(accepted, parsed).empty() && parsed.has_status && parsed.status == "ok" &&
                        parsed.out == std::vector<double>({0.0, 0.5, -1.25e-3, 200.0, 7.0}) &&
                        parsed.protocol == 1 && parsed.meta.n_states == 2 && parsed.log.empty(),
                    "well-formed reply with whitespace, nested values and literals");
        TEST_ASSERT(wire::ParseReply(R"({"status":"ok","out":[NaN,Infinity,-Infinity]})", parsed).empty() &&
                        parsed.out.size() == 3 && std::isnan(parsed.out[0]) && std::isinf(parsed.out[1]) &&
                        parsed.out[2] < 0,
                    "non-finite literals are read for the controller hold value");
        TEST_ASSERT(wire::ParseReply(R"({"status":"ok","name":5,"version":[1]})", parsed).empty() &&
                        parsed.meta.name == "external" && parsed.meta.version == "0",
                    "informational name and version keep their defaults on a type mismatch");
        TEST_ASSERT(wire::ParseReply("{}", parsed).empty() && !parsed.has_status, "empty object has no status");
        std::string status;
        std::string message;
        TEST_ASSERT(!wire::ParseStatusReply("{}", status, message), "a reply needs a status");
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
    // "trailing" sends one malformed reply (two objects in a frame) over the socket.
    for (const std::string mode : {"disconnect", "slow", "nonfinite", "trailing"}) {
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

    // A shutdown reply that is not a valid "ok" is reported, not ignored.
    for (const std::string mode : {"shutdown-trailing", "shutdown-error"}) {
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--mode", mode};
        opts.timeout_ms = 5000;
        seastack::external::IpcExternalForceModel ipc(opts);
        seastack::external::ExternalInit init;
        init.kind = "pto";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        ipc.Initialize(init);
        std::string message;
        try {
            ipc.Shutdown();
        } catch (const std::runtime_error& e) {
            message = e.what();
        }
        TEST_ASSERT(message.find("shutdown:") == 0, mode + ": Shutdown reports the reply (" + message + ")");
        bool second_throws = false;
        try {
            ipc.Shutdown();
        } catch (...) {
            second_throws = true;
        }
        TEST_ASSERT(!second_throws, mode + ": a second Shutdown is a no-op");
    }

    // NaN in `out` is a hold value only in a controller's evaluate reply.
    {
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--mode", "init-nan-out"};
        opts.timeout_ms = 5000;
        seastack::external::IpcExternalForceModel ipc(opts);
        seastack::external::ExternalInit init;
        init.kind = "pto";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        std::string message;
        try {
            ipc.Initialize(init);
        } catch (const std::runtime_error& e) {
            message = e.what();
        }
        TEST_ASSERT(message.find("non-finite \"out\"") != std::string::npos,
                    "NaN in an initialize reply's out is rejected (" + message + ")");
    }

    // A controller's NaN is its hold value, not an error.
    {
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--mode", "nonfinite"};
        opts.timeout_ms = 5000;
        seastack::external::IpcExternalForceModel ipc(opts);
        seastack::external::ExternalInit init;
        init.kind = "controller";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        ipc.Initialize(init);
        std::vector<double> out;
        bool threw = false;
        try {
            ipc.Evaluate(0.01, {0, 1}, out);
        } catch (const std::runtime_error&) {
            threw = true;
        }
        TEST_ASSERT(!threw && out.size() == 1 && std::isnan(out[0]), "controller NaN output is the hold value");
        ipc.Shutdown();
    }

#ifndef _WIN32
    // POSIX shutdown: SIGTERM to the module's group, a bounded wait, then SIGKILL.
    {
        namespace fs = std::filesystem;
        const fs::path marker =
            fs::temp_directory_path() / ("seastack_mock_term_" + std::to_string(getpid()) + ".txt");
        fs::remove(marker);
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--mode", "term-file", "--marker", marker.string()};
        opts.timeout_ms = 5000;
        {
            seastack::external::IpcExternalForceModel ipc(opts);
            seastack::external::ExternalInit init;
            init.kind = "pto";
            init.n_inputs = 2;
            init.n_outputs = 1;
            init.dt = 0.01;
            ipc.Initialize(init);
            ipc.Shutdown();
        }
        TEST_ASSERT(fs::exists(marker), "a module's SIGTERM handler completes on a normal shutdown");
        fs::remove(marker);
    }
    {
        namespace fs = std::filesystem;
        const fs::path pid_file =
            fs::temp_directory_path() / ("seastack_mock_pid_" + std::to_string(getpid()) + ".txt");
        fs::remove(pid_file);
        seastack::external::IpcExternalForceOptions opts;
        opts.command = {FindMockModulePath(argv[0]), "--mode", "ignore-term", "--marker", pid_file.string()};
        opts.timeout_ms = 5000;
        seastack::external::IpcExternalForceModel ipc(opts);
        seastack::external::ExternalInit init;
        init.kind = "pto";
        init.n_inputs = 2;
        init.n_outputs = 1;
        init.dt = 0.01;
        ipc.Initialize(init);
        long pid = 0;
        std::ifstream(pid_file) >> pid;
        const auto t0 = std::chrono::steady_clock::now();
        ipc.Shutdown();
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        TEST_ASSERT(pid > 0, "mock module recorded its process ID");
        TEST_ASSERT(s < 3.0, "a module that ignores SIGTERM is killed within the bound (" + std::to_string(s) + " s)");
        TEST_ASSERT(pid > 0 && kill(static_cast<pid_t>(pid), 0) != 0 && errno == ESRCH,
                    "the module process no longer exists after Shutdown");
        fs::remove(pid_file);
    }
#endif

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
