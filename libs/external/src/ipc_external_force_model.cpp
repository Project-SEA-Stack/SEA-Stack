/*********************************************************************
 * @file  ipc_external_force_model.cpp
 * @brief Out-of-process transport for IExternalForceModel.
 *
 * Lifecycle (host = SEA-Stack, child = user script e.g. Python):
 *   1. Constructor: listen on 127.0.0.1:<ephemeral>, spawn child with
 *      `--seastack-port <N>` (Windows CreateProcess / POSIX fork+exec).
 *   2. Initialize(): accept TCP client, send `initialize` JSON, read meta.
 *   3. Evaluate() / Reset() / Commit() / Rollback(): one request/reply each
 *      (length-prefixed JSON; see protocol.h).
 *   4. Shutdown(): send `shutdown`, close sockets, terminate child.
 *
 * Time-step caching lives in ExternalPtoModel (caller), not here — every
 * Evaluate() is a real round-trip.
 *********************************************************************/

#include <seastack/external/ipc_external_force_model.h>
#include <seastack/external/protocol.h>

#include <chrono>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <stdexcept>

#ifdef _WIN32
#  include <seastack/core/internal/windows_argv.h>
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  pragma comment(lib, "ws2_32.lib")
using socket_t = SOCKET;
constexpr socket_t kInvalidSocket = INVALID_SOCKET;
#else
#  include <arpa/inet.h>
#  include <fcntl.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <poll.h>
#  include <signal.h>
#  include <sys/socket.h>
#  include <sys/types.h>
#  include <sys/wait.h>
#  include <unistd.h>
using socket_t = int;
constexpr socket_t kInvalidSocket = -1;
#endif

namespace seastack {
namespace external {
namespace {

/// One-time Winsock startup on Windows; no-op elsewhere.
class WinsockInit {
  public:
#ifdef _WIN32
    WinsockInit() {
        WSADATA wsa;
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
            throw std::runtime_error("WSAStartup failed");
        }
    }
    ~WinsockInit() { WSACleanup(); }
#else
    WinsockInit() = default;
#endif
};

/// Ensure sockets are usable (idempotent process-wide init).
WinsockInit& EnsureSockets() {
    static WinsockInit init;
    return init;
}

/// Close a socket handle; safe to call with an invalid socket.
void CloseSocket(socket_t s) {
    if (s == kInvalidSocket) {
        return;
    }
#ifdef _WIN32
    closesocket(s);
#else
    close(s);
#endif
}

/// This socket carries one request and one reply per step. Nagle holds a
/// second small write until the first is acknowledged, and a HZ=1000 Linux
/// kernel delays that ACK by 40 ms. Disable it on every connected socket.
void DisableNagle(socket_t s) {
    const int one = 1;
#ifdef _WIN32
    const int rc = setsockopt(s, IPPROTO_TCP, TCP_NODELAY,
                              reinterpret_cast<const char*>(&one), sizeof(one));
#else
    const int rc = setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#endif
    if (rc != 0) {
        throw std::runtime_error("Failed to set TCP_NODELAY on external-module socket");
    }
}

/// Toggle blocking mode so timed select()/send()/recv() loops can run.
bool SetNonBlocking(socket_t s, bool nonblock) {
#ifdef _WIN32
    u_long mode = nonblock ? 1u : 0u;
    return ioctlsocket(s, FIONBIO, &mode) == 0;
#else
    int flags = fcntl(s, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    if (nonblock) {
        flags |= O_NONBLOCK;
    } else {
        flags &= ~O_NONBLOCK;
    }
    return fcntl(s, F_SETFL, flags) == 0;
#endif
}

using Clock = std::chrono::steady_clock;

bool RetrySocketError() {
#ifdef _WIN32
    const int error = WSAGetLastError();
    return error == WSAEINTR || error == WSAEWOULDBLOCK;
#else
    return errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK;
#endif
}

bool WaitSocket(socket_t s, bool write, Clock::time_point deadline) {
    while (true) {
        const auto ms = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now()).count();
        if (ms <= 0) return false;
#ifdef _WIN32
        fd_set set;
        FD_ZERO(&set);
        FD_SET(s, &set);
        timeval timeout{static_cast<long>(ms / 1000), static_cast<long>((ms % 1000) * 1000)};
        const int rc = select(0, write ? nullptr : &set, write ? &set : nullptr, nullptr, &timeout);
#else
        pollfd fd{s, static_cast<short>(write ? POLLOUT : POLLIN), 0};
        const int rc = poll(&fd, 1, static_cast<int>(ms));
#endif
        if (rc >= 0) return rc != 0;
        if (!RetrySocketError()) throw std::runtime_error("IPC socket wait failed");
    }
}

/// Send exactly `len` bytes (handles short writes and timeouts).
void SendAll(socket_t s, const char* data, size_t len, Clock::time_point deadline) {
    size_t sent = 0;
    while (sent < len) {
        if (!WaitSocket(s, true, deadline)) {
            throw std::runtime_error("IPC send timeout");
        }
#ifdef _WIN32
        const int n = send(s, data + sent, static_cast<int>(len - sent), 0);
#elif defined(MSG_NOSIGNAL)
        const ssize_t n = send(s, data + sent, len - sent, MSG_NOSIGNAL);
#else
        const ssize_t n = send(s, data + sent, len - sent, 0);
#endif
        if (n < 0 && RetrySocketError()) continue;
        if (n <= 0) {
            throw std::runtime_error("IPC send failed");
        }
        sent += static_cast<size_t>(n);
    }
}

/// Receive exactly `len` bytes (handles short reads and timeouts).
void RecvAll(socket_t s, char* data, size_t len, Clock::time_point deadline) {
    size_t got = 0;
    while (got < len) {
        if (!WaitSocket(s, false, deadline)) {
            throw std::runtime_error("IPC recv timeout");
        }
#ifdef _WIN32
        const int n = recv(s, data + got, static_cast<int>(len - got), 0);
#else
        const ssize_t n = recv(s, data + got, len - got, 0);
#endif
        if (n < 0 && RetrySocketError()) continue;
        if (n <= 0) {
            throw std::runtime_error("IPC recv failed (peer closed?)");
        }
        got += static_cast<size_t>(n);
    }
}

/// Wire framing: 4-byte big-endian length, then UTF-8 JSON payload.
/// One send, so the length is not a separate segment that Nagle can stall.
void SendFramed(socket_t s, const std::string& payload, int timeout_ms) {
    if (payload.size() > 0xffffffffu) {
        throw std::runtime_error("IPC message too large");
    }
    const uint32_t len = static_cast<uint32_t>(payload.size());
    std::string frame(4 + payload.size(), '\0');
    frame[0] = static_cast<char>((len >> 24) & 0xff);
    frame[1] = static_cast<char>((len >> 16) & 0xff);
    frame[2] = static_cast<char>((len >> 8) & 0xff);
    frame[3] = static_cast<char>(len & 0xff);
    if (!payload.empty()) {
        std::memcpy(&frame[4], payload.data(), payload.size());
    }
    SendAll(s, frame.data(), frame.size(), Clock::now() + std::chrono::milliseconds(timeout_ms));
}

/// Read one framed message (header + body). Caps body at 16 MiB.
std::string RecvFramed(socket_t s, int timeout_ms) {
    unsigned char hdr[4];
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    RecvAll(s, reinterpret_cast<char*>(hdr), 4, deadline);
    const uint32_t len = (static_cast<uint32_t>(hdr[0]) << 24) |
                         (static_cast<uint32_t>(hdr[1]) << 16) |
                         (static_cast<uint32_t>(hdr[2]) << 8) |
                         static_cast<uint32_t>(hdr[3]);
    if (len > 16u * 1024u * 1024u) {
        throw std::runtime_error("IPC message length exceeds 16 MiB");
    }
    std::string payload(len, '\0');
    if (len > 0) {
        RecvAll(s, &payload[0], len, deadline);
    }
    return payload;
}

/// OS process handle for the spawned external module.
struct ChildProcess {
#ifdef _WIN32
    PROCESS_INFORMATION pi{};
    HANDLE job = nullptr;
    bool running = false;
#else
    pid_t pid = -1;
#endif
};

/// Non-blocking check: has the spawned child already exited? Used to turn a
/// bare connect timeout into a clearer "launcher failed" diagnostic (e.g. no
/// `python`/`python3` on PATH, where the child exits 127 before connecting).
bool ChildAlreadyExited(ChildProcess& child) {
#ifdef _WIN32
    if (!child.running) {
        return true;
    }
    DWORD code = 0;
    if (GetExitCodeProcess(child.pi.hProcess, &code)) {
        return code != STILL_ACTIVE;
    }
    return false;
#else
    if (child.pid <= 0) {
        return true;
    }
    siginfo_t info{};
    return waitid(P_PID, child.pid, &info, WEXITED | WNOHANG | WNOWAIT) == 0 && info.si_pid == child.pid;
#endif
}

bool AllFinite(const std::vector<double>& values) {
    return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
}

/// Release the owned process tree.
///
/// POSIX: when `graceful` (the module acknowledged `shutdown`), SIGTERM goes
/// to the process group and the module has kGracefulExit to exit before
/// SIGKILL; otherwise (error and timeout paths) SIGKILL is sent at once. The
/// leader is not reaped until after the group SIGKILL, so its process-group ID
/// cannot be reused in between. Windows closes the job object in both cases.
void TerminateChild(ChildProcess& child, bool graceful = false) {
#ifdef _WIN32
    (void)graceful;
    if (child.running) {
        CloseHandle(child.job);  // KILL_ON_JOB_CLOSE includes descendants.
        WaitForSingleObject(child.pi.hProcess, 2000);
        CloseHandle(child.pi.hProcess);
        CloseHandle(child.pi.hThread);
        child.running = false;
    }
#else
    if (child.pid > 0) {
        int status = 0;
        if (graceful && kill(-child.pid, SIGTERM) == 0) {
            constexpr auto kGracefulExit = std::chrono::seconds(1);
            const auto deadline = std::chrono::steady_clock::now() + kGracefulExit;
            siginfo_t info{};
            while (std::chrono::steady_clock::now() < deadline) {
                info.si_pid = 0;
                if (waitid(P_PID, child.pid, &info, WEXITED | WNOHANG | WNOWAIT) == 0 && info.si_pid == child.pid)
                    break;
                usleep(10000);
            }
        }
        kill(-child.pid, SIGKILL);
        while (waitpid(child.pid, &status, 0) < 0 && errno == EINTR) {}
        child.pid = -1;
    }
#endif
}

/// Launch the external module (Windows CreateProcess / POSIX fork+exec).
/// Host has already bound the listen port; argv already includes
/// `--seastack-port <N>`.
ChildProcess SpawnChild(const std::vector<std::string>& command,
                        const std::string& working_directory) {
    if (command.empty()) {
        throw std::runtime_error("IpcExternalForceModel: empty command");
    }
    ChildProcess child;

#ifdef _WIN32
    std::vector<std::wstring> args;
    for (const auto& arg : command) args.push_back(std::filesystem::u8path(arg).wstring());
    auto cmdline = seastack::internal::WindowsCommandLine(args);
    const auto cwd = std::filesystem::u8path(working_directory).wstring();
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    child.job = CreateJobObjectW(nullptr, nullptr);
    JOBOBJECT_EXTENDED_LIMIT_INFORMATION limits{};
    limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
    if (!child.job || !SetInformationJobObject(child.job, JobObjectExtendedLimitInformation, &limits, sizeof(limits))) {
        if (child.job) CloseHandle(child.job);
        throw std::runtime_error("Failed to create external module job");
    }
    if (!CreateProcessW(nullptr, cmdline.data(), nullptr, nullptr, FALSE,
                        CREATE_NO_WINDOW | CREATE_SUSPENDED, nullptr, cwd.empty() ? nullptr : cwd.c_str(), &si, &child.pi)) {
        CloseHandle(child.job);
        throw std::runtime_error("Failed to spawn external force module process");
    }
    child.running = true;
    if (!AssignProcessToJobObject(child.job, child.pi.hProcess) || ResumeThread(child.pi.hThread) == DWORD(-1)) {
        TerminateProcess(child.pi.hProcess, 1);
        TerminateChild(child);
        throw std::runtime_error("Failed to start external module in its job");
    }
#else
    std::vector<char*> argv;
    argv.reserve(command.size() + 1);
    for (const auto& a : command) {
        argv.push_back(const_cast<char*>(a.c_str()));
    }
    argv.push_back(nullptr);

    const pid_t pid = fork();
    if (pid < 0) {
        throw std::runtime_error("fork() failed for external force module");
    }
    if (pid == 0) {
        if (setpgid(0, 0) != 0) _exit(127);
        if (!working_directory.empty()) {
            if (chdir(working_directory.c_str()) != 0) {
                _exit(127);
            }
        }
        execvp(argv[0], argv.data());
        // Stock macOS / Homebrew ship only `python3`, not `python`. Demo YAML
        // uses the Windows-friendly `python`; retry `python3` so the same case
        // runs unmodified on POSIX. Only retry the bare `python` launcher.
        if (std::strcmp(argv[0], "python") == 0) {
            argv[0] = const_cast<char*>("python3");
            execvp(argv[0], argv.data());
        }
        _exit(127);
    }
    setpgid(pid, pid);  // also set in child before exec; do not race immediate teardown
    child.pid = pid;
#endif
    return child;
}

}  // namespace

/// Runtime state held behind the pImpl (sockets + child process).
struct IpcExternalForceModel::Impl {
    socket_t listen_sock = kInvalidSocket;  ///< Accepts the child's first connect.
    socket_t client_sock = kInvalidSocket;  ///< Connected session used for all ops.
    ChildProcess child{};
    int timeout_ms = 10000;
    ~Impl() {
        CloseSocket(client_sock);
        CloseSocket(listen_sock);
        TerminateChild(child);
    }
};

/// Bind 127.0.0.1:<ephemeral>, listen, then spawn the child with that port.
IpcExternalForceModel::IpcExternalForceModel(IpcExternalForceOptions options)
    : impl_(std::make_unique<Impl>()), options_(std::move(options)) {
    EnsureSockets();
    impl_->timeout_ms = options_.timeout_ms;
    if (impl_->timeout_ms <= 0) throw std::invalid_argument("IPC timeout_ms must be positive");

    // Port 0 → OS picks a free port; child learns it via --seastack-port.
    impl_->listen_sock = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (impl_->listen_sock == kInvalidSocket) {
        throw std::runtime_error("Failed to create listen socket");
    }

    int reuse = 1;
#ifdef _WIN32
    if (setsockopt(impl_->listen_sock, SOL_SOCKET, SO_EXCLUSIVEADDRUSE,
                   reinterpret_cast<const char*>(&reuse), sizeof(reuse)) != 0)
        throw std::runtime_error("Failed to reserve exclusive loopback port");
#else
    if (fcntl(impl_->listen_sock, F_SETFD, FD_CLOEXEC) < 0)
        throw std::runtime_error("Failed to mark IPC listener close-on-exec");
    setsockopt(impl_->listen_sock, SOL_SOCKET, SO_REUSEADDR, &reuse,
               sizeof(reuse));
#endif

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(0);

    if (bind(impl_->listen_sock, reinterpret_cast<sockaddr*>(&addr),
             sizeof(addr)) != 0) {
        CloseSocket(impl_->listen_sock);
        impl_->listen_sock = kInvalidSocket;
        throw std::runtime_error("Failed to bind loopback listen socket");
    }

    sockaddr_in bound{};
#ifdef _WIN32
    int bound_len = sizeof(bound);
#else
    socklen_t bound_len = sizeof(bound);
#endif
    if (getsockname(impl_->listen_sock, reinterpret_cast<sockaddr*>(&bound),
                    &bound_len) != 0) {
        CloseSocket(impl_->listen_sock);
        impl_->listen_sock = kInvalidSocket;
        throw std::runtime_error("getsockname failed");
    }
    listen_port_ = ntohs(bound.sin_port);

    if (listen(impl_->listen_sock, 1) != 0 || !SetNonBlocking(impl_->listen_sock, true)) {
        CloseSocket(impl_->listen_sock);
        impl_->listen_sock = kInvalidSocket;
        throw std::runtime_error("listen() failed");
    }

    if (!options_.command.empty()) {
        // Empty command = test mode: caller connects a client itself.
        std::vector<std::string> cmd = options_.command;
        cmd.push_back("--seastack-port");
        cmd.push_back(std::to_string(listen_port_));
        impl_->child = SpawnChild(cmd, options_.working_directory);
    }
}

/// Always try to tear down cleanly (best-effort; never throw from destructor).
IpcExternalForceModel::~IpcExternalForceModel() {
    try {
        Shutdown();
    } catch (...) {
    }
}

/// Send one framed JSON request to the connected child.
void IpcExternalForceModel::SendRequest(const std::string& json) {
    if (impl_->client_sock == kInvalidSocket) {
        throw std::runtime_error("IPC client socket not connected");
    }
    try {
        SendFramed(impl_->client_sock, json, impl_->timeout_ms);
    } catch (...) {
        CloseSession();
        throw;
    }
}

/// Receive one framed JSON reply from the child.
std::string IpcExternalForceModel::RecvReply() {
    if (impl_->client_sock == kInvalidSocket) {
        throw std::runtime_error("IPC client socket not connected");
    }
    try {
        return RecvFramed(impl_->client_sock, impl_->timeout_ms);
    } catch (...) {
        CloseSession();
        throw;
    }
}

/// One reply, checked once: a malformed reply or a status other than "ok"
/// ends the session. An error status never yields outputs.
protocol::Reply IpcExternalForceModel::ReceiveReply(const char* context) {
    const std::string text = RecvReply();
    protocol::Reply reply;
    std::string error = protocol::ParseReply(text, reply);
    if (error.empty() && !reply.has_status) error = "no \"status\" member";
    // NaN/Infinity in `out` is a controller's hold value: only in an evaluate
    // reply (where a force or torque module's outputs are checked below).
    if (error.empty() && reply.has_out && std::string(context) != "evaluate" && !AllFinite(reply.out)) {
        error = "non-finite \"out\" in a " + std::string(context) + " reply";
    }
    if (!error.empty()) {
        CloseSession();
        throw std::runtime_error(std::string(context) + ": malformed IPC reply (" + error + ")");
    }
    for (auto& line : reply.log) {
        pending_log_.push_back(std::move(line));
    }
    reply.log.clear();
    if (reply.status != "ok") {
        CloseSession();
        throw std::runtime_error(std::string(context) + ": " +
                                 (reply.message.empty() ? reply.status : reply.message));
    }
    return reply;
}

std::vector<std::string> IpcExternalForceModel::TakeLogLines() {
    std::vector<std::string> lines;
    lines.swap(pending_log_);
    return lines;
}

/// Accept the child TCP connection and complete the initialize handshake.
ExternalMeta IpcExternalForceModel::Initialize(const ExternalInit& init) try {
    if (shutdown_) {
        throw std::runtime_error("IpcExternalForceModel already shut down");
    }
    if (initialized_) {
        throw std::runtime_error("IpcExternalForceModel already initialized");
    }
    init_ = init;
    last_dt_ = init.dt;

    // Wait for the child to connect, then run the initialize handshake.
    // Poll in short slices so a child that dies on exec (missing interpreter
    // on POSIX) fails in ~100 ms instead of waiting the full timeout_ms.
    const auto deadline = Clock::now() + std::chrono::milliseconds(impl_->timeout_ms);
    while (impl_->client_sock == kInvalidSocket) {
        const auto now = Clock::now();
        if (now >= deadline) throw std::runtime_error("Timed out waiting for external force module to connect");
        const auto slice = (std::min)(deadline, now + std::chrono::milliseconds(100));
        if (WaitSocket(impl_->listen_sock, false, slice)) {
            impl_->client_sock = accept(impl_->listen_sock, nullptr, nullptr);
            if (impl_->client_sock == kInvalidSocket && !RetrySocketError())
                throw std::runtime_error("accept() failed for external force module");
        } else if (!options_.command.empty() && ChildAlreadyExited(impl_->child)) {
            throw std::runtime_error(
                "External force module '" + options_.command.front() +
                "' exited before connecting: check the interpreter on PATH and the external module script path");
        }
    }
    DisableNagle(impl_->client_sock);
#ifndef _WIN32
    if (fcntl(impl_->client_sock, F_SETFD, FD_CLOEXEC) < 0)
        throw std::runtime_error("Failed to mark IPC connection close-on-exec");
#ifdef SO_NOSIGPIPE
    const int on = 1;
    if (setsockopt(impl_->client_sock, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof(on)) != 0)
        throw std::runtime_error("Failed to disable SIGPIPE for IPC connection");
#endif
#endif
    if (!SetNonBlocking(impl_->client_sock, true)) throw std::runtime_error("Failed to configure IPC timeout");

    // Listener no longer needed.
    CloseSocket(impl_->listen_sock);
    impl_->listen_sock = kInvalidSocket;

    const std::string req = protocol::MakeInitializeRequest(init);
    SendRequest(req);
    const protocol::Reply reply = ReceiveReply("initialize");

    const auto version_error = protocol::VersionReplyError(reply);
    if (!version_error.empty()) throw std::runtime_error(version_error);

    initialized_ = true;
    return reply.meta;
} catch (...) {
    CloseSession();
    throw;
}

/// Ask the child for outputs at simulation time `time` (one TCP round-trip).
void IpcExternalForceModel::Evaluate(double time,
                                     const std::vector<double>& in,
                                     std::vector<double>& out) try {
    if (!initialized_ || shutdown_) {
        throw std::runtime_error("IpcExternalForceModel not initialized");
    }
    if (static_cast<int>(in.size()) != init_.n_inputs) {
        throw std::runtime_error("Evaluate: unexpected input size");
    }
    const std::string req =
        protocol::MakeEvaluateRequest(time, last_dt_, in);
    SendRequest(req);
    protocol::Reply reply = ReceiveReply("evaluate");
    if (!reply.has_out) {
        throw std::runtime_error("evaluate: reply has no out array");
    }
    out = std::move(reply.out);
    if (static_cast<int>(out.size()) != init_.n_outputs) {
        throw std::runtime_error("evaluate: unexpected output size");
    }
    // Controller set-points have a documented non-finite "hold" sentinel.
    if (init_.kind != "controller" &&
        !std::all_of(out.begin(), out.end(), [](double x) { return std::isfinite(x); })) {
        throw std::runtime_error("evaluate: non-finite external force or torque");
    }
} catch (...) {
    out.clear();
    CloseSession();
    throw;
}

/// Tell the child to clear controller / integrator state.
void IpcExternalForceModel::Reset() {
    if (!initialized_ || shutdown_) {
        return;
    }
    SendRequest(protocol::MakeSimpleOpRequest("reset"));
    ReceiveReply("reset");
}

/// Optional co-sim hook: accept the last Evaluate as committed (often a no-op).
void IpcExternalForceModel::Commit() {
    if (!initialized_ || shutdown_) {
        return;
    }
    SendRequest(protocol::MakeSimpleOpRequest("commit"));
    ReceiveReply("commit");
}

/// Optional co-sim hook: discard tentative state from the last Evaluate.
void IpcExternalForceModel::Rollback() {
    if (!initialized_ || shutdown_) {
        return;
    }
    SendRequest(protocol::MakeSimpleOpRequest("rollback"));
    ReceiveReply("rollback");
}

/// Send shutdown, close sockets, and terminate the child process. A module that
/// acknowledges `shutdown` with "ok" is given a bounded time to exit (POSIX); it
/// must finish its own work before it replies. A missing, malformed or non-"ok"
/// reply ends the session at once and is then reported (std::runtime_error).
void IpcExternalForceModel::Shutdown() {
    if (shutdown_) {
        return;
    }
    shutdown_ = true;
    if (!initialized_ || impl_->client_sock == kInvalidSocket) {
        CloseSession();
        return;
    }
    std::string failure;
    try {
        SendRequest(protocol::MakeSimpleOpRequest("shutdown"));
        protocol::Reply reply;
        std::string error = protocol::ParseReply(RecvReply(), reply);
        if (error.empty() && !reply.has_status) error = "no \"status\" member";
        if (error.empty() && reply.has_out && !AllFinite(reply.out)) error = "non-finite \"out\" in a shutdown reply";
        if (!error.empty()) {
            failure = "malformed IPC reply (" + error + ")";
        } else if (reply.status != "ok") {
            failure = reply.message.empty() ? reply.status : reply.message;
        }
    } catch (const std::exception& e) {
        failure = e.what();
    }
    CloseSession(failure.empty());
    if (!failure.empty()) throw std::runtime_error("shutdown: " + failure);
}

void IpcExternalForceModel::CloseSession(bool graceful) {
    shutdown_ = true;
    CloseSocket(impl_->client_sock);
    impl_->client_sock = kInvalidSocket;
    CloseSocket(impl_->listen_sock);
    impl_->listen_sock = kInvalidSocket;
    TerminateChild(impl_->child, graceful);
    initialized_ = false;
}

}  // namespace external
}  // namespace seastack
