/*********************************************************************
 * @file  mock_external_module.cpp
 * @brief Minimal external-force module for IPC unit tests.
 *
 * Speaks the v1 protocol on TCP. Implements a linear damper:
 *   F = -c * v   with c from config.damping (default 50).
 *
 * Usage: mock_external_module --seastack-port <N> [--mode <mode>] [--marker <path>]
 *
 * Modes: disconnect, slow, nonfinite (NaN output), trailing (a second
 * object after the evaluate reply), shutdown-trailing and shutdown-error
 * (an invalid or error reply to shutdown), init-nan-out (NaN in the
 * initialize reply's out); POSIX only: term-file (after the
 * shutdown reply, wait; on SIGTERM write <path> and exit) and ignore-term
 * (write the process ID to <path>, ignore SIGTERM, and wait after the
 * shutdown reply).
 *********************************************************************/
#include <cstdio>
#include <chrono>
#include <thread>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  pragma comment(lib, "ws2_32.lib")
using socket_t = SOCKET;
#else
#  include <arpa/inet.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <fcntl.h>
#  include <signal.h>
#  include <sys/socket.h>
#  include <unistd.h>
using socket_t = int;
#endif

namespace {

#ifndef _WIN32
const char* g_term_marker = nullptr;

/// SIGTERM in term-file mode: record that the module saw it, then exit.
extern "C" void WriteMarkerAndExit(int) {
    const int fd = open(g_term_marker, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
        const char text[] = "terminated\n";
        (void)!write(fd, text, sizeof(text) - 1);
        close(fd);
    }
    _exit(0);
}
#endif

void CloseSock(socket_t s) {
#ifdef _WIN32
    closesocket(s);
#else
    close(s);
#endif
}

void SendAll(socket_t s, const char* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
#ifdef _WIN32
        const int n = send(s, data + sent, static_cast<int>(len - sent), 0);
#else
        const ssize_t n = send(s, data + sent, len - sent, 0);
#endif
        if (n <= 0) {
            throw std::runtime_error("send failed");
        }
        sent += static_cast<size_t>(n);
    }
}

void RecvAll(socket_t s, char* data, size_t len) {
    size_t got = 0;
    while (got < len) {
#ifdef _WIN32
        const int n = recv(s, data + got, static_cast<int>(len - got), 0);
#else
        const ssize_t n = recv(s, data + got, len - got, 0);
#endif
        if (n <= 0) {
            throw std::runtime_error("recv failed");
        }
        got += static_cast<size_t>(n);
    }
}

void SendFramed(socket_t s, const std::string& payload) {
    const uint32_t len = static_cast<uint32_t>(payload.size());
    std::string frame(4 + payload.size(), '\0');
    frame[0] = static_cast<char>((len >> 24) & 0xff);
    frame[1] = static_cast<char>((len >> 16) & 0xff);
    frame[2] = static_cast<char>((len >> 8) & 0xff);
    frame[3] = static_cast<char>(len & 0xff);
    if (!payload.empty()) {
        std::memcpy(&frame[4], payload.data(), payload.size());
    }
    SendAll(s, frame.data(), frame.size());
}

std::string RecvFramed(socket_t s) {
    unsigned char hdr[4];
    RecvAll(s, reinterpret_cast<char*>(hdr), 4);
    const uint32_t len = (static_cast<uint32_t>(hdr[0]) << 24) |
                         (static_cast<uint32_t>(hdr[1]) << 16) |
                         (static_cast<uint32_t>(hdr[2]) << 8) |
                         static_cast<uint32_t>(hdr[3]);
    std::string payload(len, '\0');
    if (len > 0) {
        RecvAll(s, &payload[0], len);
    }
    return payload;
}

bool Contains(const std::string& s, const char* needle) {
    return s.find(needle) != std::string::npos;
}

double ExtractDamping(const std::string& json) {
    const std::string key = "\"damping\"";
    const size_t pos = json.find(key);
    if (pos == std::string::npos) {
        return 50.0;
    }
    size_t i = pos + key.size();
    while (i < json.size() && (json[i] == ' ' || json[i] == ':' || json[i] == '\t')) {
        ++i;
    }
    return std::strtod(json.c_str() + i, nullptr);
}

std::vector<double> ExtractInArray(const std::string& json) {
    std::vector<double> out;
    const size_t pos = json.find("\"in\"");
    if (pos == std::string::npos) {
        return out;
    }
    size_t i = json.find('[', pos);
    if (i == std::string::npos) {
        return out;
    }
    ++i;
    while (i < json.size() && json[i] != ']') {
        while (i < json.size() &&
               (json[i] == ' ' || json[i] == ',' || json[i] == '\t')) {
            ++i;
        }
        if (i >= json.size() || json[i] == ']') {
            break;
        }
        char* end = nullptr;
        const double v = std::strtod(json.c_str() + i, &end);
        if (end == json.c_str() + i) {
            break;
        }
        out.push_back(v);
        i = static_cast<size_t>(end - json.c_str());
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    int port = 0;
    std::string mode;
    std::string marker;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--seastack-port") == 0 && i + 1 < argc) {
            port = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            mode = argv[++i];
        } else if (std::strcmp(argv[i], "--marker") == 0 && i + 1 < argc) {
            marker = argv[++i];
        } else if (std::strcmp(argv[i], "--check-arguments") == 0) {
            if (i + 3 >= argc || std::string(argv[++i]) != "" ||
                std::string(argv[++i]) != "path with spaces\\" || std::string(argv[++i]) != "a\"b")
                return 2;
        }
    }
    if (port <= 0) {
        std::cerr << "mock_external_module: missing --seastack-port\n";
        return 2;
    }

#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        return 3;
    }
#else
    if (mode == "term-file") {
        static std::string term_marker;
        term_marker = marker;
        g_term_marker = term_marker.c_str();
        signal(SIGTERM, WriteMarkerAndExit);
    } else if (mode == "ignore-term") {
        signal(SIGTERM, SIG_IGN);
        if (FILE* f = std::fopen(marker.c_str(), "w")) {
            std::fprintf(f, "%ld\n", static_cast<long>(getpid()));
            std::fclose(f);
        }
    }
#endif

    socket_t sock = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock
#ifdef _WIN32
        == INVALID_SOCKET
#else
        < 0
#endif
    ) {
        return 4;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
#ifdef _WIN32
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
#else
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
#endif

    if (connect(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        CloseSock(sock);
        return 5;
    }
    {
        const int one = 1;
#ifdef _WIN32
        setsockopt(sock, IPPROTO_TCP, TCP_NODELAY,
                   reinterpret_cast<const char*>(&one), sizeof(one));
#else
        setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#endif
    }

    double damping = 50.0;
    bool running = true;
    while (running) {
        const std::string req = RecvFramed(sock);
        if (Contains(req, "\"op\":\"initialize\"")) {
            damping = ExtractDamping(req);
            if (mode == "init-nan-out") {
                SendFramed(sock, "{\"status\":\"ok\",\"protocol\":1,\"out\":[NaN]}");
                continue;
            }
            SendFramed(sock,
                       "{\"status\":\"ok\",\"protocol\":1,\"name\":\"MockDamper\","
                       "\"version\":\"1.0\",\"n_states\":0}");
        } else if (Contains(req, "\"op\":\"evaluate\"")) {
            if (mode == "disconnect") break;
            if (mode == "slow") std::this_thread::sleep_for(std::chrono::seconds(5));
            if (mode == "nonfinite") {
                SendFramed(sock, "{\"status\":\"ok\",\"out\":[NaN]}");
                continue;
            }
            if (mode == "trailing") {
                // A valid reply followed by a second object in the same frame.
                SendFramed(sock, "{\"status\":\"ok\",\"out\":[1.0]}{\"status\":\"ok\",\"out\":[2.0]}");
                continue;
            }
            const auto in = ExtractInArray(req);
            const double vel = (in.size() >= 2) ? in[1] : 0.0;
            const double force = -damping * vel;
            char buf[128];
            std::snprintf(buf, sizeof(buf),
                          "{\"status\":\"ok\",\"out\":[%.17g]}", force);
            SendFramed(sock, buf);
        } else if (Contains(req, "\"op\":\"shutdown\"")) {
            if (mode == "shutdown-trailing") {
                SendFramed(sock, "{\"status\":\"ok\"} extra");
            } else if (mode == "shutdown-error") {
                SendFramed(sock, "{\"status\":\"error\",\"message\":\"write failed\"}");
            } else {
                SendFramed(sock, "{\"status\":\"ok\"}");
            }
            running = false;
#ifndef _WIN32
            // Still running when the host terminates the module.
            if (mode == "term-file" || mode == "ignore-term") sleep(30);
#endif
        } else if (Contains(req, "\"op\":\"reset\"") ||
                   Contains(req, "\"op\":\"commit\"") ||
                   Contains(req, "\"op\":\"rollback\"")) {
            SendFramed(sock, "{\"status\":\"ok\"}");
        } else {
            SendFramed(sock,
                       "{\"status\":\"error\",\"message\":\"unknown op\"}");
        }
    }

    CloseSock(sock);
#ifdef _WIN32
    WSACleanup();
#endif
    return 0;
}
