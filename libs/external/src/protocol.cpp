#include <seastack/external/protocol.h>

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <sstream>
#include <string>

namespace seastack {
namespace external {
namespace protocol {
namespace {

size_t SkipWs(const std::string& s, size_t i) {
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) {
        ++i;
    }
    return i;
}

std::string Malformed(const std::string& detail) {
    return "Malformed external module reply: " + detail;
}

/// True if `token` is a JSON number: -?(0|[1-9][0-9]*)(.[0-9]+)?([eE][+-]?[0-9]+)?
/// (RFC 8259, section 6). Hex, a leading '+', '.5' and '5.' are not.
bool IsJsonNumber(const std::string& token) {
    const size_t n = token.size();
    size_t i = 0;
    const auto digits = [&]() {
        const size_t first = i;
        while (i < n && std::isdigit(static_cast<unsigned char>(token[i]))) ++i;
        return i > first;
    };
    if (i < n && token[i] == '-') ++i;
    if (i < n && token[i] == '0') {
        ++i;
    } else if (!(i < n && token[i] >= '1' && token[i] <= '9' && digits())) {
        return false;
    }
    if (i < n && token[i] == '.') {
        ++i;
        if (!digits()) return false;
    }
    if (i < n && (token[i] == 'e' || token[i] == 'E')) {
        ++i;
        if (i < n && (token[i] == '+' || token[i] == '-')) ++i;
        if (!digits()) return false;
    }
    return i == n;
}

/// The non-finite literals Python's json module writes for float('nan') and
/// float('inf'). The host acts on them only as the controller hold value.
bool IsNonFiniteLiteral(const std::string& token) {
    return token == "NaN" || token == "Infinity" || token == "-Infinity";
}

/// A bare (unquoted) scalar token starting at json[pos]: the longest run of
/// characters that can belong to a number or a literal.
size_t ScanToken(const std::string& json, size_t pos) {
    while (pos < json.size()) {
        const unsigned char ch = static_cast<unsigned char>(json[pos]);
        if (!std::isalnum(ch) && ch != '+' && ch != '-' && ch != '.') break;
        ++pos;
    }
    return pos;
}

/// Convert one number token. Finite JSON numbers always; NaN, Infinity and
/// -Infinity only when `allow_non_finite`. A JSON number outside the range of
/// double (e.g. 1e999) is rejected rather than read as infinity.
bool ConvertNumber(const std::string& token, bool allow_non_finite, double& value) {
    if (IsNonFiniteLiteral(token)) {
        if (!allow_non_finite) return false;
        value = token == "NaN" ? std::numeric_limits<double>::quiet_NaN()
                               : (token[0] == '-' ? -std::numeric_limits<double>::infinity()
                                                  : std::numeric_limits<double>::infinity());
        return true;
    }
    if (!IsJsonNumber(token)) return false;
    char* end_ptr = nullptr;
    const double v = std::strtod(token.c_str(), &end_ptr);
    if (end_ptr != token.c_str() + token.size() || !std::isfinite(v)) return false;
    value = v;
    return true;
}

/// Find the end of the JSON value starting at json[start] (no leading
/// whitespace). Strings are decoded; arrays and objects must be balanced, with
/// strings inside them decoded; a bare token must be a JSON number, true,
/// false or null. Text inside nested values is not otherwise checked.
bool SkipValue(const std::string& json, size_t start, size_t& end_pos) {
    if (start >= json.size()) return false;
    const char first = json[start];
    if (first == '"') {
        std::string ignored;
        return DecodeJsonString(json, start, ignored, end_pos);
    }
    if (first == '{' || first == '[') {
        std::string closers(1, first == '{' ? '}' : ']');
        for (size_t pos = start + 1; pos < json.size(); ++pos) {
            const char ch = json[pos];
            if (ch == '"') {
                std::string ignored;
                if (!DecodeJsonString(json, pos, ignored, pos)) return false;
                --pos;
            } else if (ch == '{' || ch == '[') {
                closers.push_back(ch == '{' ? '}' : ']');
            } else if (ch == '}' || ch == ']') {
                if (closers.back() != ch) return false;
                closers.pop_back();
                if (closers.empty()) {
                    end_pos = pos + 1;
                    return true;
                }
            }
        }
        return false;
    }
    const size_t end = ScanToken(json, start);
    const std::string token = json.substr(start, end - start);
    // NaN, Infinity and -Infinity are not JSON; they are read only as elements
    // of `out` (the controller hold value, see ParseReply), not as a member value.
    if (token != "true" && token != "false" && token != "null" && !IsJsonNumber(token)) {
        return false;
    }
    end_pos = end;
    return true;
}

/// P1, the single walker for every reply: the whole frame must be exactly one
/// JSON object, every top-level member value must be one complete JSON value
/// ending at ',' or '}', and no top-level name may repeat. On success
/// `members` maps each name to the exact text of its value. Returns an empty
/// string on success, otherwise a diagnostic.
std::string WalkReplyObject(const std::string& json, std::map<std::string, std::string>& members) {
    members.clear();
    size_t pos = SkipWs(json, 0);
    if (pos >= json.size() || json[pos] != '{') return Malformed("the reply is not a JSON object");
    pos = SkipWs(json, pos + 1);
    if (pos < json.size() && json[pos] == '}') {
        ++pos;
    } else {
        for (;;) {
            if (pos >= json.size() || json[pos] != '"') {
                return Malformed("expected a member name (a trailing comma or an unterminated object?)");
            }
            std::string name;
            if (!DecodeJsonString(json, pos, name, pos)) return Malformed("unterminated member name");
            pos = SkipWs(json, pos);
            if (pos >= json.size() || json[pos] != ':') return Malformed("expected ':' after \"" + name + "\"");
            const size_t start = SkipWs(json, pos + 1);
            size_t end = start;
            if (!SkipValue(json, start, end)) {
                return Malformed("the value of \"" + name + "\" is not a complete JSON value");
            }
            if (!members.emplace(name, json.substr(start, end - start)).second) {
                return "Duplicate external module reply member \"" + name + "\"";
            }
            pos = SkipWs(json, end);
            if (pos < json.size() && json[pos] == ',') {
                pos = SkipWs(json, pos + 1);
                continue;
            }
            if (pos < json.size() && json[pos] == '}') {
                ++pos;
                break;
            }
            return Malformed("the value of \"" + name + "\" is followed by text other than ',' or '}'");
        }
    }
    if (SkipWs(json, pos) != json.size()) return Malformed("text after the reply object");
    return {};
}

/// Typed readers of one member value, as stored by WalkReplyObject.
bool ReadString(const std::string& value, std::string& out) {
    size_t end_pos = 0;
    return !value.empty() && value[0] == '"' && DecodeJsonString(value, 0, out, end_pos) &&
           end_pos == value.size();
}

bool ReadInteger(const std::string& value, int& out) {
    const size_t digit = !value.empty() && value[0] == '-' ? 1 : 0;
    if (!IsJsonNumber(value) || value.find_first_not_of("0123456789", digit) != std::string::npos) return false;
    errno = 0;
    char* end_ptr = nullptr;
    const long long v = std::strtoll(value.c_str(), &end_ptr, 10);
    if (errno == ERANGE || v < std::numeric_limits<int>::min() || v > std::numeric_limits<int>::max()) return false;
    out = static_cast<int>(v);
    return true;
}

bool ReadNumber(const std::string& value, bool allow_non_finite, double& out) {
    return ConvertNumber(value, allow_non_finite, out);
}

bool ReadStringArray(const std::string& value, std::vector<std::string>& out) {
    out.clear();
    if (value.empty() || value[0] != '[') return false;
    size_t pos = SkipWs(value, 1);
    if (pos < value.size() && value[pos] == ']') return pos + 1 == value.size();
    for (;;) {
        std::string item;
        if (!DecodeJsonString(value, pos, item, pos)) return false;
        out.push_back(std::move(item));
        pos = SkipWs(value, pos);
        if (pos < value.size() && value[pos] == ',') {
            pos = SkipWs(value, pos + 1);
            continue;
        }
        return pos < value.size() && value[pos] == ']' && pos + 1 == value.size();
    }
}

/// Look up a member of a walked reply; null if absent.
const std::string* Member(const std::map<std::string, std::string>& members, const char* name) {
    const auto it = members.find(name);
    return it == members.end() ? nullptr : &it->second;
}

std::string TypeError(const char* name, const char* expected) {
    return Malformed(std::string("\"") + name + "\" must be " + expected);
}

/// Append a Unicode code point to `out` as UTF-8.
void AppendUtf8(unsigned long cp, std::string& out) {
    if (cp < 0x80) {
        out += static_cast<char>(cp);
    } else if (cp < 0x800) {
        out += static_cast<char>(0xC0 | (cp >> 6));
        out += static_cast<char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
        out += static_cast<char>(0xE0 | (cp >> 12));
        out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (cp & 0x3F));
    } else {
        out += static_cast<char>(0xF0 | (cp >> 18));
        out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
        out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (cp & 0x3F));
    }
}

/// Read 4 hex digits at json[pos]; returns false if malformed.
bool ReadHex4(const std::string& json, size_t pos, unsigned long& cp) {
    if (pos + 4 > json.size()) {
        return false;
    }
    // Exactly four hex digits (strtoul alone would accept a sign, spaces or "0x").
    for (size_t i = pos; i < pos + 4; ++i) {
        if (!std::isxdigit(static_cast<unsigned char>(json[i]))) return false;
    }
    cp = std::strtoul(json.substr(pos, 4).c_str(), nullptr, 16);
    return true;
}

}  // namespace

bool DecodeJsonString(const std::string& json, size_t start,
                      std::string& value, size_t& end_pos) {
    size_t pos = start;
    if (pos >= json.size() || json[pos] != '"') {
        return false;
    }
    ++pos;
    value.clear();
    while (pos < json.size()) {
        const char c = json[pos];
        if (c == '"') {
            end_pos = pos + 1;
            return true;
        }
        if (static_cast<unsigned char>(c) < 0x20) {
            return false;  // JSON strings cannot contain raw control characters
        }
        if (c != '\\') {
            value += c;
            ++pos;
            continue;
        }
        if (pos + 1 >= json.size()) {
            return false;
        }
        const char e = json[pos + 1];
        pos += 2;
        switch (e) {
            case 'n': value += '\n'; break;
            case 't': value += '\t'; break;
            case 'r': value += '\r'; break;
            case 'b': value += '\b'; break;
            case 'f': value += '\f'; break;
            case 'u': {
                unsigned long cp = 0;
                if (!ReadHex4(json, pos, cp)) {
                    return false;
                }
                pos += 4;
                // UTF-16 surrogate pair (e.g. emoji from Python json.dumps).
                if (cp >= 0xD800 && cp <= 0xDBFF && pos + 6 <= json.size() &&
                    json[pos] == '\\' && json[pos + 1] == 'u') {
                    unsigned long lo = 0;
                    if (ReadHex4(json, pos + 2, lo) && lo >= 0xDC00 && lo <= 0xDFFF) {
                        cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                        pos += 6;
                    }
                }
                AppendUtf8(cp, value);
                break;
            }
            case '"':
            case '\\':
            case '/':
                value += e;
                break;
            default:  // not a JSON escape
                return false;
        }
    }
    return false;
}

std::string JsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char escape[7];
                    std::snprintf(escape, sizeof(escape), "\\u%04x", static_cast<unsigned char>(c));
                    out += escape;
                } else {
                    out += c;
                }
                break;
        }
    }
    return out;
}

std::string EncodeDoubleArray(const std::vector<double>& values) {
    std::ostringstream oss;
    oss << '[';
    for (size_t i = 0; i < values.size(); ++i) {
        if (i > 0) {
            oss << ',';
        }
        char buf[64];
        if (!std::isfinite(values[i])) throw std::invalid_argument("Non-finite external module input");
        std::snprintf(buf, sizeof(buf), "%.17g", values[i]);
        oss << buf;
    }
    oss << ']';
    return oss.str();
}

std::string EncodeStringArray(const std::vector<std::string>& values) {
    std::ostringstream oss;
    oss << '[';
    for (size_t i = 0; i < values.size(); ++i) {
        if (i > 0) {
            oss << ',';
        }
        oss << '"' << JsonEscape(values[i]) << '"';
    }
    oss << ']';
    return oss.str();
}

bool DecodeDoubleArray(const std::string& json, size_t start,
                       std::vector<double>& out, size_t& end_pos) {
    out.clear();
    size_t i = SkipWs(json, start);
    if (i >= json.size() || json[i] != '[') {
        return false;
    }
    i = SkipWs(json, i + 1);
    if (i < json.size() && json[i] == ']') {
        end_pos = i + 1;
        return true;
    }
    for (;;) {
        const size_t token_end = ScanToken(json, i);
        double v = 0.0;
        if (!ConvertNumber(json.substr(i, token_end - i), true, v)) {
            out.clear();
            return false;
        }
        out.push_back(v);
        i = SkipWs(json, token_end);
        if (i < json.size() && json[i] == ',') {
            i = SkipWs(json, i + 1);
            continue;
        }
        if (i < json.size() && json[i] == ']') {
            end_pos = i + 1;
            return true;
        }
        out.clear();
        return false;
    }
}

std::string ParseReply(const std::string& json, Reply& reply) {
    reply = Reply{};
    std::map<std::string, std::string> members;
    const std::string error = WalkReplyObject(json, members);
    if (!error.empty()) return error;
    // P2: members the host acts on must have the right type when present.
    if (const auto* v = Member(members, "status")) {
        if (!ReadString(*v, reply.status)) return TypeError("status", "a string");
        reply.has_status = true;
    }
    if (const auto* v = Member(members, "message")) {
        if (!ReadString(*v, reply.message)) return TypeError("message", "a string");
    }
    if (const auto* v = Member(members, "log")) {
        if (!ReadStringArray(*v, reply.log)) return TypeError("log", "an array of strings");
    }
    if (const auto* v = Member(members, "out")) {
        size_t end_pos = 0;
        if (!DecodeDoubleArray(*v, 0, reply.out, end_pos) || end_pos != v->size()) {
            return TypeError("out", "an array of JSON numbers (NaN only as a controller hold value)");
        }
        reply.has_out = true;
    }
    if (const auto* v = Member(members, "protocol")) {
        if (!ReadInteger(*v, reply.protocol)) return TypeError("protocol", "a JSON integer");
        reply.has_protocol = true;
    }
    if (const auto* v = Member(members, "n_states")) {
        if (!ReadInteger(*v, reply.meta.n_states)) return TypeError("n_states", "a JSON integer");
    }
    // Informational members keep their defaults when they are not strings.
    if (const auto* v = Member(members, "name")) {
        std::string name;
        if (ReadString(*v, name)) reply.meta.name = name;
    }
    if (const auto* v = Member(members, "version")) {
        std::string version;
        if (ReadString(*v, version)) reply.meta.version = version;
    }
    return {};
}

std::string VersionReplyError(const Reply& reply) {
    // The published v1 reply may omit the version.
    if (reply.has_protocol && reply.protocol != kProtocolVersion) {
        return "Unsupported external module protocol version " + std::to_string(reply.protocol) + "; expected " +
               std::to_string(kProtocolVersion);
    }
    return {};
}

bool ExtractStringField(const std::string& json, const char* key,
                        std::string& value) {
    std::map<std::string, std::string> members;
    if (!WalkReplyObject(json, members).empty()) return false;
    const auto* v = Member(members, key);
    return v != nullptr && ReadString(*v, value);
}

bool ExtractIntField(const std::string& json, const char* key, int& value) {
    std::map<std::string, std::string> members;
    if (!WalkReplyObject(json, members).empty()) return false;
    const auto* v = Member(members, key);
    return v != nullptr && ReadInteger(*v, value);
}

std::string VersionReplyError(const std::string& json) {
    Reply reply;
    const std::string error = ParseReply(json, reply);
    return error.empty() ? VersionReplyError(reply) : error;
}

bool ExtractDoubleField(const std::string& json, const char* key, double& value) {
    std::map<std::string, std::string> members;
    if (!WalkReplyObject(json, members).empty()) return false;
    const auto* v = Member(members, key);
    return v != nullptr && ReadNumber(*v, false, value);
}

std::string MakeInitializeRequest(const ExternalInit& init) {
    if (!std::isfinite(init.dt)) throw std::invalid_argument("Non-finite external module time step");
    std::ostringstream oss;
    const std::string& cfg =
        init.config_json.empty() ? std::string("{}") : init.config_json;
    oss << "{\"op\":\"initialize\""
        << ",\"protocol\":" << kProtocolVersion
        << ",\"kind\":\"" << JsonEscape(init.kind) << "\""
        << ",\"n_inputs\":" << init.n_inputs
        << ",\"n_outputs\":" << init.n_outputs
        << ",\"dt\":";
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.17g", init.dt);
    oss << buf;
    if (!init.in_names.empty()) {
        oss << ",\"in_names\":" << EncodeStringArray(init.in_names);
    }
    if (!init.out_names.empty()) {
        oss << ",\"out_names\":" << EncodeStringArray(init.out_names);
    }
    oss << ",\"config\":" << cfg << '}';
    return oss.str();
}

std::string MakeEvaluateRequest(double time, double dt,
                                const std::vector<double>& in) {
    if (!std::isfinite(time) || !std::isfinite(dt)) throw std::invalid_argument("Non-finite external module time");
    std::ostringstream oss;
    char tbuf[64];
    char dbuf[64];
    std::snprintf(tbuf, sizeof(tbuf), "%.17g", time);
    std::snprintf(dbuf, sizeof(dbuf), "%.17g", dt);
    oss << "{\"op\":\"evaluate\",\"t\":" << tbuf << ",\"dt\":" << dbuf
        << ",\"in\":" << EncodeDoubleArray(in) << '}';
    return oss.str();
}

std::string MakeSimpleOpRequest(const char* op) {
    return std::string("{\"op\":\"") + op + "\"}";
}

bool ParseStatusReply(const std::string& json,
                      std::string& status,
                      std::string& message) {
    Reply reply;
    if (!ParseReply(json, reply).empty() || !reply.has_status) {
        return false;
    }
    status = reply.status;
    message = status != "ok" ? reply.message : std::string();
    return true;
}

bool ParseInitializeReply(const std::string& json, ExternalMeta& meta) {
    Reply reply;
    const bool ok = ParseReply(json, reply).empty();
    meta = ok ? reply.meta : Reply{}.meta;
    return ok;
}

bool ExtractStringArrayField(const std::string& json, const char* key,
                             std::vector<std::string>& values) {
    values.clear();
    std::map<std::string, std::string> members;
    if (!WalkReplyObject(json, members).empty()) return false;
    const auto* v = Member(members, key);
    return v != nullptr && ReadStringArray(*v, values);
}

bool ParseEvaluateReply(const std::string& json, std::vector<double>& out) {
    Reply reply;
    if (!ParseReply(json, reply).empty() || !reply.has_out) {
        out.clear();
        return false;
    }
    out = reply.out;
    return true;
}

}  // namespace protocol
}  // namespace external
}  // namespace seastack
