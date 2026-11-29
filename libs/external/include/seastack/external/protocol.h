/*********************************************************************
 * @file  protocol.h
 * @brief Framing and JSON helpers for the external-force wire protocol.
 *
 * Length-prefixed (uint32 BE) UTF-8 JSON messages. See
 * docs/extending/EXTERNAL_FORCE_MODULES.md.
 *********************************************************************/
#ifndef SEASTACK_EXTERNAL_PROTOCOL_H
#define SEASTACK_EXTERNAL_PROTOCOL_H

#include <seastack/external/external_force_model.h>

#include <cstdint>
#include <string>
#include <vector>

namespace seastack {
namespace external {
namespace protocol {

/// Build initialize request JSON.
std::string MakeInitializeRequest(const ExternalInit& init);

/// Build evaluate request JSON.
std::string MakeEvaluateRequest(double time, double dt,
                                const std::vector<double>& in);

std::string MakeSimpleOpRequest(const char* op);  // reset / commit / rollback / shutdown

/// A reply frame that passed both checks of ParseReply.
struct Reply {
    bool has_status = false;
    std::string status;             ///< "ok", or the module's error status.
    std::string message;            ///< Optional error text.
    std::vector<std::string> log;   ///< Optional `log` lines.
    bool has_out = false;
    std::vector<double> out;        ///< May hold NaN or +/-Infinity; see ParseReply.
    bool has_protocol = false;
    int protocol = 0;
    ExternalMeta meta{"external", "0", 0};  ///< name, version, n_states.
};

/// Validate one reply frame and read its members; every reply goes through it.
///
/// Complete message: the frame is exactly one JSON object, each top-level
/// member value is one complete JSON value ending at ',' or '}', and no
/// top-level name repeats. Values: `status` and `message` are strings, `log`
/// is an array of strings, `out` is an array of JSON numbers, and `protocol`
/// and `n_states` are JSON integers, when present. `out` may also contain
/// NaN, Infinity or -Infinity; the caller accepts them only as a controller's
/// hold value. `name` and `version` are informational and keep their
/// defaults when they are not strings. Inside nested values only balanced
/// brackets and well-formed strings are checked.
///
/// Returns an empty string on success, otherwise a diagnostic.
std::string ParseReply(const std::string& json, Reply& reply);

/// Parse a reply's status. Returns false unless ParseReply accepts the reply
/// and it has a `status`. `message` is filled when the status is not "ok".
bool ParseStatusReply(const std::string& json,
                      std::string& status,
                      std::string& message);

/// Parse initialize reply fields. False (and default metadata) if ParseReply
/// rejects the reply.
bool ParseInitializeReply(const std::string& json, ExternalMeta& meta);
/// Empty on success, otherwise a diagnostic for the initialize handshake.
std::string VersionReplyError(const std::string& json);
/// The same check for a reply ParseReply has accepted.
std::string VersionReplyError(const Reply& reply);

/// Parse an evaluate reply's `out` array. False unless ParseReply accepts the
/// reply and it has `out`.
bool ParseEvaluateReply(const std::string& json, std::vector<double>& out);

/// Encode a double array as a JSON array string.
std::string EncodeDoubleArray(const std::vector<double>& values);

/// Encode a string array as a JSON array of quoted strings.
std::string EncodeStringArray(const std::vector<std::string>& values);

/// Decode a JSON array of numbers from a substring starting at '['. Elements
/// follow the JSON number grammar, or are NaN, Infinity or -Infinity.
bool DecodeDoubleArray(const std::string& json, size_t start,
                       std::vector<double>& out, size_t& end_pos);

/// Minimal escape of a string for JSON (quotes and backslashes).
std::string JsonEscape(const std::string& s);

/// Decode a JSON string literal starting at the opening quote `json[start]`.
/// Handles all JSON escapes (\n, \t, \", \\, \uXXXX incl. surrogate pairs →
/// UTF-8). On success `end_pos` is one past the closing quote.
bool DecodeJsonString(const std::string& json, size_t start,
                      std::string& value, size_t& end_pos);

/// Extract a string value for top-level key "key" of a reply that the
/// ParseReply walker accepts.
bool ExtractStringField(const std::string& json, const char* key,
                        std::string& value);

/// Extract a JSON array of strings for key "key". Returns false if the key is
/// absent or the array is malformed (values is then empty or partial).
bool ExtractStringArrayField(const std::string& json, const char* key,
                             std::vector<std::string>& values);

/// Extract a JSON integer for top-level key "key" (same walker).
bool ExtractIntField(const std::string& json, const char* key, int& value);

/// Extract a finite JSON number for top-level key "key" (same walker).
bool ExtractDoubleField(const std::string& json, const char* key, double& value);

}  // namespace protocol
}  // namespace external
}  // namespace seastack

#endif  // SEASTACK_EXTERNAL_PROTOCOL_H
