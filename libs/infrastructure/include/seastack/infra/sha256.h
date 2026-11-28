/*********************************************************************
 * @file  sha256.h
 * @brief SHA-256 digest (FIPS 180-4) of a byte string.
 *
 * Used for provenance digests in results files: the digest of the exact
 * bytes stored, so that it can be checked with standard tools such as
 * `sha256sum` or Python's hashlib.
 *********************************************************************/
#ifndef SEASTACK_INFRA_SHA256_H
#define SEASTACK_INFRA_SHA256_H

#include <string>

namespace seastack::infra {

/// Name written next to digests produced by Sha256Hex().
inline constexpr const char* kSha256AlgorithmName = "SHA-256";

/// SHA-256 of `bytes` (taken as raw octets) as 64 lowercase hexadecimal digits.
std::string Sha256Hex(const std::string& bytes);

}  // namespace seastack::infra

#endif  // SEASTACK_INFRA_SHA256_H
