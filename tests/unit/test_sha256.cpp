/*********************************************************************
 * @file  test_sha256.cpp
 * @brief SHA-256 against published and independently computed digests.
 *
 *   1. FIPS 180-4 / NIST CSRC example messages ("", "abc", the 448- and
 *      896-bit messages, one million 'a').
 *   2. Padding boundaries (55..65, 119, 120, 128 bytes) and raw bytes
 *      (CR, NUL, 0xFF), against Python hashlib.sha256.
 *********************************************************************/
#include <seastack/infra/sha256.h>

#include <iostream>
#include <string>
#include <utility>
#include <vector>

using seastack::infra::Sha256Hex;

namespace {

/// Deterministic bytes (i * 7 + 3) mod 256, the generator used for the hashlib values.
std::string PatternBytes(std::size_t n) {
    std::string s(n, '\0');
    for (std::size_t i = 0; i < n; ++i) s[i] = static_cast<char>((i * 7 + 3) % 256);
    return s;
}

}  // namespace

int main() {
    std::vector<std::pair<std::string, std::string>> cases = {
        {"", "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"},
        {"abc", "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"},
        {"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
         "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"},
        {"abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu",
         "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1"},
        {std::string(1000000, 'a'), "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0"},
        {PatternBytes(55), "e7313d333c272e639f790978283f9eb392e843d0f29b7016828bb1daa4aac70b"},
        {PatternBytes(56), "4324d65f3c103567f5589c710bc08f8523f929a9272e3af36fc968e52abc6c27"},
        {PatternBytes(57), "35df609437dcfea3279283ab79fd554e2bf78f8f7ae2de532d8ee300b09e8f73"},
        {PatternBytes(63), "81c80242132f230c3bd41b3e63bbcff16107339549214a99614ff26664625055"},
        {PatternBytes(64), "39e3d7b6b5d075d37d053ad89b24b41bef4f3c29760c84447cab3f3be1882241"},
        {PatternBytes(65), "aacca6ff74fdbb296d165a45cecfa04e5127bc008770fbbdd48006f2d2fae95e"},
        {PatternBytes(119), "9ce7368e4daf32341631b492e80359dc9f594b48453cd0dd5bf0b19279cc177e"},
        {PatternBytes(120), "7836b787757e95e58b3ca5aec90b1b004e8deba1e50e9675af9cabf1a13a04b5"},
        {PatternBytes(128), "d2742f1f4ac6bb7ca2b239ee18402ba8b3f9f8e652d2a72973c2b9ba11c08cf6"},
        {std::string("a: 1\r\nb: \0\xff\r\n", 13), "aad0c0afdab2e644f512913ed3f6075e263666425517e3964e5e5145c627e443"},
    };
    int failed = 0;
    for (const auto& [message, expected] : cases) {
        const std::string got = Sha256Hex(message);
        if (got != expected) {
            ++failed;
            std::cerr << "  FAILED: " << message.size() << "-byte message: got " << got << ", expected " << expected
                      << "\n";
        }
    }
    std::cout << "test_sha256: " << (cases.size() - failed) << " of " << cases.size() << " digests match\n";
    return failed == 0 ? 0 : 1;
}
