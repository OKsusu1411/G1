// SHA-256 (FIPS 180-4), used to refuse a policy file that is not the configured one.
#pragma once

#include <string>

namespace g1 {
std::string sha256(const std::string& data);  // lowercase hex
}
