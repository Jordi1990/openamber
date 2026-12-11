#pragma once

/*
 * Small mbedTLS 3.x / 4.x compatibility helpers.
 *
 * ESP-IDF 5.x ships mbedTLS 3.x; ESP-IDF 6.x ships mbedTLS 4.x where the
 * legacy crypto APIs (sha1, ecp, ctr_drbg, RNG callbacks) moved behind PSA
 * Crypto (TF-PSA-Crypto).  PSA is initialised by ESP-IDF at system start.
 */

#include <cstddef>
#include <cstdint>

#include "mbedtls/build_info.h"

#if MBEDTLS_VERSION_MAJOR >= 4
#define EEBUS_MBEDTLS_PSA 1
#include "psa/crypto.h"
#else
#define EEBUS_MBEDTLS_PSA 0
#include "mbedtls/sha1.h"
#endif

namespace esphome {
namespace eebus {

// Computes SHA-1 of `input`; `out` must hold 20 bytes.
inline bool eebus_sha1(const uint8_t *input, size_t len, uint8_t *out) {
#if EEBUS_MBEDTLS_PSA
  size_t out_len = 0;
  return psa_hash_compute(PSA_ALG_SHA_1, input, len, out, 20, &out_len) == PSA_SUCCESS &&
         out_len == 20;
#else
  return mbedtls_sha1(input, len, out) == 0;
#endif
}

}  // namespace eebus
}  // namespace esphome
