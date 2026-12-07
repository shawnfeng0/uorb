/**
 * @file types.h
 * Core error codes, enums, wire-POD helpers, and logging hook for UMX.
 *
 * Compatible with both C11 and C++14 (-fno-exceptions -fno-rtti).
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
#include <type_traits>
extern "C" {
#endif

// ============================================================================
// Error Model (Negative codes; 0 is success)
// ============================================================================

typedef enum {
  UMX_OK = 0,

  // Recoverable runtime states (-1 .. -9)
  UMX_ERR_EMPTY = -1,    /**< No new sample available */
  UMX_ERR_FULL = -2,     /**< Ring/pool full under RejectNew policy */
  UMX_ERR_TIMEOUT = -3,  /**< Operation timed out */
  UMX_ERR_BUSY = -4,     /**< Resource temporarily busy / overloaded */
  UMX_ERR_CANCELED = -5, /**< Wait interrupted or canceled */

  // Hard contract / argument / system errors (-10 .. -29)
  UMX_ERR_INVALID = -10,          /**< Invalid argument or path */
  UMX_ERR_NO_MEM = -11,           /**< Out of memory or SHM space (ENOSPC) */
  UMX_ERR_NOT_FOUND = -12,        /**< Topic/resource does not exist */
  UMX_ERR_EXIST = -13,            /**< Incompatible resource already exists */
  UMX_ERR_PERMISSION = -14,       /**< Permission denied (EACCES/EPERM) */
  UMX_ERR_TYPE_MISMATCH = -15,    /**< Payload size/alignment/type_hash mismatch */
  UMX_ERR_QOS_MISMATCH = -16,     /**< Incompatible channel QoS/mode */
  UMX_ERR_VERSION_MISMATCH = -17, /**< Incompatible SHM protocol version */
  UMX_ERR_CORRUPTED = -18,        /**< SHM header/offset bounds check failed */
  UMX_ERR_UNSUPPORTED = -19,      /**< Feature disabled at build time (e.g. SHM=OFF) */
  UMX_ERR_IO = -20,               /**< Underlying OS I/O or mmap failure */
} umx_err;

/// Convert a umx_err code to a static human-readable string (never NULL).
const char *umx_strerror(umx_err err);

// ============================================================================
// Channel Policy & Metadata Enumerations (1-byte fixed width for SHM ABI)
// ============================================================================

typedef enum {
  UMX_SCOPE_PROCESS = 0,    /**< Intra-process only (Heap/Static) */
  UMX_SCOPE_MACHINE = 1,    /**< Local host SHM only; never exported by bridges */
  UMX_SCOPE_EXPORTABLE = 2, /**< Eligible for export across physical links */
} umx_scope_t;

typedef enum {
  UMX_OVERFLOW_OVERWRITE_OLDEST = 0, /**< Never block publisher; overwrite oldest */
  UMX_OVERFLOW_REJECT_NEW = 1,       /**< Return UMX_ERR_FULL when ring/pool is full */
} umx_overflow_policy_t;

typedef enum {
  UMX_DURABILITY_VOLATILE = 0,        /**< Deliver only samples published after subscribe */
  UMX_DURABILITY_TRANSIENT_LOCAL = 1, /**< Late subscribers immediately see latest sample */
} umx_durability_t;

typedef enum {
  UMX_RETENTION_DEFAULT = 0,      /**< Protect active kStrict subscribers/groups only */
  UMX_RETENTION_AT_LEAST_ONE = 1, /**< Retain every sample until consumed by >= 1 reader */
} umx_retention_policy_t;

typedef enum {
  UMX_DELIVERY_AUTO = 0,        /**< Inherit channel default (kStrict for RejectNew, else kBestEffort) */
  UMX_DELIVERY_BEST_EFFORT = 1, /**< Never backpressures publisher; skips silently if slow */
  UMX_DELIVERY_STRICT = 2,      /**< Must receive every sample; backpressures publisher (UMX_ERR_FULL) */
} umx_delivery_mode_t;

typedef enum {
  UMX_START_AUTO = 0,          /**< Inherit channel durability/retention default */
  UMX_START_FROM_CURRENT = 1,  /**< Start at next newly published sample */
  UMX_START_FROM_LATEST = 2,   /**< Start at latest committed sample (if any) */
  UMX_START_FROM_EARLIEST = 3, /**< Start at oldest sample still retained in ring */
} umx_start_position_t;

typedef enum {
  UMX_ENCODING_RAW_POD = 0,     /**< Native trivially-copyable struct */
  UMX_ENCODING_RAW_BYTES = 1,   /**< Opaque byte buffer / media frame */
  UMX_ENCODING_FLATBUFFERS = 2, /**< FlatBuffers zero-copy payload */
  UMX_ENCODING_PROTOBUF = 3,    /**< Protobuf / Nanopb encoded payload */
  UMX_ENCODING_UMX_POD = 4,     /**< Built-in lightweight binary/TLV codec */
} umx_encoding_t;

enum {
  UMX_FLAG_NONE = 0u,
  UMX_FLAG_KEYFRAME = (1u << 0),   /**< Keyframe / IDR frame for video streams */
  UMX_FLAG_EOS = (1u << 1),        /**< End-of-stream marker */
  UMX_FLAG_REMOTE = (1u << 2),     /**< Injected by cross-link bridge (anti-echo) */
  UMX_FLAG_BIG_ENDIAN = (1u << 3), /**< Payload uses big-endian byte order */
};

// ============================================================================
// Pluggable Silent-by-Default Diagnostic Log Hook (Zero printf in library)
// ============================================================================

typedef enum {
  UMX_LOG_ERROR = 0,
  UMX_LOG_WARN = 1,
  UMX_LOG_INFO = 2,
  UMX_LOG_DEBUG = 3,
} umx_log_level_t;

typedef void (*umx_log_fn)(umx_log_level_t level, const char *msg, void *user_ctx);

/// Install an optional diagnostic log callback (pass NULL to silence).
void umx_set_log_hook(umx_log_fn fn, void *user_ctx);

#ifdef __cplusplus
}  // extern "C"

namespace umx {

enum class Scope : uint8_t {
  kProcess = UMX_SCOPE_PROCESS,
  kMachine = UMX_SCOPE_MACHINE,
  kExportable = UMX_SCOPE_EXPORTABLE,
};

enum class OverflowPolicy : uint8_t {
  kOverwriteOldest = UMX_OVERFLOW_OVERWRITE_OLDEST,
  kRejectNew = UMX_OVERFLOW_REJECT_NEW,
};

enum class Durability : uint8_t {
  kVolatile = UMX_DURABILITY_VOLATILE,
  kTransientLocal = UMX_DURABILITY_TRANSIENT_LOCAL,
};

enum class RetentionPolicy : uint8_t {
  kDefault = UMX_RETENTION_DEFAULT,
  kAtLeastOneConsumed = UMX_RETENTION_AT_LEAST_ONE,
};

enum class DeliveryMode : uint8_t {
  kAuto = UMX_DELIVERY_AUTO,
  kBestEffort = UMX_DELIVERY_BEST_EFFORT,
  kStrict = UMX_DELIVERY_STRICT,
};

enum class StartPosition : uint8_t {
  kAuto = UMX_START_AUTO,
  kFromCurrent = UMX_START_FROM_CURRENT,
  kFromLatest = UMX_START_FROM_LATEST,
  kFromEarliest = UMX_START_FROM_EARLIEST,
};

enum class Encoding : uint8_t {
  kRawPod = UMX_ENCODING_RAW_POD,
  kRawBytes = UMX_ENCODING_RAW_BYTES,
  kFlatBuffers = UMX_ENCODING_FLATBUFFERS,
  kProtobuf = UMX_ENCODING_PROTOBUF,
  kUmxPod = UMX_ENCODING_UMX_POD,
};

/// Compile-time guard verifying a cross-system POD struct has standard layout,
/// trivial copyability, and exact expected wire size (zero unexpected padding).
#define UMX_ASSERT_WIRE_POD(Type, ExpectedBytes)                               \
  static_assert(std::is_trivially_copyable<Type>::value,                       \
                #Type " must be trivially copyable");                          \
  static_assert(std::is_standard_layout<Type>::value,                          \
                #Type " must have standard layout");                           \
  static_assert(sizeof(Type) == (ExpectedBytes),                               \
                #Type " wire size mismatch (check implicit struct padding)")

namespace detail {
void Log(umx_log_level_t level, const char *msg) noexcept;
}  // namespace detail

}  // namespace umx
#endif
