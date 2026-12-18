/**
 * @file cpp_bytes_stream.cc
 * End-to-end example demonstrating variable-length byte streams,
 * writer-side zero-copy Loan + shrink-on-send, and EventLoop::SubscribeBytes().
 */

#include <uorb/bytes.h>
#include <uorb/event_loop.h>

#include <cstdio>
#include <cstring>

ORB_DECLARE_BYTES(telemetry_frame);
ORB_DEFINE_BYTES(telemetry_frame, 512);

int main() {
  uorb::EventLoop loop;
  int received = 0;

  auto tok = loop.SubscribeBytes<uorb::msg::telemetry_frame>(
      [&](const void *data, size_t len) {
        ++received;
        std::printf("[bytes] frame #%d (%zu B): %.*s\n", received, len,
                    static_cast<int>(len), static_cast<const char *>(data));
      },
      0u, uorb::ConsumePolicy::kDrainAll);

  uorb::BytesPublication<uorb::msg::telemetry_frame> pub;

  // 1) Direct copy publish.
  const char *msg1 = "HELLO_BYTES";
  (void)pub.Publish(msg1, std::strlen(msg1));

  // 2) Zero-copy Loan (reserve worst-case 128 B, serialize directly, shrink to actual length).
  uorb::BytesLoan loan;
  if (pub.Loan(128u, &loan) == ORB_OK) {
    int written = std::snprintf(static_cast<char *>(loan.data()), loan.capacity(),
                                "LOAN_SEQ=%d,STATUS=OK", 42);
    if (written > 0 && static_cast<size_t>(written) <= loan.capacity()) {
      (void)loan.Send(static_cast<size_t>(written));
    } else {
      loan.Cancel();
    }
  }

  // 3) Aborted Loan (RAII destructor auto-cancels without publishing or wasting ring space).
  {
    uorb::BytesLoan aborted;
    if (pub.Loan(64u, &aborted) == ORB_OK) {
      std::memcpy(aborted.data(), "NEVER_SENT", 10u);
    }
  }

  loop.RunOnce(100);
  loop.Unsubscribe(tok);
  return (received == 2) ? 0 : 1;
}
