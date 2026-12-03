#ifndef ECMC_PLC_WRITE_MAILBOX_H
#define ECMC_PLC_WRITE_MAILBOX_H
#include <atomic>
#include <cmath>
#include <mutex>

// Single producer slot, serialized outside RT. Target lifetime must be
// protected by the caller until close() returns and the RT loop has stopped.
namespace ecmcPlcWrite {
static_assert(ATOMIC_INT_LOCK_FREE == 2, "PLC writes require lock-free atomics");
class Mailbox {
public:
  enum State { Idle, Pending, Applying, Applied, Cancelled };
  int lastToken() {
    std::lock_guard<std::mutex> guard(mutex_);
    return token_;
  }
  void open() {
    std::lock_guard<std::mutex> guard(mutex_);
    accepting_ = true;
  }
  void close() {
    std::lock_guard<std::mutex> guard(mutex_);
    accepting_ = false;
    int expected = Pending;
    state_.compare_exchange_strong(expected, Cancelled, std::memory_order_acq_rel);
  }
  // Resolver executes only under the non-RT admission lock. It must return
  // a validated, stable scalar pointer or nullptr.
  template<class Resolver>
  bool submit(int token, double value, Resolver resolve) {
    if (token <= 0 || !std::isfinite(value)) return false;
    std::lock_guard<std::mutex> guard(mutex_);
    if (!accepting_ || token <= token_) return false;
    const int state = state_.load(std::memory_order_acquire);
    if (state == Pending || state == Applying) return false;
    double* target = resolve();
    if (!target) return false;
    target_ = target;
    value_ = value;
    token_ = token;
    state_.store(Pending, std::memory_order_release);
    return true;
  }
  State status(int token) {
    std::lock_guard<std::mutex> guard(mutex_);
    return token == token_ && token > 0 ?
      static_cast<State>(state_.load(std::memory_order_acquire)) : Idle;
  }
  // Only the cyclic thread calls this. One atomic load on idle cycles.
  void apply() noexcept {
    if (state_.load(std::memory_order_acquire) != Pending) return;
    int expected = Pending;
    if (!state_.compare_exchange_strong(expected, Applying,
                                        std::memory_order_acquire)) return;
    *target_ = value_;
    state_.store(Applied, std::memory_order_release);
  }
private:
  std::mutex mutex_;
  bool accepting_ = false;
  std::atomic<int> state_{Idle};
  int token_ = 0;
  double* target_ = nullptr;
  double value_ = 0;
};
}
#endif
