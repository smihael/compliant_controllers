#pragma once
#include <control/ControlCommand.hpp>
#include <control/ControlStates.hpp>
#include <compliant_controllers/compliance_frame.hpp>
#include <array>
#include <cstdint>
#include <mutex>

namespace compliant_controllers {
// An empty name means the configured pivot. Fixed storage keeps the step
// and snapshot paths free of frame-name allocations.
struct CommandPivot {
  std::array<char, 256> name{};
  ComplianceFrame frame;
};

struct ControllerInputSnapshot {
  CommandPivot pivot;
  control::ControlCommand command;
  control::ControllerState state;
  std::int64_t stamp_ns{0};
  int clock_type{0};
  std::uint64_t sequence{0};
  double period{0.0};
  explicit ControllerInputSnapshot(std::size_t n = 0) : command(n), state(n) {}
};

// One RT writer, any number of non-RT readers. The writer NEVER waits for a reader.
// Storage is sized during configure. The service may receive an older coherent
// sample if its copy overlaps an update; sequence and timestamp expose that age.
class ControllerInputSnapshotBuffer {
 public:
  void initialize(std::size_t n) {
    std::lock_guard<std::mutex> lock(mutex_);
    sample_ = ControllerInputSnapshot(n);
    available_ = false;
    sequence_ = 0;
  }
  void invalidate() {
    std::lock_guard<std::mutex> lock(mutex_);
    available_ = false;
  }
  bool tryPublish(const control::ControlCommand& command,
                  const control::ControllerState& state,
                  std::int64_t stamp_ns, int clock_type, double period,
                  const CommandPivot& pivot = {}) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return false;
    sample_.command = command;
    sample_.pivot = pivot;
    sample_.state = state;
    sample_.stamp_ns = stamp_ns;
    sample_.clock_type = clock_type;
    sample_.period = period;
    sample_.sequence = ++sequence_;
    available_ = true;
    return true;
  }
  bool copy(ControllerInputSnapshot& destination) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!available_) return false;
    destination = sample_;
    return true;
  }
 private:
  mutable std::mutex mutex_;
  ControllerInputSnapshot sample_;
  bool available_{false};
  std::uint64_t sequence_{0};
};
}  // namespace compliant_controllers
