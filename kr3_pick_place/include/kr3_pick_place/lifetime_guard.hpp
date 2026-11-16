// LifetimeGuard - makes `[this]` callbacks safe when the owning object is destroyed while an
// executor in another thread is still spinning.
//
// Each callback runs under guard.run([&]{ ... }) which holds the guard's mutex and skips the
// body once the owner is shutting down. The owner calls guard.shutdown() first thing in its
// destructor: that waits for an in-flight callback to finish and disables all later ones, so no
// callback can ever touch a destroyed member. Callbacks of one owner are serialised (they are
// short: copy a message, append a sample).
#pragma once

#include <memory>
#include <mutex>

namespace kr3_pick_place
{

class LifetimeGuard
{
public:
  LifetimeGuard() : state_(std::make_shared<State>()) {}

  // Wrap a callback body. Returns false if the owner is already shutting down.
  template <typename F>
  bool run(F && body) const
  {
    std::lock_guard<std::mutex> lk(state_->m);
    if (!state_->alive) return false;
    body();
    return true;
  }

  // Call at the start of the owner's destructor (idempotent).
  void shutdown()
  {
    std::lock_guard<std::mutex> lk(state_->m);
    state_->alive = false;
  }

  // Shared handle for lambdas: capture `g = guard.handle()` and call g.run(...).
  LifetimeGuard handle() const { return *this; }

private:
  struct State
  {
    std::mutex m;
    bool alive{true};
  };
  std::shared_ptr<State> state_;
};

}  // namespace kr3_pick_place
