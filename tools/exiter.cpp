#include "exiter.hpp"

#include <csignal>
#include <stdexcept>

namespace tools
{
// 信号处理函数中只能安全访问 volatile sig_atomic_t，普通 bool 属未定义行为。
volatile std::sig_atomic_t exit_ = 0;
bool exiter_inited_ = false;

Exiter::Exiter()
{
  if (exiter_inited_) throw std::runtime_error("Multiple Exiter instances!");
  std::signal(SIGINT, [](int) { exit_ = 1; });
  exiter_inited_ = true;
}

bool Exiter::exit() const { return exit_ != 0; }

}  // namespace tools