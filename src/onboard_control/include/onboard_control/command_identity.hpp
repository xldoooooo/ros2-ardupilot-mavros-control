/** @file command_identity.hpp
 * @brief Value shared by independent flight and maintenance command lifecycles.
 */
#pragma once

#include <cstdint>
#include <string>

namespace onboard_control
{
struct CommandIdentity
{
  std::string source;
  std::uint64_t sequence{0};
  std::string name;
  std::uint64_t lease_generation{};  // Local grant for deferred operations, never sent on the wire.
};
}  // namespace onboard_control
