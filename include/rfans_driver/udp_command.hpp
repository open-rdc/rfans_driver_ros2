#pragma once

#include <algorithm>
#include <array>
#include <cstddef>

namespace rfans_driver
{

template<std::size_t BufferSize>
unsigned char * prepare_udp_command_buffer(
  unsigned char * data, int & size, std::array<unsigned char, BufferSize> & temporary_buffer)
{
  if (data != nullptr && size > 0 && static_cast<std::size_t>(size) < temporary_buffer.size()) {
    std::copy_n(data, static_cast<std::size_t>(size), temporary_buffer.begin());
    size = static_cast<int>(temporary_buffer.size());
    return temporary_buffer.data();
  }

  return data;
}

}  // namespace rfans_driver
