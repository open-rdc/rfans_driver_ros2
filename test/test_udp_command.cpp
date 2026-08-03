#include <gtest/gtest.h>

#include <array>
#include <cstddef>

#include "rfans_driver/udp_command.hpp"

TEST(UdpCommand, PadsShortCommandsWithZeros)
{
  std::array<unsigned char, 8> command{0xA5, 0x46, 0x0F, 0x40, 0xF7, 0x00, 0x00, 0x00};
  std::array<unsigned char, 18> temporary_buffer{};
  int size = static_cast<int>(command.size());

  unsigned char * send_buffer = rfans_driver::prepare_udp_command_buffer(
    command.data(), size, temporary_buffer);

  EXPECT_EQ(send_buffer, temporary_buffer.data());
  EXPECT_EQ(size, 18);
  for (std::size_t index = 0; index < command.size(); ++index) {
    EXPECT_EQ(send_buffer[index], command[index]);
  }
  for (std::size_t index = command.size(); index < temporary_buffer.size(); ++index) {
    EXPECT_EQ(send_buffer[index], 0);
  }
}

TEST(UdpCommand, SendsFullSizeBuffersDirectly)
{
  std::array<unsigned char, 18> command{};
  std::array<unsigned char, 18> temporary_buffer{};
  int size = static_cast<int>(command.size());

  unsigned char * send_buffer = rfans_driver::prepare_udp_command_buffer(
    command.data(), size, temporary_buffer);

  EXPECT_EQ(send_buffer, command.data());
  EXPECT_EQ(size, 18);
}
