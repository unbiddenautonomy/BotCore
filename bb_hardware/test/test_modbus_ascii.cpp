#include <gtest/gtest.h>

#include "bb_hardware/modbus_ascii.hpp"

namespace mb = bb_hardware::modbus_ascii;

TEST(ModbusAscii, EncodesAWriteLikeRhinosLibrary)
{
  // Run forward (257) on slave 7: the frame Rhino's Arduino library sends.
  EXPECT_EQ(mb::encode(7, mb::kWriteSingleRegister, 2, 257), ":070600020101EF\r\n");
  EXPECT_EQ(mb::encode(7, mb::kReadHoldingRegisters, 20, 2), ":070300140002E0\r\n");
}

TEST(ModbusAscii, DecodesAReadReply)
{
  const auto frame = mb::decode(":070304FFFEFFFFF7\r\n");
  ASSERT_TRUE(frame);
  EXPECT_EQ(frame->slave, 7);
  EXPECT_EQ(frame->function, mb::kReadHoldingRegisters);
  const auto words = mb::registers(*frame, 2);
  ASSERT_TRUE(words);
  EXPECT_EQ((*words)[0], 0xFFFE);
  EXPECT_EQ((*words)[1], 0xFFFF);
}

TEST(ModbusAscii, AcceptsLowerCaseAndNoLineEnd)
{
  EXPECT_TRUE(mb::decode(":070304fffeffffF7"));
}

TEST(ModbusAscii, RejectsBadFrames)
{
  EXPECT_FALSE(mb::decode(":070304FFFEFFFFF8\r\n"));  // wrong LRC
  EXPECT_FALSE(mb::decode("070304FFFEFFFFF7\r\n"));   // no colon
  EXPECT_FALSE(mb::decode(":0703G4FFFEFFFFF7\r\n"));  // not hex
  EXPECT_FALSE(mb::decode(":07030\r\n"));             // odd length
  EXPECT_FALSE(mb::decode(":07F9\r\n"));              // too short
}

TEST(ModbusAscii, ExceptionRepliesCarryNoRegisters)
{
  // Function 0x83 with exception code 2 (illegal address).
  const mb::Frame frame{7, 0x83, {2}};
  EXPECT_FALSE(mb::registers(frame, 1));
}

TEST(ModbusAscii, RejectsAReplyOfTheWrongLength)
{
  const auto frame = mb::decode(":070304FFFEFFFFF7");
  ASSERT_TRUE(frame);
  EXPECT_FALSE(mb::registers(*frame, 1));
}
