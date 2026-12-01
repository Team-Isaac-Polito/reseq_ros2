#include <array>
#include <cstdint>
#include <cstring>
#include "gtest/gtest.h"
#include "reseq_hardware/payload_codec.hpp"

using reseq_hardware::FieldDataType;
using reseq_hardware::decode_value;
using reseq_hardware::encode_value;

TEST(PayloadCodec, parses_data_types_and_sizes)
{
  EXPECT_EQ(reseq_hardware::parse_data_type("uint16"), FieldDataType::UINT16);
  EXPECT_EQ(reseq_hardware::parse_data_type("unknown"), FieldDataType::UNKNOWN);
  EXPECT_EQ(reseq_hardware::data_type_size(FieldDataType::UINT16), 2u);
  EXPECT_EQ(reseq_hardware::data_type_size(FieldDataType::UNKNOWN), 0u);
}

TEST(PayloadCodec, encodes_and_decodes_values)
{
  std::array<uint8_t, 8> payload{};

  ASSERT_TRUE(encode_value(payload.data(), 1, FieldDataType::INT16, -1234));
  EXPECT_EQ(decode_value(payload.data(), 1, FieldDataType::INT16), -1234);

  ASSERT_TRUE(encode_value(payload.data(), 4, FieldDataType::FLOAT32, 1.25));
  EXPECT_FLOAT_EQ(decode_value(payload.data(), 4, FieldDataType::FLOAT32), 1.25f);
}

TEST(PayloadCodec, rounds_and_saturates_integer_values)
{
  std::array<uint8_t, 4> payload{};

  ASSERT_TRUE(encode_value(payload.data(), 0, FieldDataType::INT8, 1.6));
  EXPECT_EQ(decode_value(payload.data(), 0, FieldDataType::INT8), 2);

  ASSERT_TRUE(encode_value(payload.data(), 1, FieldDataType::INT8, 1000));
  EXPECT_EQ(decode_value(payload.data(), 1, FieldDataType::INT8), 127);

  ASSERT_TRUE(encode_value(payload.data(), 2, FieldDataType::INT8, -1000));
  EXPECT_EQ(decode_value(payload.data(), 2, FieldDataType::INT8), -128);
}

TEST(PayloadCodec, bitmask_updates_preserve_other_bits)
{
  std::array<uint8_t, 2> payload{};
  const uint16_t initial = 0xA000;
  std::memcpy(payload.data(), &initial, sizeof(initial));

  ASSERT_TRUE(encode_value(payload.data(), 0, FieldDataType::UINT16, 1, 0x000C));
  EXPECT_EQ(decode_value(payload.data(), 0, FieldDataType::UINT16, 0x000C), 1.0);

  uint16_t encoded = 0;
  std::memcpy(&encoded, payload.data(), sizeof(encoded));
  EXPECT_EQ(encoded, 0xA00C);

  ASSERT_TRUE(encode_value(payload.data(), 0, FieldDataType::UINT16, 0, 0x000C));
  std::memcpy(&encoded, payload.data(), sizeof(encoded));
  EXPECT_EQ(encoded, initial);
}
