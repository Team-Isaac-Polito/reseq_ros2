#include <gtest/gtest.h>

#include <stdint.h>
#include <array>
#include <cmath>
#include <limits>

#include "reseq_hardware/payload_codec.hpp"

using reseq_hardware::FieldDataType;
using reseq_hardware::data_type_size;
using reseq_hardware::decode_value;
using reseq_hardware::encode_value;
using reseq_hardware::parse_data_type;

using Payload = std::array<uint8_t, 8>;

TEST(PayloadCodec, ParsesEveryDataType)
{
  EXPECT_EQ(parse_data_type("float32"), FieldDataType::FLOAT32);
  EXPECT_EQ(parse_data_type("int8"), FieldDataType::INT8);
  EXPECT_EQ(parse_data_type("uint8"), FieldDataType::UINT8);
  EXPECT_EQ(parse_data_type("int16"), FieldDataType::INT16);
  EXPECT_EQ(parse_data_type("uint16"), FieldDataType::UINT16);
  EXPECT_EQ(parse_data_type("int32"), FieldDataType::INT32);
  EXPECT_EQ(parse_data_type("uint32"), FieldDataType::UINT32);
  EXPECT_EQ(parse_data_type("double"), FieldDataType::UNKNOWN);
  EXPECT_EQ(parse_data_type(""), FieldDataType::UNKNOWN);
}

TEST(PayloadCodec, DataTypeSizes)
{
  EXPECT_EQ(data_type_size(FieldDataType::INT8), 1u);
  EXPECT_EQ(data_type_size(FieldDataType::UINT8), 1u);
  EXPECT_EQ(data_type_size(FieldDataType::INT16), 2u);
  EXPECT_EQ(data_type_size(FieldDataType::UINT16), 2u);
  EXPECT_EQ(data_type_size(FieldDataType::INT32), 4u);
  EXPECT_EQ(data_type_size(FieldDataType::UINT32), 4u);
  EXPECT_EQ(data_type_size(FieldDataType::FLOAT32), 4u);
  EXPECT_EQ(data_type_size(FieldDataType::UNKNOWN), 0u);
}

TEST(PayloadCodec, Float32IsLittleEndian)
{
  Payload data{};
  ASSERT_TRUE(encode_value(data.data(), 0, FieldDataType::FLOAT32, 1.0));
  // IEEE-754 1.0f = 0x3F800000, little-endian on the wire
  EXPECT_EQ(data[0], 0x00);
  EXPECT_EQ(data[1], 0x00);
  EXPECT_EQ(data[2], 0x80);
  EXPECT_EQ(data[3], 0x3F);
  EXPECT_FLOAT_EQ(decode_value(data.data(), 0, FieldDataType::FLOAT32), 1.0f);
}

TEST(PayloadCodec, IntegersAreLittleEndianAtOffset)
{
  Payload data{};
  ASSERT_TRUE(encode_value(data.data(), 2, FieldDataType::UINT16, 0x1234));
  EXPECT_EQ(data[0], 0x00);
  EXPECT_EQ(data[1], 0x00);
  EXPECT_EQ(data[2], 0x34);
  EXPECT_EQ(data[3], 0x12);
  EXPECT_EQ(data[4], 0x00);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 2, FieldDataType::UINT16), 0x1234);
}

TEST(PayloadCodec, RoundTripsEveryType)
{
  struct Case
  {
    FieldDataType type;
    double value;
  };
  const Case cases[] = {
    {FieldDataType::INT8, -100},
    {FieldDataType::UINT8, 200},
    {FieldDataType::INT16, -30000},
    {FieldDataType::UINT16, 60000},
    {FieldDataType::INT32, -2000000000},
    {FieldDataType::UINT32, 4000000000.0},
    {FieldDataType::FLOAT32, -3.5},
  };
  for (const auto & c : cases) {
    Payload data{};
    ASSERT_TRUE(encode_value(data.data(), 0, c.type, c.value));
    EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, c.type), c.value);
  }
}

TEST(PayloadCodec, IntegersRoundToNearest)
{
  Payload data{};
  encode_value(data.data(), 0, FieldDataType::INT16, 12.6);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::INT16), 13);
  encode_value(data.data(), 0, FieldDataType::INT16, -12.6);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::INT16), -13);
}

TEST(PayloadCodec, IntegersSaturateInsteadOfWrapping)
{
  Payload data{};
  encode_value(data.data(), 0, FieldDataType::UINT8, 300);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::UINT8), 255);
  encode_value(data.data(), 0, FieldDataType::UINT8, -5);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::UINT8), 0);
  encode_value(data.data(), 0, FieldDataType::INT8, 1000);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::INT8), 127);
  encode_value(data.data(), 0, FieldDataType::INT8, -1000);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::INT8), -128);
  encode_value(data.data(), 0, FieldDataType::INT16, 1e9);
  EXPECT_DOUBLE_EQ(
    decode_value(data.data(), 0, FieldDataType::INT16), std::numeric_limits<int16_t>::max());
}

TEST(PayloadCodec, EncodingDoesNotTouchNeighbouringBytes)
{
  Payload data;
  data.fill(0xAA);
  encode_value(data.data(), 3, FieldDataType::UINT16, 0);
  EXPECT_EQ(data[2], 0xAA);
  EXPECT_EQ(data[3], 0x00);
  EXPECT_EQ(data[4], 0x00);
  EXPECT_EQ(data[5], 0xAA);
}

TEST(PayloadCodec, BitmaskFieldsShareOneWord)
{
  // TORQUE_ENABLE_DISABLE style bitfield: several flags in the same uint8
  Payload data{};
  ASSERT_TRUE(encode_value(data.data(), 0, FieldDataType::UINT8, 1.0, 0x04));  // bit 2
  ASSERT_TRUE(encode_value(data.data(), 0, FieldDataType::UINT8, 1.0, 0x08));  // bit 3
  EXPECT_EQ(data[0], 0x0C);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::UINT8, 0x04), 1.0);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::UINT8, 0x08), 1.0);

  // Clearing one flag preserves the others
  ASSERT_TRUE(encode_value(data.data(), 0, FieldDataType::UINT8, 0.0, 0x04));
  EXPECT_EQ(data[0], 0x08);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::UINT8, 0x04), 0.0);
  EXPECT_DOUBLE_EQ(decode_value(data.data(), 0, FieldDataType::UINT8, 0x08), 1.0);
}

TEST(PayloadCodec, BitmaskAnyNonZeroValueSetsTheFlag)
{
  Payload data{};
  encode_value(data.data(), 0, FieldDataType::UINT16, -0.5, 0x0100);
  EXPECT_EQ(data[0], 0x00);
  EXPECT_EQ(data[1], 0x01);
}

TEST(PayloadCodec, RejectsUnsupportedEncodings)
{
  Payload data{};
  EXPECT_FALSE(encode_value(data.data(), 0, FieldDataType::FLOAT32, 1.0, 0x01));
  EXPECT_FALSE(encode_value(data.data(), 0, FieldDataType::UNKNOWN, 1.0));
  EXPECT_FALSE(encode_value(data.data(), 0, FieldDataType::UNKNOWN, 1.0, 0x01));
  for (auto b : data) {
    EXPECT_EQ(b, 0x00);
  }
  EXPECT_TRUE(std::isnan(decode_value(data.data(), 0, FieldDataType::UNKNOWN)));
}
