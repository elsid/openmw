#include <components/esm3/esmwriter.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <random>
#include <sstream>
#include <tuple>

namespace ESM
{
    namespace
    {
        using namespace ::testing;

        struct Esm3EsmWriterTest : public Test
        {
            std::minstd_rand mRandom;
            std::uniform_int_distribution<short> mRefIdDistribution{ 'a', 'z' };

            std::string generateRandomString(std::size_t size)
            {
                std::string result;
                std::generate_n(
                    std::back_inserter(result), size, [&] { return static_cast<char>(mRefIdDistribution(mRandom)); });
                return result;
            }
        };

        TEST_F(Esm3EsmWriterTest, saveShouldThrowExceptionOnWhenTruncatingHeaderStrings)
        {
            const std::string author = generateRandomString(33);
            const std::string description = generateRandomString(257);

            std::stringstream stream;

            ESMWriter writer;
            writer.setAuthor(author);
            writer.setDescription(description);
            writer.setFormatVersion(MaxLimitedSizeStringsFormatVersion);
            EXPECT_THROW(writer.save(stream), std::runtime_error);
        }

        TEST_F(Esm3EsmWriterTest, writeFixedStringShouldThrowExceptionOnTruncate)
        {
            std::stringstream stream;

            ESMWriter writer;
            writer.setFormatVersion(MaxLimitedSizeStringsFormatVersion);
            writer.save(stream);
            EXPECT_THROW(writer.writeMaybeFixedSizeString(generateRandomString(33), 32), std::runtime_error);
        }

        struct Esm3EsmWriterRefIdSizeTest : TestWithParam<std::pair<RefId, std::size_t>>
        {
        };

        // If this test failed probably there is a change in RefId format and CurrentSaveGameFormatVersion should be
        // incremented, current version should be handled.
        TEST_P(Esm3EsmWriterRefIdSizeTest, writeHRefIdShouldProduceCertainNumberOfBytes)
        {
            const auto [refId, size] = GetParam();

            std::ostringstream stream;

            {
                ESMWriter writer;
                writer.setFormatVersion(CurrentSaveGameFormatVersion);
                writer.save(stream);
                writer.writeHRefId(refId);
            }

            EXPECT_EQ(stream.str().size(), size);
        }

        const std::vector<std::pair<RefId, std::size_t>> refIdSizes = {
            { RefId(), 57 },
            { RefId::stringRefId(std::string(32, 'a')), 89 },
            { RefId::formIdRefId({ 0x1f, 0 }), 65 },
            { RefId::generated(0x1f), 65 },
            { RefId::index(REC_INGR, 0x1f), 65 },
            { RefId::esm3ExteriorCell(-42, 42), 65 },
        };

        INSTANTIATE_TEST_SUITE_P(RefIds, Esm3EsmWriterRefIdSizeTest, ValuesIn(refIdSizes));

        template <class F>
        std::string writeWith(F&& f, bool inRecord)
        {
            std::ostringstream stream;
            ESMWriter writer;
            writer.setFormatVersion(CurrentSaveGameFormatVersion);
            writer.save(stream);
            if (inRecord)
                writer.startRecord("TEST");
            f(writer);
            if (inRecord)
                writer.endRecord("TEST");
            return stream.str();
        }

        struct Esm3EsmWriterSubRecordTest : TestWithParam<bool>
        {
        };

        TEST_P(Esm3EsmWriterSubRecordTest, writeHNTShouldWriteSameAsOpenedSubRecord)
        {
            const std::uint32_t value = 0x01020304;
            const std::string expected = writeWith(
                [&](ESMWriter& writer) {
                    writer.startSubRecord("DATA");
                    writer.writeT(value);
                    writer.endRecord("DATA");
                },
                GetParam());
            EXPECT_EQ(writeWith([&](ESMWriter& writer) { writer.writeHNT("DATA", value); }, GetParam()), expected);
        }

        TEST_P(Esm3EsmWriterSubRecordTest, writeHNTWithArrayShouldWriteSameAsOpenedSubRecord)
        {
            const float values[3] = { 1, 2, 3 };
            const std::string expected = writeWith(
                [&](ESMWriter& writer) {
                    writer.startSubRecord("DATA");
                    writer.writeT(values);
                    writer.endRecord("DATA");
                },
                GetParam());
            EXPECT_EQ(writeWith([&](ESMWriter& writer) { writer.writeHNT("DATA", values); }, GetParam()), expected);
        }

        TEST_P(Esm3EsmWriterSubRecordTest, writeHNTWithSizeShouldWriteSameAsOpenedSubRecord)
        {
            const std::uint64_t value = 0x0102030405060708;
            const std::string expected = writeWith(
                [&](ESMWriter& writer) {
                    writer.startSubRecord("DATA");
                    writer.writeT(value, 4);
                    writer.endRecord("DATA");
                },
                GetParam());
            EXPECT_EQ(writeWith([&](ESMWriter& writer) { writer.writeHNT("DATA", value, 4); }, GetParam()), expected);
        }

        INSTANTIATE_TEST_SUITE_P(InRecordOrNot, Esm3EsmWriterSubRecordTest, Values(true, false));

        struct Esm3EsmWriterRefIdSubRecordTest : TestWithParam<std::tuple<RefId, bool>>
        {
        };

        TEST_P(Esm3EsmWriterRefIdSubRecordTest, writeHNRefIdShouldWriteSameAsOpenedSubRecord)
        {
            const auto [refId, inRecord] = GetParam();
            const std::string expected = writeWith(
                [&](ESMWriter& writer) {
                    writer.startSubRecord("NAME");
                    writer.writeHRefId(refId);
                    writer.endRecord("NAME");
                },
                inRecord);
            EXPECT_EQ(writeWith([&](ESMWriter& writer) { writer.writeHNRefId("NAME", refId); }, inRecord), expected);
        }

        TEST_P(Esm3EsmWriterRefIdSubRecordTest, writeMaybeFixedSizeRefIdShouldWriteSizedStringWithSize)
        {
            const auto [refId, inRecord] = GetParam();
            const std::string written
                = writeWith([&](ESMWriter& writer) { writer.writeMaybeFixedSizeRefId(refId, 32); }, inRecord);
            const std::string unsized = writeWith([&](ESMWriter& writer) { writer.writeHRefId(refId); }, inRecord);
            const std::size_t extra = refId.is<StringRefId>() ? sizeof(StringSizeType) : 0;
            EXPECT_EQ(written.size(), unsized.size() + extra);
        }

        INSTANTIATE_TEST_SUITE_P(RefIds, Esm3EsmWriterRefIdSubRecordTest,
            Combine(Values(RefId(), RefId::stringRefId("Some id"), RefId::formIdRefId({ 0x1f, 0 }),
                        RefId::generated(0x1f), RefId::index(REC_INGR, 0x1f), RefId::esm3ExteriorCell(-42, 42)),
                Values(true, false)));
    }
}
