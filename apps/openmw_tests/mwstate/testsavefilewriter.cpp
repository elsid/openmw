#include "apps/openmw/mwstate/savefilewriter.hpp"

#include <components/sceneutil/imageencoder.hpp>
#include <components/testing/util.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace MWState
{
    namespace
    {
        constexpr std::size_t recordHeaderSize = 16;

        std::shared_ptr<SceneUtil::ImageEncoder> makeEncodedImage(std::string_view extension)
        {
            Misc::Image image{
                .mFormat = Misc::PixelFormat::Rgb,
                .mWidth = 2,
                .mHeight = 2,
                .mData = std::vector<std::uint8_t>(2 * 2 * 3, 0x7F),
            };
            auto encoder = std::make_shared<SceneUtil::ImageEncoder>(std::move(image), extension);
            encoder->doWork();
            return encoder;
        }

        SaveFile makeSaveFile(const std::filesystem::path& path)
        {
            SaveFile file;
            file.mPath = path;
            file.mRecords = "prefix|middle|suffix";
            file.mProfileOffset = std::string_view("prefix|").size();
            file.mProfile.mDescription = "description";
            file.mScreenshot = makeEncodedImage("jpg");
            file.mGlobalMapOffset = std::string_view("prefix|middle|").size();
            file.mGlobalMap.mBounds = ESM::GlobalMap::Bounds{ 0, 0, 0, 0 };
            file.mGlobalMapImage = makeEncodedImage("png");
            return file;
        }

        std::string readFile(const std::filesystem::path& path)
        {
            std::ifstream stream(path, std::ios::binary);
            return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
        }

        // Returns the size of the record at the offset with its header
        std::size_t getRecordSize(std::string_view data, std::size_t offset)
        {
            std::uint32_t size = 0;
            std::memcpy(&size, data.data() + offset + 4, sizeof(size));
            return recordHeaderSize + size;
        }

        TEST(MWStateSaveFileWriterTest, shouldInsertRecordsAtTheirOffsets)
        {
            const std::filesystem::path path = TestingOpenMW::currentTestDirPath() / "save.omwsave";
            SaveFileWriter writer(makeSaveFile(path));

            writer.doWork();

            ASSERT_EQ(writer.getError(), std::nullopt);
            const std::string data = readFile(path);
            ASSERT_GE(data.size(), std::string_view("prefix|").size() + recordHeaderSize);
            std::size_t offset = 0;
            EXPECT_EQ(data.substr(offset, 7), "prefix|");
            offset += 7;
            EXPECT_EQ(data.substr(offset, 4), "SAVE");
            offset += getRecordSize(data, offset);
            ASSERT_LE(offset + 7 + recordHeaderSize, data.size());
            EXPECT_EQ(data.substr(offset, 7), "middle|");
            offset += 7;
            EXPECT_EQ(data.substr(offset, 4), "GMAP");
            offset += getRecordSize(data, offset);
            EXPECT_EQ(data.substr(offset), "suffix");
        }

        TEST(MWStateSaveFileWriterTest, profileShouldHaveEncodedScreenshot)
        {
            const std::filesystem::path path = TestingOpenMW::currentTestDirPath() / "save.omwsave";
            SaveFileWriter writer(makeSaveFile(path));

            writer.doWork();

            ASSERT_EQ(writer.getError(), std::nullopt);
            EXPECT_EQ(writer.getProfile().mDescription, "description");
            EXPECT_FALSE(writer.getProfile().mScreenshot.empty());
        }

        TEST(MWStateSaveFileWriterTest, shouldWriteSaveWithoutImageThatFailedToBeEncoded)
        {
            const std::filesystem::path path = TestingOpenMW::currentTestDirPath() / "save.omwsave";
            SaveFile file = makeSaveFile(path);
            file.mScreenshot = makeEncodedImage("not_an_image_format");
            SaveFileWriter writer(std::move(file));

            writer.doWork();

            EXPECT_EQ(writer.getError(), std::nullopt);
            EXPECT_TRUE(writer.getProfile().mScreenshot.empty());
            EXPECT_TRUE(std::filesystem::exists(path));
        }

        TEST(MWStateSaveFileWriterTest, failedWriteShouldKeepExistingSave)
        {
            const std::filesystem::path dir = TestingOpenMW::currentTestDirPath();
            const std::filesystem::path path = dir / "save.omwsave";
            std::ofstream(path, std::ios::binary) << "old save";
            // A non-empty directory where the temporary file is written
            std::filesystem::create_directories(dir / "saving.tmp");
            std::ofstream(dir / "saving.tmp" / "keep") << "keep";
            SaveFileWriter writer(makeSaveFile(path));

            writer.doWork();

            EXPECT_NE(writer.getError(), std::nullopt);
            EXPECT_EQ(readFile(path), "old save");
        }

        TEST(MWStateSaveFileWriterTest, failedWriteShouldRemoveTemporaryFile)
        {
            const std::filesystem::path dir = TestingOpenMW::currentTestDirPath();
            SaveFile file = makeSaveFile(dir / "save.omwsave");
            // Renaming the written temporary file over a non-empty directory fails
            std::filesystem::create_directories(file.mPath / "content");
            SaveFileWriter writer(std::move(file));

            writer.doWork();

            EXPECT_NE(writer.getError(), std::nullopt);
            EXPECT_FALSE(std::filesystem::exists(dir / "saving.tmp"));
        }

        TEST(MWStateSaveFileWriterTest, shouldCreateMissingDirectoryOfSave)
        {
            const std::filesystem::path dir = TestingOpenMW::currentTestDirPath() / "character";
            std::filesystem::remove_all(dir);
            SaveFileWriter writer(makeSaveFile(dir / "save.omwsave"));

            writer.doWork();

            EXPECT_EQ(writer.getError(), std::nullopt);
            EXPECT_TRUE(std::filesystem::exists(dir / "save.omwsave"));
        }

        TEST(MWStateSaveFileWriterTest, cancelledWriterShouldNotWriteFile)
        {
            const std::filesystem::path path = TestingOpenMW::currentTestDirPath() / "save.omwsave";
            SaveFileWriter writer(makeSaveFile(path));
            writer.cancel();

            writer.doWork();

            EXPECT_EQ(writer.getError(), std::nullopt);
            EXPECT_FALSE(std::filesystem::exists(path));
        }
    }
}
