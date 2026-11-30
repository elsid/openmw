#include <components/sceneutil/imageencoder.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <string_view>
#include <vector>

namespace SceneUtil
{
    namespace
    {
        using namespace testing;

        Misc::Image makeImage()
        {
            return Misc::Image{
                .mFormat = Misc::PixelFormat::Rgba,
                .mWidth = 2,
                .mHeight = 2,
                .mData = std::vector<std::uint8_t>(2 * 2 * 4, 0x7F),
            };
        }

        TEST(SceneUtilImageEncoderTest, doWorkShouldEncodeImageInFormatOfExtension)
        {
            ImageEncoder encoder(makeImage(), "png");

            encoder.doWork();

            const std::vector<char> data = encoder.takeData();
            constexpr std::string_view signature = "\x89PNG\r\n\x1a\n";
            ASSERT_GE(data.size(), signature.size());
            EXPECT_EQ(std::string_view(data.data(), signature.size()), signature);
        }

        TEST(SceneUtilImageEncoderTest, doWorkShouldGiveNoDataForUnknownExtension)
        {
            ImageEncoder encoder(makeImage(), "unknown");

            encoder.doWork();

            EXPECT_TRUE(encoder.takeData().empty());
        }

        TEST(SceneUtilImageEncoderTest, doWorkShouldGiveNoDataForEmptyImage)
        {
            ImageEncoder encoder(Misc::Image{}, "png");

            encoder.doWork();

            EXPECT_TRUE(encoder.takeData().empty());
        }
    }
}
