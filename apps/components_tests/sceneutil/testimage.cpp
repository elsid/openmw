#include <components/sceneutil/image.hpp>

#include <gtest/gtest.h>
#include <osg/Image>

#include <cstddef>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace SceneUtil
{
    namespace
    {
        using namespace testing;

        TEST(SceneUtilImageTest, copyImageShouldCopyRowsWithoutPadding)
        {
            const osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(1, 2, 1, GL_RGB, GL_UNSIGNED_BYTE, /*packing=*/4);
            std::uint8_t* const bottom = image->data(0, 0);
            bottom[0] = 1;
            bottom[1] = 2;
            bottom[2] = 3;
            std::uint8_t* const top = image->data(0, 1);
            top[0] = 4;
            top[1] = 5;
            top[2] = 6;

            const Misc::Image copy = copyImage(*image);

            EXPECT_EQ(copy.mWidth, std::size_t{ 1 });
            EXPECT_EQ(copy.mHeight, std::size_t{ 2 });
            EXPECT_EQ(copy.mFormat, Misc::PixelFormat::Rgb);
            EXPECT_EQ(copy.mData, (std::vector<std::uint8_t>{ 1, 2, 3, 4, 5, 6 }));
        }

        TEST(SceneUtilImageTest, copyImageShouldCopyRowsWithoutPaddingAtOnce)
        {
            const osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(1, 2, 1, GL_RGBA, GL_UNSIGNED_BYTE, /*packing=*/4);
            for (std::uint8_t i = 0; i < 8; ++i)
                image->data()[i] = i;

            const Misc::Image copy = copyImage(*image);

            EXPECT_EQ(copy.mFormat, Misc::PixelFormat::Rgba);
            EXPECT_EQ(copy.mData, (std::vector<std::uint8_t>{ 0, 1, 2, 3, 4, 5, 6, 7 }));
        }

        TEST(SceneUtilImageTest, copyImageShouldThrowForUnsupportedPixelFormat)
        {
            const osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(1, 1, 1, GL_ALPHA, GL_UNSIGNED_BYTE);

            EXPECT_THROW(copyImage(*image), std::invalid_argument);
        }

        TEST(SceneUtilImageTest, makeImageViewShouldReferToTheData)
        {
            Misc::Image image{
                .mFormat = Misc::PixelFormat::Rgba,
                .mWidth = 1,
                .mHeight = 1,
                .mData = { 1, 2, 3, 4 },
            };

            const osg::ref_ptr<osg::Image> view = makeImageView(image);

            EXPECT_EQ(view->s(), 1);
            EXPECT_EQ(view->t(), 1);
            EXPECT_EQ(view->getPixelFormat(), static_cast<GLenum>(GL_RGBA));
            EXPECT_EQ(view->data(), image.mData.data());
        }

        TEST(SceneUtilImageTest, encodeImageShouldWriteImageInFormatOfExtension)
        {
            const osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(1, 1, 1, GL_RGB, GL_UNSIGNED_BYTE);
            std::ostringstream stream;

            encodeImage(*image, "png", stream);

            EXPECT_EQ(stream.str().substr(0, 8), std::string("\x89PNG\r\n\x1a\n"));
        }

        TEST(SceneUtilImageTest, encodeImageShouldThrowForUnknownExtension)
        {
            const osg::ref_ptr<osg::Image> image = new osg::Image;
            image->allocateImage(1, 1, 1, GL_RGB, GL_UNSIGNED_BYTE);
            std::ostringstream stream;

            EXPECT_THROW(encodeImage(*image, "not_an_image_format", stream), std::runtime_error);
        }
    }
}
