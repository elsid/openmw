#include "image.hpp"

#include <osg/Image>
#include <osgDB/ReaderWriter>
#include <osgDB/Registry>

#include <cstddef>
#include <cstring>
#include <format>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace SceneUtil
{
    namespace
    {
        Misc::PixelFormat getPixelFormat(GLenum pixelFormat)
        {
            switch (pixelFormat)
            {
                case GL_RGB:
                    return Misc::PixelFormat::Rgb;
                case GL_RGBA:
                    return Misc::PixelFormat::Rgba;
            }
            throw std::invalid_argument(std::format("Unsupported image pixel format: {:#x}", pixelFormat));
        }

        GLenum getPixelFormat(Misc::PixelFormat pixelFormat)
        {
            switch (pixelFormat)
            {
                case Misc::PixelFormat::Rgb:
                    return GL_RGB;
                case Misc::PixelFormat::Rgba:
                    return GL_RGBA;
            }
            throw std::invalid_argument(std::format("Unsupported image pixel format: {}",
                static_cast<std::underlying_type_t<Misc::PixelFormat>>(pixelFormat)));
        }
    }

    Misc::Image copyImage(const osg::Image& image)
    {
        if (image.getDataType() != GL_UNSIGNED_BYTE)
            throw std::invalid_argument(std::format("Unsupported image data type: {:#x}", image.getDataType()));

        if (image.r() != 1)
            throw std::invalid_argument(std::format("Unsupported image depth: {}", image.r()));

        Misc::Image result{
            .mFormat = getPixelFormat(image.getPixelFormat()),
            .mWidth = static_cast<std::size_t>(image.s()),
            .mHeight = static_cast<std::size_t>(image.t()),
            .mData = {},
        };

        // Rows of the image can be padded to its packing
        const std::size_t rowSize
            = osg::Image::computeRowWidthInBytes(image.s(), image.getPixelFormat(), image.getDataType(), /*packing=*/1);
        result.mData.resize(rowSize * result.mHeight);

        if (static_cast<std::size_t>(image.getRowStepInBytes()) == rowSize)
        {
            std::memcpy(result.mData.data(), image.data(), result.mData.size());
            return result;
        }

        for (int row = 0; row < image.t(); ++row)
            std::memcpy(result.mData.data() + rowSize * static_cast<std::size_t>(row), image.data(0, row), rowSize);

        return result;
    }

    osg::ref_ptr<osg::Image> makeImageView(Misc::Image& image)
    {
        const GLenum pixelFormat = getPixelFormat(image.mFormat);
        const osg::ref_ptr<osg::Image> result = new osg::Image;
        result->setImage(static_cast<int>(image.mWidth), static_cast<int>(image.mHeight), 1,
            static_cast<GLint>(pixelFormat), pixelFormat, GL_UNSIGNED_BYTE, image.mData.data(), osg::Image::NO_DELETE,
            /*packing=*/1);
        return result;
    }

    void encodeImage(const osg::Image& image, std::string_view extension, std::ostream& stream)
    {
        osgDB::ReaderWriter* const readerWriter
            = osgDB::Registry::instance()->getReaderWriterForExtension(std::string(extension));
        if (readerWriter == nullptr)
            throw std::runtime_error(std::format("No {} image writer found", extension));

        const osgDB::ReaderWriter::WriteResult result = readerWriter->writeImage(image, stream);
        if (!result.success())
            throw std::runtime_error(std::format("Failed to encode an image as {}: {} (status {})", extension,
                result.message(),
                static_cast<std::underlying_type_t<osgDB::ReaderWriter::WriteResult::WriteStatus>>(result.status())));
    }
}
