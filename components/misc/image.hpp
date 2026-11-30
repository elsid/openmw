#ifndef OPENMW_COMPONENTS_MISC_IMAGE_H
#define OPENMW_COMPONENTS_MISC_IMAGE_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Misc
{
    enum class PixelFormat
    {
        Rgb,
        Rgba,
    };

    // Rows of 8-bit channels without padding, the bottom row first
    struct Image
    {
        PixelFormat mFormat = PixelFormat::Rgb;
        std::size_t mWidth = 0;
        std::size_t mHeight = 0;
        std::vector<std::uint8_t> mData;
    };
}

#endif
