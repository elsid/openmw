#ifndef OPENMW_COMPONENTS_SCENEUTIL_IMAGEENCODER_H
#define OPENMW_COMPONENTS_SCENEUTIL_IMAGEENCODER_H

#include "workqueue.hpp"

#include <components/misc/image.hpp>

#include <string>
#include <string_view>
#include <vector>

namespace SceneUtil
{
    // Encodes an image in the format of a file extension
    class ImageEncoder final : public WorkItem
    {
    public:
        ImageEncoder(Misc::Image&& image, std::string_view extension);

        void doWork() override;

        // Can be called once the item is done. Returns an empty vector if the encoding failed.
        std::vector<char> takeData() { return std::move(mData); }

    private:
        Misc::Image mImage;
        std::string mExtension;
        std::vector<char> mData;
    };
}

#endif
