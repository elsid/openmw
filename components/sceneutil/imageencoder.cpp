#include "imageencoder.hpp"

#include "image.hpp"

#include <components/debug/debuglog.hpp>

#include <osg/Image>

#include <exception>
#include <sstream>

namespace SceneUtil
{
    ImageEncoder::ImageEncoder(Misc::Image&& image, std::string_view extension)
        : WorkItem(WorkItemPriority::High, WorkItemOnStop::Run)
        , mImage(std::move(image))
        , mExtension(extension)
    {
    }

    void ImageEncoder::doWork()
    {
        // Moved out, so the image is freed once it is encoded
        Misc::Image image = std::move(mImage);
        if (image.mData.empty())
            return;

        std::ostringstream stream;
        try
        {
            encodeImage(*makeImageView(image), mExtension, stream);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Error) << "Failed to encode an image: " << e.what();
            return;
        }

        const std::string_view data = stream.view();
        mData.assign(data.begin(), data.end());
    }
}
